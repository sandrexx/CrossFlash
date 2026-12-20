/* CrossFlash - a control screen for the radio's own cross band function (slot A <-> slot B).
 * Copyright (C) 2026 IZ8UYT Sandro. Licence: GNU General Public License version 3.
 *
 * The relay itself is the Dock's "Cross Band Repeat" setting. The app switches it on when a signal opens the squelch and off when it
 * ends, so the setting is off while nothing passes - also after the radio is switched off without leaving the app.
 * Listening: one slot is selected and received by the radio; the other one gets a short RSSI look (module SWEEP) a few times a second
 * and is selected only when something is there. (Selecting A and B in turn would work too, but the Dock saves each change in flash.)
 * Nothing starts without two presses of OK. The relay is always switched off in on_exit(), and A / B get their old values back.
 * Keys: OK (MENU) start / stop / change, * next page, UP / DOWN row, LEFT / RIGHT value, digits a frequency, EXIT back / leave. */
#include "cec_sdk.h"

#define CFG_MAGIC  0x31465843u        /* "CXF1" */
#define LOOK_MS    350u               /* a look at the other slot this often */
#define LOOK_UP    6                  /* dB above its usual level = somebody is there */
#define OPEN_MS    700u               /* so long may the squelch (and the tone) take after the change */
#define AGAIN_MS   15000u             /* a signal that did not open the squelch (wrong tone) is tried again after this */
#define BUCKETS    60                 /* TX time of the last 10 minutes, 10 s each */
#ifndef MINUTE_MS                     /* the tests build the app with short times (-DMINUTE_MS=... and the next three) */
#define MINUTE_MS  60000u
#define BUCKET_MS  10000u
#define LONGEST_MS 180000u            /* one pass may last 3 minutes: a stuck signal must not key the radio for ever */
#define PAUSE_MIN_S 60u
#endif
#define BATT_LOW   70                 /* 0.1 V */
#define LOGN       24

#define COL_BG     RGB565(11, 11, 11)
#define COL_TXT    RGB565(239, 239, 239)
#define COL_DIM    RGB565(150, 150, 150)
#define COL_LINE   RGB565(46, 46, 46)
#define COL_RX     RGB565(39, 80, 10)
#define COL_RXT    RGB565(234, 243, 222)
#define COL_BAR    RGB565(151, 196, 89)
#define COL_BARBG  RGB565(23, 52, 4)
#define COL_TX     RGB565(121, 31, 31)
#define COL_TXT2   RGB565(252, 235, 235)
#define COL_OFF    RGB565(94, 94, 94)
#define COL_WAIT   RGB565(55, 138, 221)
#define COL_STOP   RGB565(239, 159, 39)
#define COL_AT     RGB565(133, 183, 235)
#define COL_B      RGB565(186, 117, 23)
#define COL_BT     RGB565(250, 199, 117)
#define COL_T      RGB565(29, 158, 117)
#define COL_TT     RGB565(93, 202, 165)

enum { F_S11, F_S14, F_S20, F_M16, F_M26, F_N };
static const uint8_t STD_ID[F_N] = { CEC_FONT_S11, CEC_FONT_S14, CEC_FONT_S20, CEC_FONT_M16, CEC_FONT_M26 };
static const uint8_t OEM_ID[F_N] = { FONT12, FONT16, FONT24, FONT16, FONT24 };
static cec_font_t s_font[F_N];
static bool s_has[F_N];

static const uint16_t TONES[] = { 0, 670, 693, 719, 744, 770, 797, 825, 854, 885, 915, 948, 974, 1000, 1035, 1072, 1109, 1148, 1188,
    1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1598, 1622, 1655, 1679, 1713, 1738, 1773, 1799, 1835, 1862, 1899, 1928, 1966,
    1995, 2035, 2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541 };
#define NTONE ((int)(sizeof TONES / sizeof TONES[0]))
static const char *const POWER[3] = { "High", "Mid", "Low" };
static const uint16_t OFF_MIN[] = { 30, 60, 120, 240, 480 };
static const uint8_t LIMIT[] = { 10, 25, 50, 75 };

/* ---- kept in the app's data area ---- */
typedef struct { cec_vfo_cfg_t seen, vfo; } slot_save_t;             /* as the slot was, and its VFO values below a memory channel */
static struct {
    uint32_t magic, f[2];
    uint8_t tone[2], power[2], off, limit;
    uint8_t dirty, cur;                                             /* dirty: A / B hold our values, save[] the user's */
    slot_save_t save[2];
} s;

enum { ST_OFF, ST_ASK, ST_RUN, ST_PAUSE };
enum { WHY_NONE, WHY_USER, WHY_TIME, WHY_BATT, WHY_LIMIT, WHY_LONG, WHY_BAND, WHY_SAME, WHY_RADIO };
static const char *const WHY[] = { "", "", "Auto off time is over", "Battery low", "TX limit reached", "Signal too long",
                                   "No TX on this frequency", "Use two different bands", "Radio refused, try again" };
static uint8_t s_state, s_why, s_page, s_row, s_rel;                 /* s_rel: 0 nothing passes, 1 A -> B, 2 B -> A */
static uint8_t s_path[4], s_depth;
static uint32_t s_t_run, s_t_look, s_t_sel, s_t_bad[2], s_t_pass, s_t_ui, s_t_bucket, s_t_last, s_t_batt, s_t_pause, s_pause_s;
static uint16_t s_tx[BUCKETS];                                       /* ms of TX per bucket */
static uint8_t s_b;
static uint8_t s_rssi, s_batt;
static bool s_looking, s_wait_open;                                  /* a look is running; a slot was just selected */
static int16_t s_floor[2];                                           /* usual level of A / B, dB x 8, 0 = not known yet */
static struct { uint8_t dir, hh, mm, pad; uint16_t sec; } s_log[LOGN];
static uint16_t s_passes, s_sum[2];
static cec_fentry_t s_fe;
static uint32_t s_sig[4];                                            /* what each band of the main screen shows now */

/* ---- text ---- */
static int txt(int f, int y, int x, const char *t, uint16_t fg, uint16_t bg)
{
    if (s_has[f]) return font->text(&s_font[f], y, x, t, fg, bg);
    return gfx->text(y, x, t, OEM_ID[f], bg, fg);
}
static int txt_w(int f, const char *t) { return s_has[f] ? font->width(&s_font[f], t) : gfx->text_width(t, OEM_ID[f]); }
static void txt_r(int f, int y, int xr, const char *t, uint16_t fg, uint16_t bg) { txt(f, y, xr - txt_w(f, t), t, fg, bg); }
static void txt_c(int f, int y, const char *t, uint16_t fg, uint16_t bg) { txt(f, y, (240 - txt_w(f, t)) / 2, t, fg, bg); }
static void fmt_f(char *o, int n, uint32_t f)
{
    if (f % 100u) dk_sprintf(o, n, "%lu.%05lu", (unsigned long)(f / 100000u), (unsigned long)(f % 100000u));
    else dk_sprintf(o, n, "%lu.%03lu", (unsigned long)(f / 100000u), (unsigned long)(f % 100000u / 100u));
}
static void fmt_t(char *o, int n, uint32_t sec) { dk_sprintf(o, n, "%lu:%02lu", (unsigned long)(sec / 60u), (unsigned long)(sec % 60u)); }
static void fmt_tone(char *o, int n, int i)
{
    if (!TONES[i]) dk_sprintf(o, n, "Off"); else dk_sprintf(o, n, "%d.%d", TONES[i] / 10, TONES[i] % 10);
}
static void fmt_off(char *o, int n)
{
    int m = OFF_MIN[s.off];
    if (m < 60) dk_sprintf(o, n, "%d min", m); else dk_sprintf(o, n, "%d h", m / 60);
}
/* a double chevron, half width w, height h, stroke t; down or up */
static void chevrons(int cx, int y, int w, int h, int t, int gap, bool down, uint16_t c)
{
    for (int k = 0; k < 2; k++)
        for (int d = -w; d <= w; d++) {
            int a = d < 0 ? -d : d, r = a * h / w;
            gfx->vline(y + k * gap + (down ? h - r : r), cx + d, t, c);
        }
}

/* ---- the radio ---- */
static bool same(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *a == *b; }
static bool find(uint8_t *p, int d, const char *name)
{
    cec_cfg_t c;
    if (sys->cfg_info(p, d, &c) != 0) return false;
    if (d && c.type == CEC_CFG_OPT && same(c.name, name)) { s_depth = (uint8_t)d; memcpy(s_path, p, 4); return true; }
    if (c.type != CEC_CFG_SUB || d >= 3) return false;
    for (int i = 0, n = c.n; i < n; i++) { p[d] = (uint8_t)i; if (find(p, d + 1, name)) return true; }
    return false;
}
static bool relay(bool on)                                          /* true = the setting really is what was asked for */
{
    cec_cfg_t c;
    if (!s_depth) return false;
    int r = sys->cfg_set(s_path, s_depth, on ? 1 : 0);
    bool ok = sys->cfg_info(s_path, s_depth, &c) == 0 && c.cur == (on ? 1 : 0);
    if (!ok || !on) dk_log("relay %s ret=%d ok=%d", on ? "on" : "off", r, ok);
    return ok;
}
static void save(void) { if (!dk->data_write(0, &s, sizeof s)) dk_log("save failed"); }

#define VF_ALL (CEC_VF_FREQ | CEC_VF_OFFSET | CEC_VF_DIR | CEC_VF_MOD | CEC_VF_NARROW | CEC_VF_POWER | CEC_VF_RX_TONE | CEC_VF_TX_TONE)
static void take_slots(void)                                        /* remember A and B, then put our values in */
{
    if (!s.dirty) {
        cec_radio_info_t ri; radio->radio_info(&ri); s.cur = ri.cur;
        for (int i = 0; i < 2; i++) {
            radio->vfo_get(i, &s.save[i].seen);
            dk_log("slot %d was rx=%lu mode=%d ch=%d", i, (unsigned long)s.save[i].seen.rx_f10, s.save[i].seen.ch_mode, s.save[i].seen.ch);
            cec_vfo_cfg_t c = s.save[i].seen; c.ch_mode = 0;
            radio->vfo_set(i, &c, CEC_VF_VFOMODE);
            radio->vfo_get(i, &s.save[i].vfo);
        }
        s.dirty = 1; save();                                        /* before A / B change: also right after a power cut */
    }
}
static bool set_slots(void)
{
    for (int i = 0; i < 2; i++) {
        cec_vfo_cfg_t c = s.save[i].vfo;
        c.ch_mode = 0; c.rx_f10 = c.tx_f10 = s.f[i]; c.offset_f10 = 0; c.dir = 0; c.mod = 0; c.narrow = 0; c.power = s.power[i];
        c.rx_tone = c.tx_tone = TONES[s.tone[i]]; c.rx_tone_type = c.tx_tone_type = TONES[s.tone[i]] ? 1 : 0;
        int a = radio->vfo_set(i, &c, CEC_VF_VFOMODE), b = radio->vfo_set(i, &c, VF_ALL);
        radio->vfo_get(i, &c);
        dk_log("slot %d set %d,%d rx=%lu tx=%lu pw=%d", i, a, b, (unsigned long)c.rx_f10, (unsigned long)c.tx_f10, c.power);
        if (a || b || c.rx_f10 != s.f[i] || c.tx_f10 != s.f[i]) return false;
    }
    return radio->vfo_select(0) == 0;
}
static void give_back(void)
{
    if (!s.dirty) return;
    for (int i = 0; i < 2; i++) {
        radio->vfo_set(i, &s.save[i].vfo, CEC_VF_VFOMODE);
        radio->vfo_set(i, &s.save[i].vfo, VF_ALL);
        if (s.save[i].seen.ch_mode == 1) {
            radio->vfo_set(i, &s.save[i].seen, CEC_VF_VFOMODE);
            radio->vfo_set(i, &s.save[i].seen, CEC_VF_ZONE);
            radio->vfo_set(i, &s.save[i].seen, CEC_VF_CH);
        }
        cec_vfo_cfg_t c; radio->vfo_get(i, &c);
        dk_log("slot %d back rx=%lu mode=%d ch=%d", i, (unsigned long)c.rx_f10, c.ch_mode, c.ch);
    }
    radio->vfo_select(s.cur);
    s.dirty = 0; save();
}

/* ---- the look at the slot that is not selected ---- */
static void look_end(void) { if (s_looking) { sweep->stop(); radio->rx_off(); s_looking = false; } }
static void look(int cur, uint32_t now)
{
    int o = cur ? 0 : 1, done = 0; uint8_t v[2] = { 0, 0 };
    if (!s_looking) {
        if (now - s_t_look < LOOK_MS) return;
        s_t_look = now;
        cec_sweep_t c = { .start_f10 = s.f[o], .step_f10 = 1, .count = 2, .settle_us = 0, .mod = 0 };   /* point 0 stays 0 after a band change */
        int q = sweep->start(&c);
        if (q) { dk_log("look %d", q); return; }
        s_looking = true; return;
    }
    int p = sweep->poll(v, &done);
    if (!p) return;
    look_end(); s_t_look = now;
    if (p < 0) return;
    int lev = v[0] > v[1] ? v[0] : v[1], raw = lev * 8;              /* dBm + 160 */
    if (!lev) return;
    if (!s_floor[o]) { s_floor[o] = (int16_t)raw; return; }
    if (raw < s_floor[o] + LOOK_UP * 8) { s_floor[o] = (int16_t)(s_floor[o] + (raw - s_floor[o]) / 8); return; }
    if (s_t_bad[o] && now - s_t_bad[o] < AGAIN_MS) return;
    int q = radio->vfo_select(o);
    dk_log("somebody on %c: %d, usual %d, select %d", 'A' + o, lev, s_floor[o] / 8, q);
    s_wait_open = true; s_t_sel = now;
}

/* ---- start, stop, limits ---- */
static uint32_t used_ms(int skip)                                   /* TX time in the last 10 min, without the `skip` oldest buckets */
{
    uint32_t t = 0;
    for (int i = skip; i < BUCKETS; i++) t += s_tx[(s_b + 1 + i) % BUCKETS];
    return t;
}
static int duty(void) { return (int)(used_ms(0) / (BUCKETS * BUCKET_MS / 100u)); }
static void end_pass(void)
{
    if (!s_rel) return;
    uint32_t sec = (dk->millis() - s_t_pass + 500u) / 1000u;
    cec_radio_info_t ri; radio->radio_info(&ri);
    for (int i = LOGN - 1; i > 0; i--) s_log[i] = s_log[i - 1];
    s_log[0].dir = s_rel; s_log[0].sec = (uint16_t)sec;
    s_log[0].hh = ri.gps_time ? ri.gps_hh : 0xFF; s_log[0].mm = ri.gps_time ? ri.gps_mm : 0;
    s_sum[s_rel - 1] = (uint16_t)(s_sum[s_rel - 1] + sec); s_passes++;
    dk_log("pass %s %lu s", s_rel == 1 ? "A>B" : "B>A", (unsigned long)sec);
    s_rel = 0;
}
static void stop(int why)
{
    look_end(); relay(false); end_pass(); gfx->status_bar();
    s_state = ST_OFF; s_why = (uint8_t)why;
    dk_log("stopped: %s", why == WHY_USER ? "user" : WHY[why]);
}
static void pause_relay(int why)
{
    look_end(); relay(false); end_pass(); gfx->status_bar();
    s_state = ST_PAUSE; s_why = (uint8_t)why; s_t_pause = dk->millis();
    int k = 0; uint32_t goal = LIMIT[s.limit] * (BUCKETS * BUCKET_MS / 100u) * 7u / 10u;   /* go on at 70 % of the limit */
    while (k < BUCKETS && used_ms(k) > goal) k++;
    s_pause_s = (uint32_t)k * BUCKET_MS / 1000u; if (s_pause_s < PAUSE_MIN_S) s_pause_s = PAUSE_MIN_S;
    dk_log("pause %lu s: %s", (unsigned long)s_pause_s, WHY[why]);
}
static int check_start(void)
{
    if (!s_depth) return WHY_RADIO;
    for (int i = 0; i < 2; i++) if (!radio->tx_allowed(s.f[i])) return WHY_BAND;
    if ((s.f[0] < 30000000u) == (s.f[1] < 30000000u)) return WHY_SAME;
    cec_radio_info_t ri; radio->radio_info(&ri);
    if (ri.batt_dv && ri.batt_dv < BATT_LOW) return WHY_BATT;
    return WHY_NONE;
}
static void start(void)
{
    take_slots();
    if (!relay(false) || !set_slots() || !sweep) { stop(WHY_RADIO); return; }
    s_state = ST_RUN; s_why = WHY_NONE; s_rel = 0; s_t_run = s_t_last = s_t_batt = dk->millis(); s_t_look = s_t_run;
    s_floor[0] = s_floor[1] = 0; s_t_bad[0] = s_t_bad[1] = 0; s_wait_open = false;
    dk_log("running");
}

/* ---- pages ---- */
static void keybar(const char *l, const char *r)
{
    gfx->fill(297, 0, 240, 23, COL_BG); gfx->hline(296, 0, 240, COL_LINE);
    txt(F_S14, 300, 8, l, COL_TXT, COL_BG); txt_r(F_S14, 300, 232, r, COL_STOP, COL_BG);
}
static void frame(int y, int h, uint16_t c) { gfx->rect(y, 6, 228, h, c); gfx->rect(y + 1, 7, 226, h - 2, c); }
static int s_units(void)                                            /* 1..9, then 10 = over S9; VHF / UHF: S9 = -93 dBm, 6 dB a step */
{
    int dbm = s_rssi / 2 - 160, u = 9 + (dbm + 93 - (dbm < -93 ? 5 : 0)) / 6;
    return u < 1 ? 1 : u > 10 ? 10 : u;
}
static void block(int i)                                            /* A at y 30, B at y 190: 76 rows each */
{
    int y = i ? 190 : 30, role = !s_rel ? 0 : (s_rel == 1) == (i == 0) ? 1 : 2;      /* 1 receives, 2 transmits */
    uint16_t edge = s_state == ST_RUN ? COL_WAIT : s_state == ST_PAUSE || s_why > WHY_USER ? COL_STOP : COL_OFF;
    uint16_t bg = role == 1 ? COL_RX : role == 2 ? COL_TX : COL_BG, fg = role == 1 ? COL_RXT : role == 2 ? COL_TXT2 : COL_TXT;
    char b[32], t[8];
    gfx->canvas_open(0, 240, y, y + 76, COL_BG);
    if (role) gfx->fill(y, 6, 228, 76, bg); else frame(y, 76, edge);
    dk_sprintf(b, sizeof b, "%c%s", 'A' + i, role == 1 ? "  receiving" : role == 2 ? "  transmitting" : "");
    txt(F_S14, y + 6, 16, b, fg, bg);
    fmt_f(b, sizeof b, s.f[i]); txt_c(F_M26, y + 22, b, fg, bg);
    if (role == 1) {
        int u = s_units(); dk_sprintf(b, sizeof b, u > 9 ? "S9+" : "S%d", u);
        txt(F_S14, y + 54, 16, b, fg, bg);
        gfx->fill(y + 59, 50, 170, 8, COL_BARBG); gfx->fill(y + 59, 50, 17 * u, 8, COL_BAR);
    } else {
        fmt_tone(t, sizeof t, s.tone[i]); dk_sprintf(b, sizeof b, "Tone %s", t);
        txt(F_S14, y + 54, 16, b, role ? fg : COL_DIM, bg);
        txt_r(F_S14, y + 54, 224, POWER[s.power[i]], role ? fg : COL_DIM, bg);
    }
    gfx->canvas_flush();
}
static void middle(void)                                            /* y 108..183 */
{
    char b[32], t[12];
    uint32_t now = dk->millis();
    gfx->canvas_open(0, 240, 108, 184, COL_BG);
    if (s_rel) {
        chevrons(94, 121, 30, 18, 8, 20, s_rel == 1, COL_BAR);
        fmt_t(b, sizeof b, (now - s_t_pass) / 1000u); txt(F_M26, 131, 142, b, COL_RXT, COL_BG);
    } else if (s_state == ST_RUN) txt_c(F_S20, 134, "Waiting", COL_AT, COL_BG);
    else if (s_state == ST_PAUSE) {
        uint32_t el = (now - s_t_pause) / 1000u;
        txt_c(F_S20, 112, "Stopped", COL_STOP, COL_BG); txt_c(F_S14, 137, WHY[s_why], COL_TXT, COL_BG);
        if (el < s_pause_s) { fmt_t(t, sizeof t, s_pause_s - el); dk_sprintf(b, sizeof b, "Ready in %s", t); }
        else dk_sprintf(b, sizeof b, "Waiting for a free channel");
        txt_c(F_S14, 157, b, COL_STOP, COL_BG);
    } else if (s_why > WHY_USER) { txt_c(F_S20, 122, "Stopped", COL_STOP, COL_BG); txt_c(F_S14, 149, WHY[s_why], COL_TXT, COL_BG); }
    else txt_c(F_S20, 134, "Off", COL_DIM, COL_BG);
    gfx->canvas_flush();
}
static void info(void)
{
    char b[48], t[12];
    uint32_t m = s_state == ST_RUN || s_state == ST_PAUSE ? (dk->millis() - s_t_run) / 60000u : 0;
    gfx->canvas_open(0, 240, 272, 290, COL_BG);
    dk_sprintf(t, sizeof t, "%lu:%02lu", (unsigned long)(m / 60u), (unsigned long)(m % 60u));
    dk_sprintf(b, sizeof b, "On %s", t); txt(F_S14, 273, 10, b, COL_DIM, COL_BG);
    dk_sprintf(b, sizeof b, "TX %d%%", duty()); txt_c(F_S14, 273, b, COL_DIM, COL_BG);
    dk_sprintf(b, sizeof b, "%d.%d V", s_batt / 10, s_batt % 10); txt_r(F_S14, 273, 230, b, COL_DIM, COL_BG);
    gfx->canvas_flush();
}
static void page_main(bool all)                                     /* only what changed is drawn again */
{
    uint32_t now = dk->millis(), look = s_state | (uint32_t)s_why << 4 | (uint32_t)s_rel << 8;
    uint32_t sig[4] = { look | (s_rel == 1 ? (uint32_t)s_units() << 12 : 0), look | (s_rel == 2 ? (uint32_t)s_units() << 12 : 0),
        look | (s_rel ? (now - s_t_pass) / 1000u : s_state == ST_PAUSE ? (now - s_t_pause) / 1000u : 0) << 12,
        (uint32_t)duty() | (uint32_t)s_batt << 8 | (s_state >= ST_RUN ? (now - s_t_run) / 60000u : 0) << 16 };
    if (all || sig[0] != s_sig[0]) block(0);
    if (all || sig[2] != s_sig[2]) middle();
    if (all || sig[1] != s_sig[1]) block(1);
    if (all || sig[3] != s_sig[3]) info();
    if (all) { gfx->fill(28, 0, 240, 2, COL_BG); gfx->fill(266, 0, 240, 6, COL_BG); gfx->fill(290, 0, 240, 6, COL_BG); gfx->fill(106, 0, 240, 2, COL_BG); gfx->fill(184, 0, 240, 6, COL_BG); }
    if (all || (sig[2] ^ s_sig[2]) & 15u) keybar(s_state >= ST_RUN ? "OK Stop" : "OK Start", "* Pages");
    memcpy(s_sig, sig, sizeof s_sig);
}
static void page_ask(void)
{
    char b[40], f[12];
    gfx->fill(28, 0, 240, 292, COL_BG);
    txt_c(F_S20, 38, "Start cross band?", COL_TXT, COL_BG);
    for (int i = 0; i < 2; i++) {
        int y = 74 + i * 58; uint16_t c = i ? COL_B : COL_WAIT, t = i ? COL_BT : COL_AT;
        frame(y, 50, c); gfx->fill(y, 6, 28, 50, c); txt(F_S20, y + 14, 14, i ? "B" : "A", COL_BG, c);
        fmt_f(f, sizeof f, s.f[i]); txt(F_M16, y + 7, 44, f, COL_TXT, COL_BG);
        fmt_tone(f, sizeof f, s.tone[i]); dk_sprintf(b, sizeof b, "%s power   Tone %s", POWER[s.power[i]], f);
        txt(F_S14, y + 28, 44, b, t, COL_BG);
    }
    txt_c(F_S14, 196, "The radio will transmit by itself", COL_STOP, COL_BG);
    txt_c(F_S14, 216, "when it receives a signal.", COL_STOP, COL_BG);
    txt_c(F_S14, 240, "Licence needed. Antenna connected?", COL_TXT, COL_BG);
    fmt_off(f, sizeof f); dk_sprintf(b, sizeof b, "Switches off after %s", f); txt_c(F_S14, 264, b, COL_TT, COL_BG);
    keybar("OK Start", "EXIT Cancel");
}
static const uint8_t ROW_Y[8] = { 32, 58, 84, 120, 146, 172, 208, 234 };
static void set_row(int r)
{
    int g = r / 3, y = ROW_Y[r]; bool sel = r == s_row;
    uint16_t bg = sel ? COL_TXT : COL_BG, fg = sel ? COL_BG : COL_TXT, lc = sel ? COL_BG : g == 0 ? COL_AT : g == 1 ? COL_BT : COL_TT;
    static const char *const L[3] = { "Freq", "Tone", "Power" };
    char b[16];
    if (r == 0 || r == 3) { if (sel && cec_fe_active(&s_fe)) cec_fe_text(&s_fe, b, sizeof b); else fmt_f(b, sizeof b, s.f[g]); }
    else if (r % 3 == 1 && g < 2) fmt_tone(b, sizeof b, s.tone[g]);
    else if (g < 2) dk_sprintf(b, sizeof b, "%s", POWER[s.power[g]]);
    else if (r == 6) fmt_off(b, sizeof b);
    else dk_sprintf(b, sizeof b, "%d%% of 10 min", LIMIT[s.limit]);
    gfx->canvas_open(36, 231, y, y + 25, bg);
    txt(F_S14, y + 4, 44, g < 2 ? L[r % 3] : r == 6 ? "Auto off" : "TX limit", lc, bg);
    txt_r(r == 0 || r == 3 ? F_M16 : F_S14, y + (r == 0 || r == 3 ? 3 : 4), 224, b, fg, bg);
    gfx->canvas_flush();
}
static void page_set(void)
{
    static const uint16_t C[3] = { COL_WAIT, COL_B, COL_T };
    static const char *const TAG[3] = { "A", "B", "T" };
    gfx->fill(28, 0, 240, 268, COL_BG);
    for (int g = 0; g < 3; g++) {
        int y = ROW_Y[g * 3] - 3, h = g < 2 ? 83 : 57;
        frame(y, h, C[g]); gfx->fill(y, 6, 28, h, C[g]); txt(F_S20, y + h / 2 - 11, 14, TAG[g], COL_BG, C[g]);
    }
    for (int r = 0; r < 8; r++) set_row(r);
    txt_c(F_S11, 274, s_state >= ST_RUN ? "Stop the cross band to change" : s_row == 0 || s_row == 3 ? "Type the frequency: 145325 OK" : "LEFT / RIGHT change the value", COL_DIM, COL_BG);
    keybar("OK Change", "EXIT");
}
static void page_log(void)
{
    char b[32], t[12];
    gfx->fill(28, 0, 240, 268, COL_BG);
    for (int i = 0; i < 2; i++) {
        int x = 6 + i * 116; uint16_t c = i ? COL_B : COL_WAIT, tc = i ? COL_BT : COL_AT;
        gfx->rect(30, x, 112, 48, c); gfx->rect(31, x + 1, 110, 46, c);
        txt(F_S14, 34, x + 9, i ? "B to A" : "A to B", tc, COL_BG);
        fmt_t(b, sizeof b, s_sum[i]); txt(F_M16, 53, x + 9, b, COL_TXT, COL_BG);
    }
    int n = s_passes < LOGN ? s_passes : LOGN; if (n > 8) n = 8;
    if (!n) txt_c(F_S14, 160, "Nothing has passed yet", COL_DIM, COL_BG);
    for (int i = 0; i < n; i++) {
        int y = 86 + i * 23; bool ab = s_log[i].dir == 1; uint16_t c = ab ? COL_AT : COL_BT;
        if (s_log[i].hh != 0xFF) dk_sprintf(b, sizeof b, "%02d:%02d", s_log[i].hh, s_log[i].mm); else dk_sprintf(b, sizeof b, "#%d", s_passes - i);
        txt(F_S14, y, 12, b, COL_DIM, COL_BG);
        chevrons(86, y + 3, 6, 4, 2, 5, ab, c);
        txt(F_S14, y, 106, ab ? "A to B" : "B to A", c, COL_BG);
        fmt_t(t, sizeof t, s_log[i].sec); txt_r(F_S14, y, 228, t, COL_TXT, COL_BG);
        gfx->hline(y + 20, 10, 220, COL_LINE);
    }
    dk_sprintf(b, sizeof b, "%d passes", s_passes); txt_c(F_S11, 278, b, COL_DIM, COL_BG);
    keybar("OK Clear", "* Pages");
}
static void draw(void)
{
    if (s_state == ST_ASK) page_ask();
    else if (s_page == 0) page_main(true);
    else if (s_page == 1) page_set();
    else page_log();
}

/* ---- keys ---- */
static void change(int d)
{
    int g = s_row / 3, k = s_row % 3;
    if (g == 2) {
        if (k == 0) s.off = (uint8_t)((s.off + (int)sizeof OFF_MIN / 2 + d) % ((int)sizeof OFF_MIN / 2));
        else s.limit = (uint8_t)((s.limit + (int)sizeof LIMIT + d) % (int)sizeof LIMIT);
    } else if (k == 1) s.tone[g] = (uint8_t)((s.tone[g] + NTONE + d) % NTONE);
    else if (k == 2) s.power[g] = (uint8_t)((s.power[g] + 3 - d) % 3);      /* RIGHT: more power */
    set_row(s_row);
}
static void leave_settings(void) { cec_fe_cancel(&s_fe); save(); }
static void on_key(uint8_t type, uint8_t key)
{
    bool rep = type == EV_REPEAT && (key == K_UP || key == K_DOWN || key == K_LEFT || key == K_RIGHT);
    if (type != EV_PRESS && !rep) return;
    if (key == K_PTT) return;
    if (s_state == ST_ASK) {
        if (key == K_MENU) { start(); draw(); }
        else if (key == K_EXIT) { s_state = ST_OFF; draw(); }
        return;
    }
    if (s_page == 1 && s_state == ST_OFF && s_row % 3 == 0 && s_row < 6) {           /* a frequency */
        uint32_t f = 0; int d = keys->digit(key);
        if (cec_fe_active(&s_fe)) {
            int r = cec_fe_key(&s_fe, key, &f);
            if (r == CEC_FE_DONE) {
                if (radio->tx_allowed(f)) { s.f[s_row / 3] = f; dk_log("freq %d = %lu", s_row / 3, (unsigned long)f); }
                else { gfx->fill(272, 0, 240, 16, COL_BG); txt_c(F_S11, 274, "The radio cannot transmit there", COL_STOP, COL_BG); dk_log("freq refused"); }
            }
            if (r != CEC_FE_NONE) { set_row(s_row); return; }
            cec_fe_cancel(&s_fe); set_row(s_row);
        } else if (d >= 0) { cec_fe_begin(&s_fe, d); set_row(s_row); return; }
    }
    if (key == K_STAR) {
        if (s_page == 1 && s_state == ST_OFF) leave_settings();
        s_page = (uint8_t)((s_page + 1) % 3); draw(); return;
    }
    if (key == K_EXIT) {
        if (s_page == 1 && s_state == ST_OFF) leave_settings();
        if (s_page) { s_page = 0; draw(); } else dk->quit();
        return;
    }
    if (s_page == 0 && key == K_MENU) {
        if (s_state >= ST_RUN) stop(WHY_USER);
        else if ((s_why = (uint8_t)check_start()) == WHY_NONE) s_state = ST_ASK;
        draw();
    } else if (s_page == 1) {
        if (key == K_UP || key == K_DOWN) { s_row = (uint8_t)((s_row + (key == K_DOWN ? 1 : 7)) % 8); page_set(); }
        else if (s_state != ST_OFF) return;
        else if (s_row % 3 == 0 && s_row < 6) return;
        else if (key == K_MENU || key == K_RIGHT) change(1);
        else if (key == K_LEFT) change(-1);
    } else if (s_page == 2 && key == K_MENU) { s_passes = 0; s_sum[0] = s_sum[1] = 0; draw(); }
}

/* ---- the loop ---- */
static void on_tick(void)
{
    uint32_t now = dk->millis();
    cec_radio_info_t ri; radio->radio_info(&ri);
    s_batt = (uint8_t)ri.batt_dv;
    while (now - s_t_bucket >= BUCKET_MS) { s_t_bucket += BUCKET_MS; s_b = (uint8_t)((s_b + 1) % BUCKETS); s_tx[s_b] = 0; }
    if (s_state == ST_RUN) {
        int rel = !s_looking && ri.sq_open && ri.rx_vfo < 2 ? ri.rx_vfo + 1 : 0;
        bool bad = false;
        s_rssi = ri.rssi_raw;
        if (rel != s_rel) {
            if (s_rel) { relay(false); end_pass(); s_t_look = now; }
            if (rel) {
                bad = !relay(true); s_rel = (uint8_t)rel; s_t_pass = s_t_last = now; s_wait_open = false; dk->backlight_wake();
                dk_log("relay on, %c receives", 'A' + rel - 1);
            }
            gfx->status_bar();
            if (s_page == 2) draw();
        }
        if (s_rel) s_tx[s_b] = (uint16_t)(s_tx[s_b] + (now - s_t_last));
        else if (s_wait_open) { if (now - s_t_sel > OPEN_MS) { s_wait_open = false; s_t_bad[ri.cur & 1] = now; dk_log("squelch stays closed"); } }
        else look(ri.cur & 1, now);
        s_t_last = now;
        if (!ri.batt_dv || ri.batt_dv >= BATT_LOW) s_t_batt = now;
        if (bad) stop(WHY_RADIO);
        else if (now - s_t_batt > 5000u) stop(WHY_BATT);
        else if (now - s_t_run > OFF_MIN[s.off] * MINUTE_MS) stop(WHY_TIME);
        else if (s_rel && now - s_t_pass > LONGEST_MS) pause_relay(WHY_LONG);
        else if (s_rel && used_ms(0) >= LIMIT[s.limit] * (BUCKETS * BUCKET_MS / 100u)) pause_relay(WHY_LIMIT);
        if (s_state != ST_RUN) draw();
    } else if (s_state == ST_PAUSE) {
        if (now - s_t_run > OFF_MIN[s.off] * MINUTE_MS) { stop(WHY_TIME); draw(); }
        else if (now - s_t_pause >= s_pause_s * 1000u && !ri.sq_open) {
            s_state = ST_RUN; s_why = WHY_NONE; s_t_look = s_t_last = s_t_batt = now; dk_log("running again");
            draw();
        }
    }
    if (now - s_t_ui >= 200u) { s_t_ui = now; if (s_page == 0 && s_state != ST_ASK) page_main(false); }
}
static void on_event(uint32_t ev, uint32_t arg) { (void)ev; (void)arg; gfx->status_bar(); draw(); }
static void on_exit(void) { look_end(); relay(false); end_pass(); give_back(); dk_log("bye"); }
static const cec_app_cb_t CB = { .tick = on_tick, .key = on_key, .exit = on_exit, .event = on_event };

const void *dock_main(int entry)
{
    (void)entry;
    dk_modules();
    bool std = font && font->h.ver >= 2;
    for (int i = 0; i < F_N; i++) s_has[i] = std && font->open_std(&s_font[i], STD_ID[i]);
    if (!dk->data_read(0, &s, sizeof s) || s.magic != CFG_MAGIC || s.tone[0] >= NTONE || s.tone[1] >= NTONE || s.power[0] > 2 || s.power[1] > 2
        || s.off >= sizeof OFF_MIN / 2 || s.limit >= sizeof LIMIT) {
        memset(&s, 0, sizeof s);
        s.magic = CFG_MAGIC; s.f[0] = 14532500; s.f[1] = 43350000; s.power[0] = s.power[1] = 2; s.off = 2; s.limit = 2;
    }
    uint8_t p[4] = { 0 };
    bool ok = find(p, 0, "Cross Band Repeat");
    dk_log("CrossFlash started, relay setting %s, dirty=%d", ok ? "found" : "missing", s.dirty);
    if (s.dirty) { relay(false); give_back(); }                     /* the radio was switched off while the relay ran */
    s_t_bucket = dk->millis();
    gfx->clear(COL_BG); gfx->status_bar();
    draw();
    return &CB;
}
