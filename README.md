# CrossFlash

An app for the Radtel RT-950 Pro with the CEC Dock firmware by KD8CEC: a control screen for the radio's own cross band function.
What is received on A is sent on B, and what is received on B is sent on A.

**This app makes the radio transmit when it receives a signal.** You need an amateur radio licence, and in many countries an
unattended relay needs its own permission. Use low power, a suitable antenna and a CTCSS tone.

- It never starts by itself: OK, a confirmation screen, OK again. It works only while the app is open.
- Frequency, CTCSS tone and power of each side; simplex, on two different bands.
- Auto off time, stop below 7.0 V, TX limit over 10 minutes, pause after 3 minutes of continuous signal.
- Leaving the app switches it off and puts A and B back as they were.

Known limit: if the battery is removed while a signal passes, the radio's Cross Band Repeat setting may stay on. Open CrossFlash
once, it switches it off.

Keys: OK (MENU) start / stop / change, * next page, arrows row and value, 0-9 frequency, EXIT back / leave.

## Build

Needs the CEC Dock SDK (https://github.com/phdlee/RT950-DockSDK) and the Arm GNU toolchain. Set the path of the SDK in the last
line of the `Makefile`, then run `make`: the package is `build/crossflash.cpk`.

## Licence

GNU General Public License version 3, see `LICENSE`.

IZ8UYT Sandro
