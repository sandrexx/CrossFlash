PKG          := crossflash
COMPS        := main
main_KIND    := app
main_SRCS    := main.c
main_RAM_TOP := 1
include ../../CECDockSDK/sdk/dock.mk
