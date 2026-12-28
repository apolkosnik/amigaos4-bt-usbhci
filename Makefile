# Bluetooth for AmigaOS 4.1 on G4 Macs (transport for rolsen74's bt2)
#   make CC=~/opt/ppc-amigaos/bin/ppc-amigaos-gcc
CC      ?= ppc-amigaos-gcc
CFLAGS  := -O2 -Wall -std=gnu99 -ffreestanding -fno-builtin -Wno-deprecated-declarations
BT2     ?= ../bt2
DEBUG   ?= 0
LOGFILE ?= RAM:btusbhci.log
all: loadkmod btcheck btscan btle btlehid btusbhci.usbfd btprobe.usbfd btaudio.audio BLUETOOTH btaudiotest
loadkmod: src/loadkmod.c
	$(CC) $(CFLAGS) -nostartfiles -nostdlib -o $@ $< -lgcc
btcheck: src/btcheck.c
	$(CC) $(CFLAGS) -I$(BT2)/inc_Public -nostartfiles -nostdlib -o $@ $< -lgcc
btscan: src/btscan.c
	$(CC) $(CFLAGS) -I$(BT2)/inc_Public -nostartfiles -nostdlib -o $@ $< -lgcc
btle: src/btle.c
	$(CC) $(CFLAGS) -I$(BT2)/inc_Public -nostartfiles -nostdlib -o $@ $< -lgcc
btlehid: src/btlehid.c
	$(CC) $(CFLAGS) -I$(BT2)/inc_Public -nostartfiles -nostdlib -o $@ $< -lgcc
btusbhci.usbfd: src/btusbhci.c src/rtlfw.h
	$(CC) $(CFLAGS) -fno-tree-loop-distribute-patterns -fno-strict-aliasing -mcpu=powerpc \
	    -DBTUSB_DEBUG=$(DEBUG) -DLOGFILE='"$(LOGFILE)"' -I$(BT2)/inc_Public -nostartfiles -nostdlib -o $@ $< -lgcc
btprobe.usbfd: src/btprobe.c
	$(CC) $(CFLAGS) -fno-tree-loop-distribute-patterns -fno-strict-aliasing -mcpu=powerpc \
	    -nostartfiles -nostdlib -o $@ $< -lgcc
btaudio.audio: src/btaudio.c
	$(CC) $(CFLAGS) -fno-strict-aliasing -mcpu=powerpc -I$(BT2)/inc_Public -nostartfiles -nostdlib \
	    -o $@.debug $< -lgcc
	$(patsubst %gcc,%strip,$(CC)) --strip-debug -o $@ $@.debug
btaudiotest: src/btaudiotest.c
	$(CC) -O2 -Wall -o $@ $< -nodefaultlibs -lc -lgcc
BLUETOOTH: mkmodes.py
	python3 -I mkmodes.py $@
clean:
	rm -f loadkmod btcheck btscan btle btlehid btusbhci.usbfd btprobe.usbfd btaudio.audio btaudio.audio.debug BLUETOOTH btaudiotest rtlfwtest
# on the build machine; FW=<rtl8761bu_fw.bin> checks a real file too
test:
	cc -Wall -Wextra -fsanitize=address,undefined -o rtlfwtest test/rtlfwtest.c
	./rtlfwtest $(FW)
.PHONY: all clean test
