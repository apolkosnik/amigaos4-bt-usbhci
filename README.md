# btusbhci.usbfd: USB Bluetooth transport for bt2 on AmigaOS 4.1

`btusbhci.usbfd` is a USB function driver for AmigaOS 4.1's own USB stack
(usbsys.device). It connects a USB Bluetooth controller to
[bt2](https://github.com/rolsen74/bt2), Rene W. Olsen's Bluetooth host stack
(`bluetooth2.device`). You don't need the replacement USB stack (usb2) that
bt2 normally runs on.

**Status: 0.8.** On a 17" PowerBook G4 (PowerBook5,7) and a Mac mini G4
the driver switches the built-in Apple Bluetooth module to HCI mode at
boot, resets it, reads its version and address, and registers it with
bt2. On the PowerBook, a scan from bt2's Bluetooth prefs completes, and
pairing with headphones works, including the encrypted link and ACL data
on a later connection. On the Mac mini, A2DP playback to a pair of
headphones works, both with **Play WAV** in Bluetooth2 Prefs and from any
AHI program through `btaudio.audio` (see below). This needs two bt2 fixes
that are not in bt2's `main` yet:
[rolsen74/bt2#3](https://github.com/rolsen74/bt2/pull/3). HID devices have
not been tried yet.

## Apple's Bluetooth module

The Bluetooth modules in G4 Macs (USB 05AC:1000) start in HID proxy mode.
They show up as a boot keyboard and a boot mouse, so a Bluetooth keyboard
and mouse work before any Bluetooth software runs. In this mode there is
no HCI interface.

The module's mouse interface (interface 1) has a one-byte vendor feature
report: usage page FF00, usage 1, no report ID. Writing 0x00 to it with a
HID SET_REPORT request makes the module leave the bus. It comes back as
USB 05AC:8205 with a standard HCI interface (class E0). This was found by
reading the module's own descriptors (see `src/btprobe.c`).

`btswitch.fdclass` offers the module's first HID interface to
`btusbhci.usbfd`, ahead of the system's HID drivers. The driver checks
that the device is 05AC:1000 and sends the switch. When the module comes
back as an HCI controller, the driver attaches to it as to any other.
The module in the PowerBook (05AC:8205 after the switch) is a CSR chip
with Bluetooth 2.0 + EDR. The Mac mini's (05AC:8204) is a CSR chip with
Bluetooth 1.2. Neither has Secure Simple Pairing, so pairing needs a PIN.

bt2 asks for a connection with packet types 0x330E, which include the
"do not use EDR packets" bits that Bluetooth 2.0 added. A 1.2 controller
refuses the command because those bits are reserved there, so for
controllers older than 2.0 the driver clears them from Create Connection.


## Low Energy keyboards and mice

Needs a Bluetooth 4.0 or later dongle and a bt2 with the "lehid" interface
(branch `le-hid` of the bt2 fork; `ALL` needs its multi-device session).

    btle                                  ; what advertises, with address and type
    btlehid ADDRESS=aa:bb:cc:dd:ee:ff RANDOM   ; pair once, in pairing mode
    btlehid ALL                           ; use every paired device

`ALL` connects each paired device whenever it wakes up, and waits for the
dongle too, so it can run from `S:User-Startup`:

    Run >NIL: C:btlehid ALL

How many devices work at the same time depends on the dongle. A CSR
0A12:0001 dongle holds one Low Energy link: there, whichever wakes first is
connected, and the next one when that goes to sleep.

Tested with an 8BitDo Retro Keyboard and a Tank Mouse on a Mac mini G4.
Several devices on one dongle are tested in simulation only.

## Realtek dongles (RTL8761B)

Many Bluetooth 5 dongles have Realtek's RTL8761B or RTL8761BU chip. It
answers without firmware but finds no devices, and it forgets the firmware
whenever it loses power. The driver (0.12) loads it when it finds the chip
without it.

The firmware is Realtek's and is not included here. It is `rtl8761bu_fw.bin`
from the [linux-firmware](https://gitlab.com/kernel-firmware/linux-firmware/-/tree/main/rtl_bt)
collection. Copy it to

    DEVS:Firmware/rtl_bt/rtl8761bu_fw.bin

and plug the dongle in. `RAM:btusbhci.log` says whether it was loaded, or
what was missing. Files in the newer "RTBTCore" format do not work.

The loader is `src/rtlfw.h`, written from the protocol notes of
[blueboot](https://github.com/sl0wz3r/blueboot) and the layout of the file.
`make test` runs it against a simulated controller. **Not tested with a real
dongle yet.**

## What it does

The driver attaches to Bluetooth HCI interfaces (class E0, subclass 01,
protocol 01). It follows the USB transport described in the Bluetooth Core
specification:

- HCI commands are sent as class requests on endpoint 0.
- HCI events are read from the interrupt IN endpoint.
- ACL data uses the bulk IN and OUT endpoints of the same interface.

SCO (voice, the isochronous second interface) is not supported.

Each transport call from bt2 waits for at most 1.5 seconds. The controller
keeps events and data until the host polls for them, and bt2 rebuilds HCI
packets from the USB packets. A read that has not finished in that time
stays queued, and the next call waits for the same read. Aborting it
instead can put the host's data toggle out of step with the device, and
the device's next packet, an HCI event, would then be dropped. An ACL
write that has not finished in 5 seconds is aborted, and the driver then
clears the endpoint, which resets the data toggle on both sides.

A failed USB read loses one packet, as a timeout does. bt2 ends the whole
operation, a HID session included, on any transport error, so up to three
read errors in a row are passed to bt2 as timeouts. After every HCI Reset
the driver drops ACL data that a queued read picked up for an earlier
link, since a new link can get the same connection handle.

The driver checks that the controller works before registering it. It
resets the controller with HCI Reset and reads its version and address.
Then it registers the controller with `bluetooth2.device`. It serves the
stack's requests on its own task until the device is unplugged. These
requests include inquiry, pairing, bonding, SDP, RFCOMM, file sharing, HID
and audio.

The driver logs to `RAM:btusbhci.log` as well as to the debug output.
`make DEBUG=1` logs every request and event chunk;
`make DEBUG=2` also stamps each line with the time of day and logs the
start of every ACL packet in and out, and every ACL read that times out;
`make LOGFILE=SYS:btusbhci.log` puts the log on disk, where it survives a
crash or a restart.

## Install

1. Copy `btusbhci.usbfd` to `DEVS:USB/fd/`.
2. Copy `btusbhci.fdclass` to `DEVS:USB/fdclasses/`.
3. For Apple's module (05AC:1000), copy `btswitch.fdclass` to
   `DEVS:USB/fdclasses/` too. The module's HID proxy keyboard and mouse are
   then gone after the switch, so use a USB or the built-in keyboard.

If `bluetooth2.device` is not running yet when the controller attaches, the
driver waits for it for up to five minutes. This covers the usual case
where `S:User-Startup` loads bt2 after the USB stack has started.

## Bluetooth audio for AHI: btaudio.audio

`btaudio.audio` is an AHI driver that plays to the Bluetooth headphones or
speaker chosen with **Use for system audio** in Bluetooth2 Prefs. It does
the job that `usb2audio.device` and its AHI driver do on the USB2 stack, for
systems that run this transport instead. Playback only, 16-bit stereo at
44.1 or 48 kHz.

When an AHI program starts playing, a worker process reads the saved output
(adapter and peer) and asks bt2 to stream to it, through the `audio-route`
interface of `bluetooth2.device`. Once A2DP is set up, bt2 pulls audio as
fast as it sends the SBC stream. The driver mixes that much with AHI's
mixer each time, so bt2's pacing is also AHI's timing.

While the stream is not running, for example while bt2 connects, the driver
keeps AHI's clock going in real time. It keeps up to 6 seconds of what AHI
mixes, and plays that first once the stream starts. The sound that opened
the connection is then heard late instead of lost. Silence at the start
of that buffer is skipped, so playback catches up at the next pause. If
the connection fails, the buffered sound is dropped, and the driver tries
to connect again every 10 seconds. This happens when no output is
saved, when the peer is off or out of range, and when the adapter is busy.
Programs that play through AHI never wait for the headphones.

All programs share one stream, and their sound is mixed together. When the
last one stops, the stream keeps running with silence for 30 seconds, so
the next sound plays at once, without connecting again. To change the
time, set `BTAUDIO_LINGER` to a number of seconds, for example
`SetEnv SAVE BTAUDIO_LINGER 60`. A value of 0 closes the link as soon as
playback stops. The driver reads the setting each time it connects.

### Install

1. Copy `btaudio.audio` to `DEVS:AHI/`.
2. Copy `BLUETOOTH` to `DEVS:AudioModes/`.
3. Restart, or run `AddAudioModes DEVS:AudioModes/BLUETOOTH`.
4. Pair the headphones in Bluetooth2 Prefs. Select them, and click
   **Use for system audio**.
5. In AHI Prefs, set **Music unit** and/or **Unit 0** to
   "Bluetooth:16 bit stereo++".
   - Programs that ask AHI for its default mode use the Music unit.
   - Most players that go through `ahi.device` use Unit 0.

The driver logs to `RAM:btaudio.log`.

### Limits

- **Connection delay.** When the link is closed, sound comes out two to
  five seconds late while bt2 connects and sets up A2DP. Playback stays
  that late until the next pause in the sound.
- **Volume in AHI Prefs.** Up to version 6.3 the driver had no volume
  control, and AHI Prefs saved its volume as "Muted". From 6.4 the driver
  honours that setting, so set the volume of the units that use the
  Bluetooth mode again (0 dB is full volume), or there is no sound.
- **Upgrading needs a restart.** A copy that is already loaded stays in
  memory, even after `avail flush`. Restart after installing a new
  version.

### Headphone buttons

While audio streams, the headphones' play/pause, stop, next and previous
buttons reach AmigaOS as the media keys of a multimedia keyboard (rawkeys
0x73, 0x72, 0x75 and 0x74), so any program that handles those keys reacts
to them. This needs `btusbhci.usbfd` 0.8 and a bt2 that offers version 2
of its `audio-route` interface, which adds AVRCP; that bt2 change is not
published yet. With an older bt2 the driver plays audio as before, without
the buttons.

### Volume

The Bluetooth output has one volume, for everything that plays through it.

- **AHI Prefs sets it.** The output volume that counts is the one of the
  unit set to the Bluetooth mode: the Music unit if it is, otherwise the
  first numbered unit that is. The driver watches `ENV:Sys/ahi.prefs`, so
  clicking **Use** changes the volume of sound that is already playing.
  A change made while nothing plays is taken when playback next starts.
  **Use** lasts until the next restart; **Save** keeps the setting.
  The volumes of other units are ignored.
- **The headphones' buttons set it too.** How depends on the headphones:
  - Most headphones keep the volume themselves and support AVRCP absolute
    volume. When they connect, and each time AHI Prefs changes the volume,
    the driver asks them to go to it. Their own buttons change the same
    volume, and the driver doesn't scale the sound. A change made with the
    buttons holds until AHI Prefs' volume changes again.
  - Headphones without absolute volume that send their volume and mute
    buttons as AVRCP commands change the volume in 3 dB steps, and the
    driver scales the sound.
  - Otherwise the headphones' buttons stay with the headphones, and the
    driver scales the sound to AHI Prefs' volume.

The volume buttons and absolute volume need a bt2 that offers version 2 of
its `audio-route` interface with AVRCP absolute volume; that bt2 change is
not published yet.

`btaudiotest SECONDS/K/N,FREQ/K/N,MODE/K` plays a tone through an AHI
audio mode chosen by its ID, without changing the AHI preferences. By
default it plays 440 Hz for 5 seconds in `00F50001`, the Bluetooth mode.
`MODE=0` uses AHI's default mode, which is the Music unit's.

## Tools

- **`loadkmod FILE/A,COLDONLY/S,DRY/S`** loads a Kickstart module such as
  `bluetooth2.kmod` after boot. It starts the module's residents without
  changing the Kicklayout. `DRY` only lists the residents.
- **`btcheck`** shows whether bt2's master process is running. It also
  shows whether `bluetooth2.device` and its `main` interface open.
- **`btscan UNIT/K/N,ECHO/K`** scans for devices from the Shell through a
  controller registered with bt2 (unit 0 by default) and lists their
  addresses and device classes. `ECHO=<address>` instead connects to that
  device and sends an L2CAP echo, which tests outgoing connections.
- **`btprobe.usbfd`** with `btprobe.fdclass` is a diagnostic driver for
  05AC:1000. At boot it writes the module's descriptors to
  `RAM:btprobe.log`. If `SYS:btprobe.value` exists, it sends that one hex
  byte to the feature report once and logs whether the module leaves the
  bus. Do not install it together with `btswitch.fdclass`.

## Build

Build with the AmigaOS 4 cross compiler and a checkout of bt2. The bt2
checkout provides the public headers in `inc_Public`.

    make CC=ppc-amigaos-gcc BT2=../bt2

`make DEBUG=1` also logs every request that fails. The AHI mode file
`BLUETOOTH` is written by `mkmodes.py` (Python 3).

## License

GPL-2.0-or-later; see `LICENSE`. bt2 is GPL-3.0-or-later.
