# btusbhci.usbfd: USB Bluetooth transport for bt2 on AmigaOS 4.1

`btusbhci.usbfd` is a USB function driver for AmigaOS 4.1's own USB stack
(usbsys.device). It connects a USB Bluetooth controller to
[bt2](https://github.com/rolsen74/bt2), Rene W. Olsen's Bluetooth host stack
(`bluetooth2.device`). You don't need the replacement USB stack (usb2) that
bt2 normally runs on.

**Status: 0.7.** On a 17" PowerBook G4 (PowerBook5,7) and a Mac mini G4
the driver switches the built-in Apple Bluetooth module to HCI mode at
boot, resets it, reads its version and address, and registers it with
bt2. On the PowerBook, a scan from bt2's Bluetooth prefs completes, and
pairing with headphones works, including the encrypted link and ACL data
on a later connection. Audio playback and HID devices have not been tried
yet.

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

`make DEBUG=1` also logs every request that fails.

## License

GPL-2.0-or-later; see `LICENSE`. bt2 is GPL-3.0-or-later.
