/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * btle - scan for Bluetooth Low Energy devices from the Shell through a
 * controller registered with rolsen74's Bluetooth2 stack.
 *   btle [UNIT=<n>] [SECONDS=<n>] [PASSIVE]
 * Lists each advertiser with its address type, signal strength, name and
 * what its advertising data says it is (appearance, flags, 16-bit service
 * UUIDs; HID service 0x1812 marked). On a controller without Low Energy
 * (before Bluetooth 4.0) bt2 refuses the scan (BT_LE_NOT_SUPPORTED). Advertising data types and appearance values are from the
 * Bluetooth Core Specification Supplement and the Assigned Numbers.
 */
#include <exec/exec.h>
#include <dos/dos.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <interfaces/bluetooth2.h>

static const char vers[] __attribute__((used)) = "$VER: btle 0.1 (19.12.2026)";

struct ExecIFace *IExec;
struct DOSIFace *IDOS;

#define MAXDEV 32

static struct BTLEDevice dev[MAXDEV];

static const char *appearance(uint32 a)
{
	switch (a) {
	case 0x03C0: return "HID device";
	case 0x03C1: return "keyboard";
	case 0x03C2: return "mouse";
	case 0x03C3: return "joystick";
	case 0x03C4: return "gamepad";
	case 0x03C5: return "digitizer tablet";
	case 0x03C6: return "card reader";
	case 0x03C7: return "digital pen";
	case 0x03C8: return "barcode scanner";
	}
	switch (a >> 6) {
	case 1: return "phone";
	case 2: return "computer";
	case 3: return "watch";
	case 15: return "HID device";
	case 37: return "audio sink";
	}
	return NULL;
}

/* Walk one block of advertising data: length, type, data. */
static void show_ad(const uint8 *d, uint32 len)
{
	uint32 i = 0, n, k;

	while (i < len && d[i]) {
		n = d[i];
		if (i + 1 + n > len)
			break;
		const uint8 *v = &d[i + 2];
		uint32 vl = n - 1;
		switch (d[i + 1]) {
		case 0x01:
			if (vl >= 1)
				IDOS->Printf("    flags %02lx:%s%s%s\n", (uint32)v[0],
				    v[0] & 1 ? " limited-discoverable" : "",
				    v[0] & 2 ? " discoverable" : "",
				    v[0] & 4 ? " LE-only" : " also-Classic");
			break;
		case 0x02:
		case 0x03:
			IDOS->Printf("    services");
			for (k = 0; k + 1 < vl; k += 2) {
				uint32 u = v[k] | v[k + 1] << 8;
				IDOS->Printf(" %04lx%s", u, u == 0x1812 ? " (HID)" : u == 0x180F ? " (battery)" :
				    u == 0x180A ? " (device info)" : "");
			}
			IDOS->Printf("\n");
			break;
		case 0x19:
			if (vl >= 2) {
				uint32 a = v[0] | v[1] << 8;
				const char *s = appearance(a);
				IDOS->Printf("    appearance %04lx%s%s%s\n", a, s ? " (" : "", s ? s : "", s ? ")" : "");
			}
			break;
		case 0xFF:
			if (vl >= 2)
				IDOS->Printf("    manufacturer %04lx, %lu bytes\n", (uint32)(v[0] | v[1] << 8), vl - 2);
			break;
		}
		i += 1 + n;
	}
}

int32 _start(STRPTR args, int32 len, struct ExecBase *sysbase)
{
	struct Library *dosbase;
	struct MsgPort *port = NULL;
	struct IORequest *io = NULL;
	struct Bluetooth2IFace *bt = NULL;
	struct BTLERequest req;
	struct BTHCIError err;
	struct RDArgs *rda;
	int32 argv[3] = { 0, 0, 0 };
	uint32 unit = 0, seconds = 10, i;
	int32 rc = RETURN_FAIL;
	enum BTHCIResult r;
	(void)args; (void)len;

	IExec = (struct ExecIFace *)sysbase->MainInterface;
	if (!(dosbase = IExec->OpenLibrary("dos.library", 50)))
		return RETURN_FAIL;
	if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(dosbase, "main", 1, NULL))) {
		IExec->CloseLibrary(dosbase);
		return RETURN_FAIL;
	}
	if (!(rda = IDOS->ReadArgs("UNIT/K/N,SECONDS/K/N,PASSIVE/S", argv, NULL))) {
		IDOS->PrintFault(IDOS->IoErr(), "btle");
		goto out;
	}
	if (argv[0])
		unit = *(int32 *)argv[0];
	if (argv[1])
		seconds = *(int32 *)argv[1];
	IDOS->FreeArgs(rda);

	port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	io = port ? IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct IOStdReq),
	    ASOIOR_ReplyPort, port, TAG_DONE) : NULL;
	if (!io || IExec->OpenDevice(BLUETOOTH2_NAME, 0, io, 0)) {
		IDOS->Printf("cannot open %s\n", BLUETOOTH2_NAME);
		if (io) { IExec->FreeSysObject(ASOT_IOREQUEST, io); io = NULL; }
		goto out;
	}
	bt = (struct Bluetooth2IFace *)IExec->GetInterface((struct Library *)io->io_Device,
	    BLUETOOTH2_INTERFACE, BLUETOOTH2_INTERFACE_VERSION, NULL);
	if (!bt) {
		IDOS->Printf("%s has no \"%s\" interface v%ld\n", BLUETOOTH2_NAME, BLUETOOTH2_INTERFACE,
		    (int32)BLUETOOTH2_INTERFACE_VERSION);
		goto out;
	}

	{
		uint8 *p = (uint8 *)&req;
		for (i = 0; i < sizeof(req); i++)
			p[i] = 0;
	}
	req.Mode = argv[2] ? BT_LE_SCAN_PASSIVE : BT_LE_SCAN_ACTIVE;
	req.Devices = dev;
	req.Capacity = MAXDEV;
	req.Seconds = seconds;
	err.Opcode = 0;
	err.Status = 0;
	err.TransportError = 0;
	IDOS->Printf("%s Low Energy scan on unit %lu for %lu s...\n", argv[2] ? "passive" : "active", unit, seconds);
	r = bt->le_RunController(unit, &req, &err);
	IDOS->Printf("result %ld (HCI %04lx status %02lx, transport %ld)%s\n", (int32)r, (uint32)err.Opcode,
	    (uint32)err.Status, err.TransportError,
	    r == BT_LE_NOT_SUPPORTED || err.Status == 0x01
	    ? ": this controller has no Low Energy (Bluetooth 4.0 or later needed)" : "");
	for (i = 0; i < req.Count; i++) {
		struct BTLEDevice *d = &dev[i];
		IDOS->Printf("%02lx:%02lx:%02lx:%02lx:%02lx:%02lx  %s  RSSI %ld  type %lu  %s%s\n",
		    (uint32)d->Address[0], (uint32)d->Address[1], (uint32)d->Address[2],
		    (uint32)d->Address[3], (uint32)d->Address[4], (uint32)d->Address[5],
		    d->AddressType == 0 ? "public" : d->AddressType == 1 ? "random" : "other",
		    (int32)d->RSSI, (uint32)d->AdvertisingType, d->Name[0] ? d->Name : "(no name)",
		    d->Name[0] && !d->CompleteName ? " (short)" : "");
		show_ad(d->AdvertisingData, d->AdvertisingLength);
		show_ad(d->ScanResponseData, d->ScanResponseLength);
	}
	IDOS->Printf("%lu device%s%s\n", req.Count, req.Count == 1 ? "" : "s", req.Truncated ? " (list full)" : "");
	rc = r == BT_HCI_OK ? RETURN_OK : RETURN_WARN;
out:
	if (bt)
		IExec->DropInterface((struct Interface *)bt);
	if (io) {
		IExec->CloseDevice(io);
		IExec->FreeSysObject(ASOT_IOREQUEST, io);
	}
	if (port)
		IExec->FreeSysObject(ASOT_PORT, port);
	IExec->DropInterface((struct Interface *)IDOS);
	IExec->CloseLibrary(dosbase);
	return rc;
}
