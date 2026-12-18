/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * btscan - scan for Bluetooth devices from the Shell through a controller
 * registered with rolsen74's Bluetooth2 stack (bluetooth2.device).
 *   btscan [UNIT=<n>] [ECHO=<address>]
 * ECHO connects to the device and sends an L2CAP echo instead of scanning.
 */
#include <exec/exec.h>
#include <dos/dos.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <interfaces/bluetooth2.h>

static const char vers[] __attribute__((used)) = "$VER: btscan 0.1 (18.12.2026)";

struct ExecIFace *IExec;
struct DOSIFace *IDOS;

#define MAXDEV 32

int32 _start(STRPTR args, int32 len, struct ExecBase *sysbase)
{
	struct Library *dosbase;
	struct MsgPort *port = NULL;
	struct IORequest *io = NULL;
	struct Bluetooth2IFace *bt = NULL;
	struct BTInquiryDevice dev[MAXDEV];
	struct BTInquiryResult inq;
	struct BTControllerLocation loc;
	struct BTHCIError err;
	struct RDArgs *rda;
	int32 argv[2] = { 0, 0 };
	uint8 addr[6];
	uint32 unit = 0, i;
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
	if (!(rda = IDOS->ReadArgs("UNIT/K/N,ECHO/K", argv, NULL))) {
		IDOS->PrintFault(IDOS->IoErr(), "btscan");
		goto out;
	}
	if (argv[0])
		unit = *(int32 *)argv[0];
	if (argv[1]) {
		const char *a = (const char *)argv[1];
		for (i = 0; i < 6; i++) {
			uint32 v = 0, n;
			for (n = 0; n < 2; n++, a++) {
				char c = *a;
				v <<= 4;
				if (c >= '0' && c <= '9') v |= c - '0';
				else if ((c | 32) >= 'a' && (c | 32) <= 'f') v |= (c | 32) - 'a' + 10;
				else { IDOS->Printf("bad address\n"); IDOS->FreeArgs(rda); goto out; }
			}
			addr[i] = v;
			if (i < 5 && *a++ != ':') { IDOS->Printf("bad address\n"); IDOS->FreeArgs(rda); goto out; }
		}
	}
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

	if (argv[1]) {
		err.Opcode = 0;
		err.Status = 0;
		err.TransportError = 0;
		IDOS->Printf("L2CAP echo to %02lx:%02lx:%02lx:%02lx:%02lx:%02lx on unit %lu...\n",
		    (uint32)addr[0], (uint32)addr[1], (uint32)addr[2], (uint32)addr[3], (uint32)addr[4],
		    (uint32)addr[5], unit);
		r = bt->l2cap_EchoController(unit, addr, &err);
		IDOS->Printf("result %ld (HCI %04lx status %02lx, transport %ld)\n",
		    (int32)r, (uint32)err.Opcode, (uint32)err.Status, err.TransportError);
		rc = r == BT_HCI_OK ? RETURN_OK : RETURN_WARN;
		goto out;
	}
	inq.Devices = dev;
	inq.Capacity = MAXDEV;
	inq.Count = 0;
	inq.Truncated = 0;
	err.Opcode = 0;
	err.Status = 0;
	err.TransportError = 0;
	IDOS->Printf("scanning on unit %lu...\n", unit);
	r = bt->DiscoverController(unit, &loc, &inq, &err);
	IDOS->Printf("result %ld (HCI %04lx status %02lx, transport %ld), controller %04lx:%04lx\n",
	    (int32)r, (uint32)err.Opcode, (uint32)err.Status, err.TransportError,
	    (uint32)loc.VendorID, (uint32)loc.ProductID);
	for (i = 0; i < inq.Count; i++)
		IDOS->Printf("%02lx:%02lx:%02lx:%02lx:%02lx:%02lx  class %06lx  page scan mode %ld\n",
		    (uint32)dev[i].Address[0], (uint32)dev[i].Address[1], (uint32)dev[i].Address[2],
		    (uint32)dev[i].Address[3], (uint32)dev[i].Address[4], (uint32)dev[i].Address[5],
		    dev[i].ClassOfDevice, (int32)dev[i].PageScanRepetitionMode);
	IDOS->Printf("%lu device%s%s\n", inq.Count, inq.Count == 1 ? "" : "s",
	    inq.Truncated ? " (list full)" : "");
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
