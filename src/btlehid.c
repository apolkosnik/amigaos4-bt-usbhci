/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * btlehid - use a Bluetooth Low Energy keyboard or mouse (HID over GATT)
 * through a controller registered with rolsen74's Bluetooth2 stack.
 *   btlehid ADDRESS=<aa:bb:cc:dd:ee:ff> [UNIT=<n>] [RANDOM] [REPAIR] [FORGET] [VERBOSE]
 *   btlehid ALL [UNIT=<n>] [VERBOSE]
 * Take the address and its type (public or random) from btle. The first
 * time, bt2 pairs and keeps the bond; for a keyboard it shows a passkey to
 * type on it, then Enter. Input goes to the system until the device goes
 * away or Ctrl-C. REPAIR pairs again; FORGET deletes the bond and stops.
 * ALL uses every paired device at the same time and connects each one
 * whenever it wakes up, until Ctrl-C; pair them one by one first. It also
 * waits for the controller, and starts again when that was unplugged, so it
 * can run from S:User-Startup:  Run >NIL: C:btlehid ALL
 * Needs a bt2 with the "lehid" interface and a Bluetooth 4.0 or later
 * controller.
 */
#include <exec/exec.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <interfaces/bluetooth2.h>
#include <interfaces/bluetooth2lehid.h>

static const char vers[] __attribute__((used)) = "$VER: btlehid 0.2 (28.12.2026)";

struct ExecIFace *IExec;
struct DOSIFace *IDOS;

static struct session {
	struct Bluetooth2LEHIDIFace *bt;
	struct Task *parent;
	struct Task *worker;
	uint32 unit;
	struct BTLEHIDInput in;
	struct BTHCIError err;
	enum BTHCIResult result;
	volatile uint32 done;
} s;

static int32 worker(STRPTR args, int32 len, struct ExecBase *sysbase)
{
	(void)args; (void)len; (void)sysbase;
	s.result = s.bt->ConnectController(s.unit, &s.in, &s.err);
	IExec->Forbid();
	s.done = 1;
	IExec->Signal(s.parent, SIGBREAKF_CTRL_F);
	return 0;	/* exits inside Forbid: the parent cannot signal a dead task */
}

static int hexval(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

static int parse_address(const char *t, uint8 *a)
{
	int i, h, l;

	for (i = 0; i < 6; i++) {
		if ((h = hexval(t[0])) < 0 || (l = hexval(t[1])) < 0)
			return 0;
		a[i] = h << 4 | l;
		t += 2;
		if (i < 5) {
			if (*t != ':' && *t != '-')
				return 0;
			t++;
		}
	}
	return *t == 0;
}

/* Core spec Vol 3 Part H, 3.5.5 */
static const char *smp_reason(uint32 r)
{
	switch (r) {
	case 1: return "passkey entry failed";
	case 2: return "OOB not available";
	case 3: return "authentication requirements";
	case 4: return "confirm value failed (wrong passkey?)";
	case 5: return "pairing not supported";
	case 6: return "encryption key size";
	case 7: return "command not supported";
	case 8: return "unspecified reason";
	case 9: return "repeated attempts";
	case 10: return "invalid parameters";
	}
	return "?";
}

static void show_report(const struct BTHIDReport *r)
{
	uint32 i;

	IDOS->Printf("  report %s%ld:",
	    r->ID == BT_HID_BOOT_KEYBOARD ? "keyboard " : r->ID == BT_HID_POINTER ? "pointer " :
	    r->ID == BT_HID_CONSUMER ? "consumer " : "", (int32)r->ID);
	for (i = 0; i < r->Length && i < 16; i++)
		IDOS->Printf(" %02lx", (uint32)r->Data[i]);
	IDOS->Printf("\n");
}

int32 _start(STRPTR args, int32 len, struct ExecBase *sysbase)
{
	struct Library *dosbase;
	struct MsgPort *port = NULL;
	struct IORequest *io = NULL;
	struct RDArgs *rda;
	int32 argv[7] = { 0, 0, 0, 0, 0, 0, 0 };
	int32 rc = RETURN_FAIL;
	uint8 address[6];
	uint32 i, random, repair, forget, verbose, all, seen = 0, shown = 0, cancelled = 0, connected = 0, retries = 0;
	enum BTHCIResult last = BT_HCI_OK;
	const char *phase = NULL;
	(void)args; (void)len;

	IExec = (struct ExecIFace *)sysbase->MainInterface;
	if (!(dosbase = IExec->OpenLibrary("dos.library", 50)))
		return RETURN_FAIL;
	if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(dosbase, "main", 1, NULL))) {
		IExec->CloseLibrary(dosbase);
		return RETURN_FAIL;
	}
	for (i = 0; i < sizeof(s); i++)
		((volatile uint8 *)&s)[i] = 0;

	if (!(rda = IDOS->ReadArgs("ADDRESS,UNIT/K/N,RANDOM/S,REPAIR/S,FORGET/S,VERBOSE/S,ALL/S", argv, NULL))) {
		IDOS->PrintFault(IDOS->IoErr(), "btlehid");
		goto out;
	}
	all = argv[6] != 0;
	for (i = 0; i < 6; i++)
		address[i] = 0;			/* zeros: every bonded device */
	if (all ? argv[0] || argv[2] || argv[3] || argv[4] : !argv[0]) {
		IDOS->Printf("btlehid: give an ADDRESS, or ALL alone\n");
		IDOS->FreeArgs(rda);
		goto out;
	}
	if (!all && !parse_address((const char *)argv[0], address)) {
		IDOS->Printf("btlehid: address like 12:34:56:78:9a:bc, as btle lists it\n");
		IDOS->FreeArgs(rda);
		goto out;
	}
	if (argv[1])
		s.unit = *(int32 *)argv[1];
	random = argv[2] != 0;
	repair = argv[3] != 0;
	forget = argv[4] != 0;
	verbose = argv[5] != 0;
	IDOS->FreeArgs(rda);

	port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	io = port ? IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct IOStdReq),
	    ASOIOR_ReplyPort, port, TAG_DONE) : NULL;
	if (!io || IExec->OpenDevice(BLUETOOTH2_NAME, 0, io, 0)) {
		IDOS->Printf("cannot open %s\n", BLUETOOTH2_NAME);
		if (io) { IExec->FreeSysObject(ASOT_IOREQUEST, io); io = NULL; }
		goto out;
	}
	s.bt = (struct Bluetooth2LEHIDIFace *)IExec->GetInterface((struct Library *)io->io_Device,
	    BLUETOOTH2_LEHID_INTERFACE, BLUETOOTH2_LEHID_VERSION, NULL);
	if (!s.bt) {
		IDOS->Printf("this %s has no Low Energy HID (needs its \"%s\" interface v%ld)\n", BLUETOOTH2_NAME,
		    BLUETOOTH2_LEHID_INTERFACE, (int32)BLUETOOTH2_LEHID_VERSION);
		goto out;
	}

	if (forget) {
		enum BTHCIResult r = s.bt->Forget(s.unit, address);
		IDOS->Printf("%s\n", r == BT_HCI_OK ? "bond deleted" : r == BT_HCI_NO_SAVED_KEY ? "no bond saved" :
		    r == BT_HCI_NO_CONTROLLER ? "no such unit" : "could not delete the bond");
		rc = r == BT_HCI_OK || r == BT_HCI_NO_SAVED_KEY ? RETURN_OK : RETURN_WARN;
		goto out;
	}

	for (i = 0; i < 6; i++)
		s.in.Input.Monitor.Address[i] = address[i];
	s.in.AddressType = random;
	s.in.Forget = repair;
	s.parent = IExec->FindTask(NULL);
again:
	IExec->SetSignal(0, SIGBREAKF_CTRL_F);
	s.done = 0;
	seen = connected = 0;

	s.worker = (struct Task *)IDOS->CreateNewProcTags(
	    NP_Entry, worker, NP_Name, "btlehid session", NP_Child, TRUE,
	    NP_Input, 0, NP_Output, 0, NP_CloseInput, FALSE, NP_CloseOutput, FALSE, TAG_DONE);
	if (!s.worker) {
		IDOS->Printf("btlehid: cannot start the session process\n");
		goto out;
	}
	if (all && retries)
		;
	else if (all)
		IDOS->Printf("connecting all paired devices on unit %lu; Ctrl-C ends it\n", s.unit);
	else
	    IDOS->Printf("connecting to %02lx:%02lx:%02lx:%02lx:%02lx:%02lx (%s) on unit %lu; Ctrl-C ends it\n",
	    (uint32)address[0], (uint32)address[1], (uint32)address[2], (uint32)address[3],
	    (uint32)address[4], (uint32)address[5], random ? "random" : "public", s.unit);

	while (!s.done) {
		uint32 sig = IExec->SetSignal(0, SIGBREAKF_CTRL_C);

		if ((sig & SIGBREAKF_CTRL_C) && !cancelled) {
			cancelled = 1;
			__atomic_store_n(&s.in.Input.Monitor.Cancel, 1, __ATOMIC_RELAXED);
			IExec->Forbid();
			if (!s.done)
				IExec->Signal(s.worker, SIGBREAKF_CTRL_C);
			IExec->Permit();
			IDOS->Printf("stopping\n");
		}
		if (all && s.in.Input.Monitor.Count != connected) {
			connected = s.in.Input.Monitor.Count;
			IDOS->Printf("%lu connected\n", connected);
		}
		if (all)
			phase = s.in.Phase;
		if (s.in.Phase != phase) {
			phase = s.in.Phase;
			IDOS->Printf("%s\n", phase ? phase : "running: use the device");
		}
		if (s.in.PasskeyShown && !shown) {
			shown = 1;
			IDOS->Printf("\n  type %06lu on the keyboard, then Enter\n\n", s.in.Passkey);
		}
		if (!s.in.PasskeyShown)
			shown = 0;
		if (s.in.Reports != seen) {
			if (verbose)
				show_report(&s.in.Last);
			else if (seen == 0)
				IDOS->Printf("input is arriving\n");
			seen = s.in.Reports;
		}
		IDOS->Delay(5);
	}

	if (all && !cancelled && s.result != BT_RFCOMM_CANCELLED && s.result != BT_HCI_NO_SAVED_KEY) {
		/* no controller yet, or it went away */
		if (!retries || s.result != last)
			IDOS->Printf("waiting for the controller (result %lu)\n", (uint32)s.result);
		last = s.result;
		retries++;
		for (i = 0; i < 10; i++) {
			if (IExec->SetSignal(0, SIGBREAKF_CTRL_C) & SIGBREAKF_CTRL_C) {
				cancelled = 1;
				break;
			}
			IDOS->Delay(25);
		}
		if (!cancelled)
			goto again;
		s.result = BT_RFCOMM_CANCELLED;
	}

	IDOS->Printf("ended: result %lu (HCI %04lx status %02lx, transport %ld)",
	    (uint32)s.result, (uint32)s.err.Opcode, (uint32)s.err.Status, s.err.TransportError);
	if (s.in.Phase)
		IDOS->Printf(" during %s", s.in.Phase);
	IDOS->Printf("; %lu reports%s\n", s.in.Reports,
	    s.in.Bonded == 2 ? ", newly paired" : s.in.Bonded == 1 ? ", saved bond" : "");
	if (s.in.SMPReason)
		IDOS->Printf("pairing failed: %s (%lu)\n", smp_reason(s.in.SMPReason), (uint32)s.in.SMPReason);
	if (s.result == BT_HCI_UNSUPPORTED)
		IDOS->Printf("the unit's driver cannot run it (btusbhci 0.9 or later needed, with ACL endpoints)\n");
	else if (s.result == BT_HCI_NO_CONTROLLER)
		IDOS->Printf("no controller at unit %lu\n", s.unit);
	else if (s.result == BT_HCI_READ_ERROR && s.in.Phase && s.in.Phase[0] == 'c' && s.in.Phase[3] == 'n')
		IDOS->Printf("the device did not answer in 30 s: wake it or put it in pairing mode, and check the address type\n");
	else if (s.result == BT_ACL_READ_ERROR && s.in.Phase && s.in.Phase[0] == 'p')
		IDOS->Printf("pairing timed out (a passkey must be typed within 30 s)\n");
	else if (s.result == BT_HID_DISCONNECTED)
		IDOS->Printf("the device disconnected: %s\n", s.err.Status == 0x08 ? "link lost (supervision timeout)" :
		    s.err.Status == 0x13 ? "it ended the link" : s.err.Status == 0x22 ? "it stopped answering the link layer" :
		    s.err.Status == 0x3e ? "the link never came up" : s.err.Status == 0x05 ? "authentication failed" :
		    s.err.Status == 0x02 ? "the link was gone" : "see the status above");
	else if ((s.result == BT_HCI_WRITE_ERROR || s.result == BT_HCI_READ_ERROR || s.result == BT_ACL_READ_ERROR)
	    && s.err.TransportError != BT_HCI_TRANSPORT_TIMEOUT)
		IDOS->Printf("the adapter stopped answering USB (transport %ld)\n", s.err.TransportError);
	rc = s.result == BT_HCI_OK || s.result == BT_RFCOMM_CANCELLED || s.result == BT_HID_DISCONNECTED ?
	    RETURN_OK : RETURN_WARN;

out:
	if (s.bt)
		IExec->DropInterface((struct Interface *)s.bt);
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
