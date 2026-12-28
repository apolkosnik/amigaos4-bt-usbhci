/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * btusbhci.usbfd - USB Bluetooth HCI transport for bt2 (bluetooth2.device)
 * on the native AmigaOS 4.1 USB stack.
 *
 * An interface function driver for Bluetooth HCI interfaces (class E0,
 * subclass 01, protocol 01) as the Bluetooth Core specification's USB
 * transport layer describes them:
 *   - HCI commands go to the device as class requests on endpoint 0;
 *   - HCI events come from the interrupt IN endpoint;
 *   - ACL data goes out on the bulk OUT and comes in on the bulk IN
 *     endpoint of the same interface.
 * SCO (the isochronous second interface) is not supported.
 *
 * Each transport call does one USB transfer and waits for it, for at most
 * HCI_POLL_US. Nothing is lost by not polling: the controller holds events
 * and ACL data until the host asks. bluetooth2.device puts the chunks
 * (one USB packet each) back together into HCI packets.
 *
 * Low Energy keyboard and mouse sessions are the exception: there both IN
 * endpoints are read all the time, and chunks from the one that is not being
 * waited for are queued (see take_other()).
 *
 * A Realtek RTL8761B gets its firmware from RTL_FIRMWARE first (rtlfw.h).
 *
 * Once the controller answers HCI Reset, the driver registers it with
 * bluetooth2.device and serves the stack's requests on its own task until
 * the device goes away.
 */
#define __NOLIBBASE__
#define __NOGLOBALIFACE__
#include <stddef.h>
#include <stdarg.h>
#include <exec/exec.h>
#include <exec/resident.h>
#include <exec/interfaces.h>
#include <exec/libraries.h>
#include <dos/dos.h>
#include <devices/timer.h>
#include <usb/usb.h>
#include <usb/system.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/utility.h>
#include <proto/usbsys.h>
#include <interfaces/bluetooth2.h>
#include <interfaces/bluetooth2audio.h>
#include <interfaces/bluetooth2lehid.h>
#include "rtlfw.h"

#define LIBNAME  "btusbhci.usbfd"
#define VERSION  0
#define REVISION 12
#define VSTRING  "btusbhci.usbfd 0.12 (28.12.2026)\r\n"

static const char __attribute__((used)) vtag[] = "$VER: btusbhci.usbfd 0.12 (28.12.2026)";

#ifndef BTUSB_DEBUG
#define BTUSB_DEBUG 0
#endif
#ifndef LOGFILE
#define LOGFILE "RAM:btusbhci.log"
#endif
#define LOG(...) logf(__VA_ARGS__)
#define DBG(...) do { if (BTUSB_DEBUG) LOG(__VA_ARGS__); } while (0)

/* Entry point if someone runs the file: do nothing. */
int32 _start(void)
{
	return RETURN_FAIL;
}

struct ExecIFace *IExec;
static struct DOSIFace *IDOS;
static struct UtilityIFace *IUtility;
static struct SignalSemaphore *logsem;	/* one writer at a time: a task runs per interface */

/* Log a line to the serial debug output and, as the kernel's debug
   buffer is not always readable, to LOGFILE too. */
static void VARARGS68K logf(const char *fmt, ...)
{
	char line[256];
	va_list ap;
	BPTR fh;

	if (!IUtility)
		return;
	va_startlinear(ap, fmt);
	if (BTUSB_DEBUG >= 2 && IDOS) {
		/* time of day to the tick (20 ms) so waits can be measured */
		struct DateStamp ds;
		uint32 n;
		IDOS->DateStamp(&ds);
		IUtility->SNPrintf(line, sizeof(line), "%02ld:%02ld:%02ld.%02ld ", ds.ds_Minute / 60,
		    ds.ds_Minute % 60, ds.ds_Tick / 50, (ds.ds_Tick % 50) * 2);
		n = IUtility->Strlen(line);
		IUtility->VSNPrintf(line + n, sizeof(line) - n, fmt, va_getlinearva(ap, APTR));
	} else
		IUtility->VSNPrintf(line, sizeof(line), fmt, va_getlinearva(ap, APTR));
	va_end(ap);
	IExec->DebugPrintF("btusbhci: %s", line);
	if (!IDOS || !logsem)
		return;
	/* Two tasks that open the file and seek to its end at the same time
	   write at the same position, and one line overwrites the other. */
	IExec->ObtainSemaphore(logsem);
	fh = IDOS->Open(LOGFILE, MODE_READWRITE);
	if (fh) {
		IDOS->ChangeFilePosition(fh, 0, OFFSET_END);
		IDOS->FPuts(fh, line);
		IDOS->Close(fh);
	}
	IExec->ReleaseSemaphore(logsem);
}

/* ENV:Bluetooth2/btusbhci-off names controllers to keep switched off,
   as VVVV:PPPP (hex) separated by spaces, e.g. "05AC:8204": such a one
   is reset, which leaves its radio idle (no scans, no links), and let
   go instead of offered to bt2. */
static int switched_off(uint32 vid, uint32 pid)
{
	char list[128], id[10];
	int32 n, i, j;

	if (!IDOS || !IUtility)
		return 0;
	n = IDOS->GetVar("Bluetooth2/btusbhci-off", list, sizeof(list), GVF_GLOBAL_ONLY);
	if (n <= 0)
		return 0;
	IUtility->SNPrintf(id, sizeof(id), "%04lx:%04lx", vid, pid);
	for (i = 0; i + 9 <= n; i++) {
		for (j = 0; j < 9 && IUtility->ToLower(list[i + j]) == IUtility->ToLower(id[j]); j++)
			;
		if (j == 9)
			return 1;
	}
	return 0;
}

struct BtBase {
	struct Library lib;
	BPTR seglist;
};

#define HCI_POLL_US	1500000		/* one read waits this long at most */
#define HCI_WRITE_US	5000000		/* a command or ACL write */
#define BT2_WAIT_S	300		/* how long to wait for bluetooth2.device */
#define BT2_RETRY_S	2
#define HCI_CMD_MAX	(3 + 255)
#define ACL_OUT_MAX	(4 + 1021)
#define RTL_FIRMWARE	"DEVS:Firmware/rtl_bt/rtl8761bu_fw.bin"	/* from the user */
#define RTL_FILE_MAX	(256 * 1024)
#define READ_ERR_MAX	3		/* USB read errors in a row passed off as timeouts */


#define PROBE_HAS(p, f) \
	((p)->Message.mn_Length >= offsetof(struct BTControllerProbe, f) + sizeof((p)->f))

/* Chunks from one IN endpoint, taken while the other one is waited for */
#define INQ_CHUNKS	256		/* about 2 s of a mouse in use */
#define INQ_BYTES	64
struct inq {
	uint32 in, used;
	struct {
		uint32 n;
		uint8 d[INQ_BYTES];
	} c[INQ_CHUNKS];
	uint8 out[INQ_BYTES];		/* the chunk handed to bt2 */
};

/* the transport's own state, the Context of the bt2 transport calls */
struct hci {
	struct USBSysIFace *IUSBSys;
	struct Bluetooth2LEHIDIFace *lehid;	/* Low Energy keyboards and mice, if bt2 has it */
	struct IORequest *usbreq;	/* the stack's request (control transfers) */
	struct USBIOReq *io;		/* ACL writes */
	struct USBIOReq *io_evt, *io_acl;	/* reads, left pending across calls */
	uint8 evt_busy, acl_busy;
	struct TimeRequest *tr;
	struct MsgPort *noteport;	/* detach notes */
	uint32 usbsig, timersig, notesig;
	struct UsbInterface *ifc;
	struct UsbEndPoint *ep0, *ep_evt, *ep_in, *ep_out;
	uint8 ifnum, evt_addr, in_addr, out_addr;
	uint16 evt_max, in_max;
	uint8 cmd_rtype;		/* 0x20 (device) or 0x21 (interface) */
	uint8 hci_ver;			/* HCI version; 0 until read */
	uint8 gone;			/* detached */
	uint8 evt_errs, acl_errs;	/* read errors in a row */
	uint8 *evt_buf, *acl_buf, *cmd_buf, *out_buf;
	uint32 n_cmd, n_evt, n_aclout, n_aclin, n_timeout, n_err;
	uint8 audio_polled;		/* bt2's audio-route has PlayPolled (version 2) */
	uint8 both;			/* a Low Energy session runs: see take_other() */
	struct inq *evtq, *aclq;	/* allocated for the first such session */
};

/* ---- USB transfers ---- */

static void note_poll(struct hci *h)
{
	struct Message *m;

	while ((m = IExec->GetMsg(h->noteport))) {
		uint16 type = ((struct USBNotifyMsg *)m)->Type;

		if (type == USBNM_TYPE_INTERFACEDETACH || type == USBNM_TYPE_FUNCTIONDETACH)
			h->gone = 1;
		IExec->ReplyMsg(m);
	}
}

/* One transfer on a non-control endpoint, waited for at most us
   microseconds. Returns 0, USBERR_TIMEOUT, USBERR_DETACHED or the stack's
   error; *actual gets the byte count. */
static int32 xfer(struct hci *h, struct UsbEndPoint *ep, uint16 cmd, APTR buf, uint32 len,
    uint32 us, uint32 *actual)
{
	struct USBIOReq *io = h->io;
	int32 err;
	int done = 0, timed_out = 0;

	*actual = 0;
	if (h->gone)
		return USBERR_DETACHED;

	io->io_Command = cmd;
	io->io_EndPoint = ep;
	io->io_Data = buf;
	io->io_Length = len;
	io->io_SetupData = NULL;
	io->io_SetupLength = 0;
	io->io_Actual = 0;
	io->io_TimeOut = 0;	/* our own timer limits the wait */
	io->io_UsbFlags = 0;
	IExec->SetSignal(0, h->timersig);
	IExec->SendIO((struct IORequest *)io);

	h->tr->Request.io_Command = TR_ADDREQUEST;
	h->tr->Time.Seconds = us / 1000000;
	h->tr->Time.Microseconds = us % 1000000;
	IExec->SendIO((struct IORequest *)h->tr);

	while (!done) {
		IExec->Wait(h->usbsig | h->timersig | h->notesig);
		if (IExec->CheckIO((struct IORequest *)io)) {
			done = 1;
			break;
		}
		note_poll(h);
		if (h->gone || IExec->CheckIO((struct IORequest *)h->tr)) {
			timed_out = !h->gone;
			IExec->AbortIO((struct IORequest *)io);
			done = 1;
		}
	}
	IExec->WaitIO((struct IORequest *)io);
	if (!IExec->CheckIO((struct IORequest *)h->tr))
		IExec->AbortIO((struct IORequest *)h->tr);
	IExec->WaitIO((struct IORequest *)h->tr);

	*actual = io->io_Actual;
	err = io->io_Error;
	if (h->gone)
		return USBERR_DETACHED;
	if (timed_out) {
		/* Aborting the transfer can leave the data toggle out of step,
		   and the device would then drop the next packet as a repeat.
		   Clearing the endpoint resets the toggle on both sides. */
		h->IUSBSys->USBEPDestall(h->usbreq, ep);
	}
	if (timed_out && !*actual)
		return USBERR_TIMEOUT;
	if (err == USBERR_STALL) {
		LOG("%s endpoint stalled, clearing\n", cmd == CMD_READ ? "IN" : "OUT");
		h->IUSBSys->USBEPDestall(h->usbreq, ep);
	}
	if (timed_out)
		return 0;	/* aborted after part of it came in: use that part */
	return err;
}

/* Queue a read on an IN endpoint, unless one is pending already. */
static void queue_read(struct USBIOReq *io, uint8 *busy, struct UsbEndPoint *ep, APTR buf, uint32 len)
{
	if (*busy)
		return;
	io->io_Command = CMD_READ;
	io->io_EndPoint = ep;
	io->io_Data = buf;
	io->io_Length = len;
	io->io_SetupData = NULL;
	io->io_SetupLength = 0;
	io->io_Actual = 0;
	io->io_TimeOut = 0;
	io->io_UsbFlags = 0;
	IExec->SendIO((struct IORequest *)io);
	*busy = 1;
}

/* Read what an IN endpoint has into its queue and leave a read pending on
   it. A failed read is left for the endpoint's own reader. If bt2 does not
   take the chunks for so long that the queue is full, the oldest goes: a
   dongle that is not read any more would stop answering commands too. */
static void take(struct USBIOReq *io, uint8 *busy, struct UsbEndPoint *ep, uint8 *buf, uint32 max, struct inq *q)
{
	while (max <= INQ_BYTES) {
		uint32 i, n;

		queue_read(io, busy, ep, buf, max);
		if (!IExec->CheckIO((struct IORequest *)io) || io->io_Error)
			return;
		IExec->WaitIO((struct IORequest *)io);
		*busy = 0;
		n = io->io_Actual;
		if (!n || n > INQ_BYTES)
			continue;
		for (i = 0; i < n; i++)
			q->c[q->in].d[i] = buf[i];
		q->c[q->in].n = n;
		q->in = (q->in + 1) % INQ_CHUNKS;
		if (q->used < INQ_CHUNKS)
			q->used++;
	}
}

/* The oldest chunk of a queue: its length, 0 if there is none. */
static uint32 take_queued(struct inq *q, const uint8 **data)
{
	uint32 i, n, k;

	if (!q || !q->used)
		return 0;
	k = (q->in + INQ_CHUNKS - q->used) % INQ_CHUNKS;
	n = q->c[k].n;
	for (i = 0; i < n; i++)
		q->out[i] = q->c[k].d[i];
	q->used--;
	*data = q->out;
	return n;
}

/* A CSR Bluetooth 4.0 dongle (0A12:0001) holds everything back while either
   an event or ACL data waits to be read, and then loses a Low Energy link.
   So while such a session waits on one endpoint, the other one is read here
   and its chunks are kept until bt2 asks for them. */
static void take_other(struct hci *h, struct USBIOReq *io)
{
	if (io == h->io_acl)
		take(h->io_evt, &h->evt_busy, h->ep_evt, h->evt_buf, h->evt_max, h->evtq);
	else if (h->ep_in)
		take(h->io_acl, &h->acl_busy, h->ep_in, h->acl_buf, h->in_max, h->aclq);
}

/*
 * A read on the event (interrupt) or ACL (bulk) IN endpoint. Aborting an
 * IN transfer can leave the host's data toggle out of step with the
 * device, and the device's next packet is then dropped as a repeat: an
 * HCI event lost for good. So a read that has not finished after us
 * microseconds stays queued, and the next call waits for the same one.
 * Returns 0 (with *actual), USBERR_TIMEOUT, USBERR_DETACHED or the stack's
 * error.
 */
static int32 read_pending(struct hci *h, struct USBIOReq *io, uint8 *busy, struct UsbEndPoint *ep,
    APTR buf, uint32 len, uint32 us, uint32 *actual)
{
	int32 err;
	int both = us && h->both;

	*actual = 0;
	if (h->gone)
		return USBERR_DETACHED;
	queue_read(io, busy, ep, buf, len);
	if (both)
		take_other(h, io);
	if (!IExec->CheckIO((struct IORequest *)io)) {
		if (!us)
			return USBERR_TIMEOUT;	/* a poll: nothing yet, and no wait */
		IExec->SetSignal(0, h->timersig);
		h->tr->Request.io_Command = TR_ADDREQUEST;
		h->tr->Time.Seconds = us / 1000000;
		h->tr->Time.Microseconds = us % 1000000;
		IExec->SendIO((struct IORequest *)h->tr);
		/* the USB signal is shared with the other pending read: test
		   this request itself after every wake-up */
		while (!IExec->CheckIO((struct IORequest *)io) && !IExec->CheckIO((struct IORequest *)h->tr)) {
			IExec->Wait(h->usbsig | h->timersig | h->notesig);
			note_poll(h);
			if (h->gone)
				break;
			if (both)
				take_other(h, io);
		}
		if (!IExec->CheckIO((struct IORequest *)h->tr))
			IExec->AbortIO((struct IORequest *)h->tr);
		IExec->WaitIO((struct IORequest *)h->tr);
	}
	if (h->gone)
		return USBERR_DETACHED;
	if (!IExec->CheckIO((struct IORequest *)io))
		return USBERR_TIMEOUT;		/* still queued: next time */
	IExec->WaitIO((struct IORequest *)io);
	*busy = 0;
	*actual = io->io_Actual;
	err = io->io_Error;
	if (err == USBERR_STALL) {
		LOG("IN endpoint %02lx stalled, clearing\n", (uint32)(ep == h->ep_evt ? h->evt_addr : h->in_addr));
		h->IUSBSys->USBEPDestall(h->usbreq, ep);
	}
	return err;
}

/* Wait the given number of seconds, or less if the device goes away. */
static void delay(struct hci *h, uint32 seconds)
{
	if (h->gone)
		return;
	IExec->SetSignal(0, h->timersig);
	h->tr->Request.io_Command = TR_ADDREQUEST;
	h->tr->Time.Seconds = seconds;
	h->tr->Time.Microseconds = 0;
	IExec->SendIO((struct IORequest *)h->tr);
	while (!IExec->CheckIO((struct IORequest *)h->tr)) {
		IExec->Wait(h->timersig | h->notesig);
		note_poll(h);
		if (h->gone) {
			IExec->AbortIO((struct IORequest *)h->tr);
			break;
		}
	}
	IExec->WaitIO((struct IORequest *)h->tr);
}

/* ---- the bt2 transport ---- */

static int32_t hci_start_command(void *context, const uint8_t *command, uint32_t length)
{
	struct hci *h = context;
	int32 err;
	uint32 i;

	if (h->gone)
		return USBERR_DETACHED;
	if (!command || length < 3 || length > HCI_CMD_MAX)
		return USBERR_BADARGS;
	for (i = 0; i < length; i++)
		h->cmd_buf[i] = command[i];
	/* Create Connection: the packet type bits 1, 2, 8, 9, 12 and 13 say
	   which EDR packets not to use since Bluetooth 2.0 (HCI version 3).
	   They are reserved before that, and a 1.2 controller refuses the
	   command (status 0x12) when they are set. */
	if (h->hci_ver && h->hci_ver < 3 && length >= 3 + 13 &&
	    command[0] == 0x05 && command[1] == 0x04) {
		uint16 pt = h->cmd_buf[9] | (h->cmd_buf[10] << 8);
		if (pt & 0x3306) {
			DBG("Create Connection: packet types %04lx -> %04lx (no EDR before 2.0)\n",
			    (uint32)pt, (uint32)(pt & ~0x3306));
			pt &= ~0x3306;
			h->cmd_buf[9] = pt & 0xff;
			h->cmd_buf[10] = pt >> 8;
		}
	}
	note_poll(h);

	err = h->IUSBSys->USBEPControlXfer(h->usbreq, h->ep0, 0 /* bRequest */,
	    h->cmd_rtype, 0, h->cmd_rtype == 0x21 ? h->ifnum : 0, h->cmd_buf, length, TAG_DONE);
	if (err == USBERR_STALL) {
		/* some controllers want the interface as the recipient */
		uint8 other = h->cmd_rtype == 0x20 ? 0x21 : 0x20;

		err = h->IUSBSys->USBEPControlXfer(h->usbreq, h->ep0, 0, other, 0,
		    other == 0x21 ? h->ifnum : 0, h->cmd_buf, length, TAG_DONE);
		if (!err) {
			LOG("HCI commands go to the %s\n", other == 0x21 ? "interface" : "device");
			h->cmd_rtype = other;
		}
	}
	h->n_cmd++;
	if (err) {
		h->n_err++;
		DBG("command %04lx failed, error %ld\n",
		    (uint32)(command[0] | (command[1] << 8)), err);
	}
	return err;
}

/* A failed read loses one USB packet, much as a timeout does. bt2 ends
   the whole operation (a HID session too) on any other error, so a few
   errors in a row are reported as timeouts, which bt2 rides out. */
static int32_t read_error(int32 err, uint8 *errs)
{
	if (err == USBERR_DETACHED || ++*errs > READ_ERR_MAX)
		return err;
	return BT_HCI_TRANSPORT_TIMEOUT;
}

static int32_t hci_read_event_chunk(void *context, const uint8_t **data, uint32_t *length)
{
	struct hci *h = context;
	uint32 actual;
	int32 err;

	*data = h->evt_buf;
	*length = 0;
	actual = take_queued(h->evtq, data);
	if (actual)
		err = 0;
	else
		err = read_pending(h, h->io_evt, &h->evt_busy, h->ep_evt, h->evt_buf, h->evt_max, HCI_POLL_US, &actual);
	if (err == USBERR_TIMEOUT || (!err && !actual)) {
		h->n_timeout++;
		if (h->both)
			DBG("no event (%ld): ACL queue %lu, read %s, error %ld, %lu in %lu out\n", err, h->aclq->used,
			    !h->acl_busy ? "not queued" : IExec->CheckIO((struct IORequest *)h->io_acl) ? "done" : "pending",
			    (int32)h->io_acl->io_Error, h->n_aclin, h->n_aclout);
		return BT_HCI_TRANSPORT_TIMEOUT;
	}
	if (err) {
		h->n_err++;
		LOG("event read failed: error %ld, %ld bytes\n", err, actual);
		return read_error(err, &h->evt_errs);
	}
	h->evt_errs = 0;
	*length = actual;
	h->n_evt++;
	if (BTUSB_DEBUG) {
		uint32 i;
		char line[3 * 16 + 1];
		for (i = 0; i < actual && i < 16; i++) {
			static const char hx[] = "0123456789abcdef";
			line[3 * i] = hx[(*data)[i] >> 4];
			line[3 * i + 1] = hx[(*data)[i] & 15];
			line[3 * i + 2] = ' ';
		}
		line[3 * i] = 0;
		LOG("event chunk %ld: %s\n", actual, line);
	}
	return 0;
}

/* DEBUG=2: the first bytes of an ACL packet (handle, length, L2CAP header). */
static void dump_acl(const char *dir, const uint8 *p, uint32 n)
{
	static const char hx[] = "0123456789abcdef";
	char line[3 * 32 + 1];
	uint32 i;

	for (i = 0; i < n && i < 32; i++) {
		line[3 * i] = hx[p[i] >> 4];
		line[3 * i + 1] = hx[p[i] & 15];
		line[3 * i + 2] = ' ';
	}
	line[3 * i] = 0;
	LOG("ACL %s %ld: %s\n", dir, n, line);
}

static int32_t hci_write_acl(void *context, const uint8_t *packet, uint32_t length)
{
	struct hci *h = context;
	uint32 actual, i;
	int32 err;

	if (!h->ep_out)
		return USBERR_NOENDPOINT;
	if (!packet || length < 4 || length > ACL_OUT_MAX)
		return USBERR_BADARGS;
	for (i = 0; i < length; i++)
		h->out_buf[i] = packet[i];
	if (BTUSB_DEBUG >= 2)
		dump_acl("out", h->out_buf, length);
	err = xfer(h, h->ep_out, CMD_WRITE, h->out_buf, length, HCI_WRITE_US, &actual);
	if (!err && actual != length)
		err = USBERR_BADLENGTH;
	if (err)
		h->n_err++;
	else
		h->n_aclout++;
	return err;
}

/* us = 0: a poll, which returns at once when nothing has arrived */
static int32_t read_acl_chunk(struct hci *h, const uint8_t **data, uint32_t *length, uint32 us)
{
	uint32 actual;
	int32 err;

	*data = h->acl_buf;
	*length = 0;
	if (!h->ep_in)
		return USBERR_NOENDPOINT;
	actual = take_queued(h->aclq, data);
	if (actual)
		err = 0;
	else
		err = read_pending(h, h->io_acl, &h->acl_busy, h->ep_in, h->acl_buf, h->in_max, us, &actual);
	if (err == USBERR_TIMEOUT || (!err && !actual)) {
		if (!us)
			return BT_HCI_TRANSPORT_TIMEOUT;
		h->n_timeout++;
		if (BTUSB_DEBUG >= 2)
			LOG("ACL in: timeout (%s)\n", err ? "nothing yet" : "empty packet");
		return BT_HCI_TRANSPORT_TIMEOUT;
	}
	if (err) {
		h->n_err++;
		LOG("ACL read failed: error %ld, %ld bytes\n", err, actual);
		return read_error(err, &h->acl_errs);
	}
	h->acl_errs = 0;
	*length = actual;
	h->n_aclin++;
	if (BTUSB_DEBUG >= 2)
		dump_acl("in", *data, actual);
	return 0;
}

static int32_t hci_read_acl_chunk(void *context, const uint8_t **data, uint32_t *length)
{
	return read_acl_chunk(context, data, length, HCI_POLL_US);
}

/* For bt2 while it streams audio: lets it answer the headphones, such as
   their AVRCP buttons, between media packets. */
static int32_t hci_poll_acl_chunk(void *context, const uint8_t **data, uint32_t *length)
{
	return read_acl_chunk(context, data, length, 0);
}

/* ---- serving bluetooth2.device ---- */

/* ---- Realtek firmware ---- */

/* rtlfw.h's way to the controller: one command and its Command Complete. */
static int rtl_run_command(void *context, const uint8_t *cmd, uint32_t len, uint8_t *reply, uint32_t want)
{
	struct hci *h = context;
	uint8 ev[2 + 255];
	uint32 have = 0, n, i, opcode = cmd[0] | (cmd[1] << 8);
	int32 err;
	int tries = 0, events = 0;

	if (hci_start_command(h, cmd, len))
		return -1;
	while (events < 8) {
		const uint8_t *data;
		uint32_t got;

		err = hci_read_event_chunk(h, &data, &got);
		if (err == BT_HCI_TRANSPORT_TIMEOUT && !h->gone && ++tries < 3)
			continue;
		if (err) {
			LOG("command %04lx: no answer (%ld)\n", opcode, err);
			return -1;
		}
		for (i = 0; i < got && have < sizeof(ev); i++)
			ev[have++] = data[i];
		if (have < 2 || have < 2 + (uint32)ev[1])
			continue;
		n = 2 + ev[1];
		have = 0;	/* an event starts with a new packet */
		events++;
		if (ev[0] == 0x0F && n >= 6 && (uint32)(ev[4] | (ev[5] << 8)) == opcode) {
			LOG("command %04lx refused, status %02lx\n", opcode, (uint32)ev[2]);
			return -1;
		}
		if (ev[0] != 0x0E || n < 5 || (uint32)(ev[3] | (ev[4] << 8)) != opcode)
			continue;	/* something else's */
		if (n < 5 + want) {
			LOG("command %04lx: answer too short (%ld), status %02lx\n", opcode, n, n > 5 ? (uint32)ev[5] : 0);
			return -1;
		}
		for (i = 0; i < want; i++)
			reply[i] = ev[5 + i];
		return 0;
	}
	return -1;
}

/* Load RTL_FIRMWARE into an RTL8761B that runs from its ROM. Returns 1 if
   it was loaded (the controller needs a reset then), 0 if nothing was sent,
   -1 if the controller is left with part of it. */
static int rtl_load(struct hci *h)
{
	struct rtl_patch patch;
	enum rtl_result r;
	uint8 *file = NULL;
	uint32 rom = 0;
	uint32_t sent = 0, version = 0;
	int32 size = 0;
	int result = 0;
	BPTR fh;

	fh = IDOS ? IDOS->Open(RTL_FIRMWARE, MODE_OLDFILE) : 0;
	if (!fh) {
		LOG("Realtek RTL8761B without firmware, it will find no devices: %s is missing\n", RTL_FIRMWARE);
		return 0;
	}
	/* read up to one byte more than allowed, to notice a longer file */
	file = IExec->AllocVecTags(RTL_FILE_MAX + 1, AVT_Type, MEMF_PRIVATE, TAG_DONE);
	if (file)
		size = IDOS->Read(fh, file, RTL_FILE_MAX + 1);
	IDOS->Close(fh);
	if (!file || size <= 0 || size > RTL_FILE_MAX) {
		LOG("%s: can't read it (%ld)\n", RTL_FIRMWARE, size);
		goto done;
	}
	if (rtl_rom_version(rtl_run_command, h, &version) != RTL_OK) {
		LOG("Realtek: can't read the ROM version\n");
		goto done;
	}
	rom = version;
	r = rtl_find_patch(file, size, rom, &patch);
	if (r != RTL_OK) {
		LOG("%s: %s (ROM version %ld)\n", RTL_FIRMWARE,
		    r == RTL_NEW_FORMAT ? "RTBTCore format is not supported" :
		    r == RTL_OTHER_CHIP ? "not for the RTL8761B" :
		    r == RTL_NO_PATCH ? "nothing in it for this chip" : "damaged or not Realtek firmware", rom);
		goto done;
	}
	LOG("Realtek ROM version %ld: loading %ld bytes of firmware, version %02lx%02lx%02lx%02lx\n",
	    rom, (uint32)patch.length, (uint32)patch.version[3], (uint32)patch.version[2],
	    (uint32)patch.version[1], (uint32)patch.version[0]);
	r = rtl_download(rtl_run_command, h, &patch, &sent);
	if (r == RTL_OK) {
		LOG("firmware loaded\n");
		result = 1;
	} else {
		LOG("firmware refused after %ld bytes: unplug the dongle and plug it in again\n", (uint32)sent);
		result = -1;
	}
done:
	IExec->FreeVec(file);
	return result;
}

static enum BTHCIResult serve(struct Bluetooth2IFace *bt2, struct Bluetooth2AudioIFace *audio,
    const struct BTACLTransport *t, struct BTControllerProbe *p)
{
	const struct BTHCITransport *hci = &t->HCI;

	if (PROBE_HAS(p, SCO) && p->SCO)
		return BT_HCI_UNSUPPORTED;	/* not registered for SCO */
	/* only a bt2 with the "lehid" interface sends this (a longer probe) */
	if (PROBE_HAS(p, LEHID) && p->LEHID) {
		struct hci *h = t->HCI.Context;
		enum BTHCIResult result;

		if (!h->lehid)
			return BT_HCI_UNSUPPORTED;
		if (!h->evtq)
			h->evtq = IExec->AllocVecTags(sizeof(*h->evtq), AVT_ClearWithValue, 0, TAG_DONE);
		if (!h->aclq)
			h->aclq = IExec->AllocVecTags(sizeof(*h->aclq), AVT_ClearWithValue, 0, TAG_DONE);
		if (h->aclq)
			h->aclq->used = 0;	/* nothing from an earlier link */
		h->both = h->evtq && h->aclq;
		result = h->lehid->Connect(t, p->LEHID, p->Error);
		h->both = 0;
		return result;
	}
	if (PROBE_HAS(p, Share) && p->Share)
		return bt2->fileshare_Serve(t, p->Share, p->Error);
	if (PROBE_HAS(p, HID) && p->HID) {
		if (p->HID->Seconds)
			return bt2->hid_Monitor(t, p->HID, p->Error);
		return bt2->hidinput_Connect(t, (struct BTHIDInput *)p->HID, p->Error);
	}
	if (PROBE_HAS(p, AudioRoute) && p->AudioRoute) {
		if (!audio)
			return BT_HCI_UNSUPPORTED;
		if (((struct hci *)t->HCI.Context)->audio_polled)
			return audio->PlayPolled(t, hci_poll_acl_chunk, p->AudioRoute, p->Error);
		return audio->Play(t, p->AudioRoute, p->Error);
	}
	if (PROBE_HAS(p, PCM) && p->PCM)
		return bt2->pcm_Play(t, p->PCM, p->Error);
	if (PROBE_HAS(p, Audio) && p->Audio)
		return bt2->a2dp_Play(t, p->Audio, p->Error);
	if (PROBE_HAS(p, LE) && p->LE)
		return bt2->le_Run(hci, p->LE, p->Error);
	if (PROBE_HAS(p, ObjectPush) && p->ObjectPush)
		return bt2->objectpush_Push(t, p->ObjectPush, p->Error);
	if (PROBE_HAS(p, SerialCapture) && p->SerialCapture)
		return bt2->serialcapture_Receive(t, p->SerialCapture, p->Error);
	if (PROBE_HAS(p, SerialFile) && p->SerialFile)
		return bt2->serialfile_Send(t, p->SerialFile, p->Error);
	if (PROBE_HAS(p, Serial) && p->Serial)
		return bt2->serial_Exchange(t, p->Serial, p->Error);
	if (PROBE_HAS(p, RFCOMM) && p->RFCOMM)
		return bt2->rfcomm_Test(t, p->RFCOMM, p->Error);
	if (PROBE_HAS(p, Services) && p->Services)
		return bt2->sdp_Browse(t, p->Services, p->Error);
	if (PROBE_HAS(p, EchoAddress) && p->EchoAddress)
		return bt2->l2cap_Echo(t, p->EchoAddress, p->Error);
	if (PROBE_HAS(p, Visibility) && p->Visibility)
		return bt2->visibility_RunVisible(hci, p->Visibility, p->Error);
	if (PROBE_HAS(p, RemoteName) && p->RemoteName)
		return bt2->names_ReadRemoteName(hci, p->RemoteName, p->Error);
	if (PROBE_HAS(p, Bond) && p->Bond)
		return bt2->bonding_Bond(hci, p->Bond, p->Error);
	if (PROBE_HAS(p, Pair) && p->Pair)
		return bt2->pairing_Pair(hci, p->Pair, p->Error);
	if (PROBE_HAS(p, Inquiry) && p->Inquiry)
		return bt2->Inquiry(hci, p->Inquiry, p->Error);
	if (p->Info)
		return bt2->ReadControllerInfo(hci, p->Info, p->Error);
	return BT_HCI_UNSUPPORTED;
}

static void controller_loop(struct hci *h, struct Bluetooth2IFace *bt2,
    struct Bluetooth2AudioIFace *audio, const struct BTACLTransport *t, struct MsgPort *requests)
{
	uint32 reqsig = 1UL << requests->mp_SigBit;
	struct BTControllerProbe *p;

	while (!h->gone) {
		p = (struct BTControllerProbe *)IExec->GetMsg(requests);
		if (!p) {
			uint32 got = IExec->Wait(reqsig | h->notesig | SIGBREAKF_CTRL_C);

			note_poll(h);
			if (got & SIGBREAKF_CTRL_C)
				break;
			continue;
		}
		if (!PROBE_HAS(p, Result)) {
			IExec->ReplyMsg(&p->Message);
			continue;
		}
		if (!PROBE_HAS(p, Inquiry) || !p->Error) {
			p->Result = BT_HCI_INVALID_ARGUMENT;
			IExec->ReplyMsg(&p->Message);
			continue;
		}
		DBG("request: inquiry %ld pair %ld bond %ld name %ld HID %ld visible %ld info %ld\n",
		    (int32)(PROBE_HAS(p, Inquiry) && p->Inquiry != NULL), (int32)(PROBE_HAS(p, Pair) && p->Pair != NULL),
		    (int32)(PROBE_HAS(p, Bond) && p->Bond != NULL), (int32)(PROBE_HAS(p, RemoteName) && p->RemoteName != NULL),
		    (int32)(PROBE_HAS(p, HID) && p->HID != NULL), (int32)(PROBE_HAS(p, Visibility) && p->Visibility != NULL),
		    (int32)(p->Info != NULL));
		/* every request starts from a freshly reset controller */
		p->Result = bt2->ResetController(&t->HCI, p->Error);
		/* A reset closes every link: ACL data a queued read picked up
		   after the last request belongs to none of the new ones, and
		   a new link can get the same handle. */
		if (h->acl_busy && IExec->CheckIO((struct IORequest *)h->io_acl)) {
			IExec->WaitIO((struct IORequest *)h->io_acl);
			h->acl_busy = 0;
			if (h->io_acl->io_Actual)
				DBG("dropped %ld bytes of old ACL data\n", (int32)h->io_acl->io_Actual);
		}
		h->evt_errs = h->acl_errs = 0;
		if (p->Result == BT_HCI_OK)
			p->Result = serve(bt2, audio, t, p);
		if (p->Result != BT_HCI_OK)
			DBG("request failed: result %ld, HCI %04lx status %02lx, transport %ld\n",
			    (int32)p->Result, (uint32)p->Error->Opcode, (uint32)p->Error->Status,
			    p->Error->TransportError);
		IExec->ReplyMsg(&p->Message);
	}
	/* answer whatever is still queued */
	while ((p = (struct BTControllerProbe *)IExec->GetMsg(requests))) {
		if (PROBE_HAS(p, Result))
			p->Result = BT_HCI_NO_CONTROLLER;
		IExec->ReplyMsg(&p->Message);
	}
}

/* Find the interrupt IN and bulk endpoints of our interface (alternate
   setting 0) in the configuration. */
static BOOL find_endpoints(struct hci *h)
{
	struct USBSysIFace *IUSBSys = h->IUSBSys;
	struct USBBusDscHead *cfg, *d;
	int cur_if = -1, cur_alt = -1;

	cfg = IUSBSys->USBIntGetConfiguration(h->usbreq, h->ifc, TAG_DONE);
	if (!cfg)
		return FALSE;
	for (d = cfg; d; d = IUSBSys->USBNextDescriptor(d)) {
		if (d->dh_Type == USBDESC_INTERFACE) {
			struct USBBusIntDsc *id = (struct USBBusIntDsc *)d;

			cur_if = id->id_InterfaceID;
			cur_alt = id->id_AltSetting;
		} else if (d->dh_Type == USBDESC_ENDPOINT && cur_if == h->ifnum && cur_alt == 0) {
			struct USBBusEPDsc *e = (struct USBBusEPDsc *)d;
			uint8 type = e->ed_Attributes & 3;
			uint16 max = LE_WORD(e->ed_MaxPacketSize) & 0x7ff;

			if (type == USBEPTT_INTERRUPT && (e->ed_Address & USBEPADR_DIR_IN) && !h->evt_addr) {
				h->evt_addr = e->ed_Address;
				h->evt_max = max;
			} else if (type == USBEPTT_BULK && (e->ed_Address & USBEPADR_DIR_IN) && !h->in_addr) {
				h->in_addr = e->ed_Address;
				h->in_max = max;
			} else if (type == USBEPTT_BULK && !(e->ed_Address & USBEPADR_DIR_IN) && !h->out_addr) {
				h->out_addr = e->ed_Address;
			}
		}
	}
	IUSBSys->USBFreeDescriptors(cfg);
	return h->evt_addr != 0;
}

static void run(struct USBFDStartupMsg *msg, struct USBSysIFace *IUSBSys, uint8 ifnum)
{
	struct hci hc, *h = &hc;
	struct MsgPort *usbport = msg->USBReq->io_Message.mn_ReplyPort;
	struct MsgPort *timerport = NULL, *requests = NULL, *btport = NULL;
	struct IORequest *btreq = NULL;
	struct Bluetooth2IFace *bt2 = NULL;
	struct Bluetooth2AudioIFace *audio = NULL;
	struct BTACLTransport t;
	struct BTControllerLocation loc;
	struct BTControllerInfo info;
	struct BTHCIError herr;
	enum BTHCIResult r;
	uint32 vid = 0, pid = 0;
	int32 unit = -1;
	int timer_open = 0, bt_open = 0, i;

	for (i = 0; i < (int)sizeof(hc); i++)
		((uint8 *)h)[i] = 0;
	h->IUSBSys = IUSBSys;
	h->usbreq = msg->USBReq;
	h->ifnum = ifnum;
	h->cmd_rtype = USBSDT_DIR_HOSTTODEV | USBSDT_TYP_CLASS | USBSDT_REC_DEVICE;

	IUSBSys->USBGetRawInterfaceAttrs(msg->Object, USBA_VendorID, &vid, USBA_ProductID, &pid, TAG_DONE);

	h->noteport = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	timerport = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	requests = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	btport = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
	if (!h->noteport || !timerport || !requests || !btport || !usbport)
		goto out;
	h->tr = IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct TimeRequest),
	    ASOIOR_ReplyPort, timerport, TAG_DONE);
	btreq = IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct IORequest),
	    ASOIOR_ReplyPort, btport, TAG_DONE);
	h->evt_buf = IExec->AllocVecTags(64, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE);
	h->acl_buf = IExec->AllocVecTags(1024, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE);
	h->cmd_buf = IExec->AllocVecTags(HCI_CMD_MAX, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE);
	h->out_buf = IExec->AllocVecTags(ACL_OUT_MAX, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE);
	if (!h->tr || !btreq || !h->evt_buf || !h->acl_buf || !h->cmd_buf || !h->out_buf)
		goto out;
	if (IExec->OpenDevice("timer.device", UNIT_MICROHZ, (struct IORequest *)h->tr, 0))
		goto out;
	timer_open = 1;

	h->ifc = IUSBSys->USBClaimInterface(msg->Object, (APTR)1, h->noteport);
	if (!h->ifc) {
		LOG("%04lx:%04lx: can't claim interface %ld\n", vid, pid, (int32)ifnum);
		goto out;
	}
	h->ep0 = IUSBSys->USBGetEndPoint(NULL, h->ifc, 0);
	/* usbsys gives no IDs for an interface: ask the device */
	if (h->ep0 && !IUSBSys->USBEPControlXfer(h->usbreq, h->ep0, USBREQC_GET_DESCRIPTOR, USBSDT_DIR_DEVTOHOST,
	    0x0100, 0, h->evt_buf, 18, TAG_DONE)) {
		vid = h->evt_buf[8] | (h->evt_buf[9] << 8);
		pid = h->evt_buf[10] | (h->evt_buf[11] << 8);
	}
	if (!find_endpoints(h)) {
		DBG("%04lx:%04lx interface %ld: no event endpoint\n", vid, pid, (int32)ifnum);
		goto out;
	}
	if (h->evt_max == 0 || h->evt_max > 64)
		h->evt_max = 64;
	if (h->in_max == 0 || h->in_max > 1024)
		h->in_max = 64;
	h->ep_evt = IUSBSys->USBGetEndPoint(NULL, h->ifc, h->evt_addr);
	if (h->in_addr && h->out_addr) {
		h->ep_in = IUSBSys->USBGetEndPoint(NULL, h->ifc, h->in_addr);
		h->ep_out = IUSBSys->USBGetEndPoint(NULL, h->ifc, h->out_addr);
	}
	h->io = IUSBSys->USBAllocRequest(msg->USBReq, TAG_DONE);
	h->io_evt = IUSBSys->USBAllocRequest(msg->USBReq, TAG_DONE);
	h->io_acl = IUSBSys->USBAllocRequest(msg->USBReq, TAG_DONE);
	if (!h->ep0 || !h->ep_evt || !h->io || !h->io_evt || !h->io_acl) {
		LOG("%04lx:%04lx: no endpoint or request\n", vid, pid);
		goto out;
	}
	h->usbsig = 1UL << usbport->mp_SigBit;
	h->timersig = 1UL << timerport->mp_SigBit;
	h->notesig = 1UL << h->noteport->mp_SigBit;
	LOG("%04lx:%04lx interface %ld: events %02lx (%ld), ACL in %02lx (%ld) out %02lx\n",
	    vid, pid, (int32)ifnum, (uint32)h->evt_addr, (int32)h->evt_max,
	    (uint32)h->in_addr, (int32)h->in_max, (uint32)h->out_addr);

	/* The USB stack starts drivers early in the boot, before
	   S:User-Startup loads bt2: wait for it. */
	for (i = 0; !h->gone; i += BT2_RETRY_S) {
		if (!IExec->OpenDevice(BLUETOOTH2_NAME, 0, btreq, 0)) {
			bt_open = 1;
			break;
		}
		if (i >= BT2_WAIT_S) {
			LOG("bluetooth2.device did not appear in %ld s, giving up\n", (int32)BT2_WAIT_S);
			goto out;
		}
		if (i == 0)
			LOG("waiting for bluetooth2.device\n");
		delay(h, BT2_RETRY_S);
	}
	if (!bt_open)
		goto out;	/* unplugged while waiting */
	if (i)
		LOG("bluetooth2.device is there after %ld s\n", (int32)i);
	bt2 = (struct Bluetooth2IFace *)IExec->GetInterface((struct Library *)btreq->io_Device,
	    BLUETOOTH2_INTERFACE, BLUETOOTH2_INTERFACE_VERSION, NULL);
	if (!bt2) {
		LOG("bluetooth2.device has no \"%s\" interface version %ld\n",
		    BLUETOOTH2_INTERFACE, (int32)BLUETOOTH2_INTERFACE_VERSION);
		goto out;
	}
	/* version 2 adds PlayPolled, for the headphones' buttons; an older bt2 has 1 */
	audio = (struct Bluetooth2AudioIFace *)IExec->GetInterface((struct Library *)btreq->io_Device,
	    BLUETOOTH2_AUDIO_INTERFACE, BLUETOOTH2_AUDIO_POLLED_VERSION, NULL);
	if (audio)
		h->audio_polled = 1;
	else
		audio = (struct Bluetooth2AudioIFace *)IExec->GetInterface((struct Library *)btreq->io_Device,
		    BLUETOOTH2_AUDIO_INTERFACE, 1, NULL);
	LOG("audio-route interface: %s\n", h->audio_polled ? "version 2 (AVRCP buttons)" : audio ? "version 1" : "none");
	h->lehid = (struct Bluetooth2LEHIDIFace *)IExec->GetInterface((struct Library *)btreq->io_Device,
	    BLUETOOTH2_LEHID_INTERFACE, BLUETOOTH2_LEHID_VERSION, NULL);
	LOG("Low Energy HID interface: %s\n", h->lehid ? "yes" : "none");

	t.HCI.Context = h;
	t.HCI.StartCommand = hci_start_command;
	t.HCI.ReadEventChunk = hci_read_event_chunk;
	t.WriteACL = hci_write_acl;
	t.ReadACLChunk = hci_read_acl_chunk;

	/* the controller must answer before it is offered to the stack */
	herr.Opcode = 0;
	herr.Status = 0;
	herr.TransportError = 0;
	r = bt2->ResetController(&t.HCI, &herr);
	if (r == BT_HCI_OK)
		r = bt2->ReadControllerInfo(&t.HCI, &info, &herr);
	if (r != BT_HCI_OK) {
		LOG("%04lx:%04lx: no HCI answer (result %ld, opcode %04lx, status %02lx, transport %ld)\n",
		    vid, pid, (int32)r, (uint32)herr.Opcode, (uint32)herr.Status, herr.TransportError);
		goto out;
	}
	if (info.Manufacturer == RTL_MANUFACTURER && info.LMPSubversion == RTL_ROM_8761B) {
		int loaded = rtl_load(h);

		if (loaded < 0)
			goto out;
		if (loaded) {
			/* the firmware starts now: give it a second chance to answer */
			r = bt2->ResetController(&t.HCI, &herr);
			if (r != BT_HCI_OK) {
				delay(h, 1);
				r = bt2->ResetController(&t.HCI, &herr);
			}
			if (r == BT_HCI_OK)
				r = bt2->ReadControllerInfo(&t.HCI, &info, &herr);
			if (r != BT_HCI_OK) {
				LOG("no HCI answer with the firmware (result %ld, opcode %04lx, status %02lx, transport %ld)\n",
				    (int32)r, (uint32)herr.Opcode, (uint32)herr.Status, herr.TransportError);
				goto out;
			}
			LOG("firmware %s: version %04lx%04lx\n",
			    info.LMPSubversion == RTL_ROM_8761B ? "NOT running" : "running",
			    (uint32)info.HCIRevision, (uint32)info.LMPSubversion);
		}
	}
	h->hci_ver = info.HCIVersion;
	LOG("HCI %ld.%ld, LMP %ld, manufacturer %ld, address %02lx:%02lx:%02lx:%02lx:%02lx:%02lx\n",
	    (int32)info.HCIVersion, (int32)info.HCIRevision, (int32)info.LMPVersion,
	    (int32)info.Manufacturer,
	    (uint32)info.Address[0], (uint32)info.Address[1], (uint32)info.Address[2],
	    (uint32)info.Address[3], (uint32)info.Address[4], (uint32)info.Address[5]);

	if (switched_off(vid, pid)) {
		LOG("%04lx:%04lx: switched off by ENV:Bluetooth2/btusbhci-off (reset, radio idle)\n", vid, pid);
		goto out;
	}

	loc.VendorID = vid;
	loc.ProductID = pid;
	loc.EventEndpoint = h->evt_addr;
	if (!h->ep_in)
		unit = bt2->le_AddController(requests, &loc, FALSE);
	else if (audio)
		unit = audio->AddController(requests, &loc);
	else
		unit = bt2->fileshare_AddController(requests, &loc);
	if (unit < 0) {
		LOG("bluetooth2.device refused the controller (%ld)\n", unit);
		goto out;
	}
	LOG("unit %ld attached%s\n", unit, h->ep_in ? "" : " (no ACL endpoints)");

	controller_loop(h, bt2, audio, &t, requests);

	bt2->RemoveController(unit, requests);
	LOG("unit %ld detached: %lu commands, %lu event chunks, ACL %lu out %lu in, "
	    "%lu timeouts, %lu errors\n", unit, h->n_cmd, h->n_evt, h->n_aclout, h->n_aclin,
	    h->n_timeout, h->n_err);
out:
	if (h->lehid)
		IExec->DropInterface((struct Interface *)h->lehid);
	h->lehid = NULL;
	if (audio)
		IExec->DropInterface((struct Interface *)audio);
	if (bt2)
		IExec->DropInterface((struct Interface *)bt2);
	if (bt_open)
		IExec->CloseDevice(btreq);
	if (h->evt_busy) {
		IExec->AbortIO((struct IORequest *)h->io_evt);
		IExec->WaitIO((struct IORequest *)h->io_evt);
	}
	if (h->acl_busy) {
		IExec->AbortIO((struct IORequest *)h->io_acl);
		IExec->WaitIO((struct IORequest *)h->io_acl);
	}
	if (h->io_evt)
		IUSBSys->USBFreeRequest(h->io_evt);
	if (h->io_acl)
		IUSBSys->USBFreeRequest(h->io_acl);
	if (h->io)
		IUSBSys->USBFreeRequest(h->io);
	if (h->ifc)
		IUSBSys->USBDeclaimInterface(h->ifc);
	if (timer_open)
		IExec->CloseDevice((struct IORequest *)h->tr);
	if (h->tr)
		IExec->FreeSysObject(ASOT_IOREQUEST, h->tr);
	if (btreq)
		IExec->FreeSysObject(ASOT_IOREQUEST, btreq);
	IExec->FreeVec(h->evt_buf);
	IExec->FreeVec(h->acl_buf);
	IExec->FreeVec(h->cmd_buf);
	IExec->FreeVec(h->out_buf);
	IExec->FreeVec(h->evtq);
	IExec->FreeVec(h->aclq);
	if (h->noteport) {
		struct Message *m;

		while ((m = IExec->GetMsg(h->noteport)))
			IExec->ReplyMsg(m);
		IExec->FreeSysObject(ASOT_PORT, h->noteport);
	}
	if (timerport)
		IExec->FreeSysObject(ASOT_PORT, timerport);
	if (requests)
		IExec->FreeSysObject(ASOT_PORT, requests);
	if (btport)
		IExec->FreeSysObject(ASOT_PORT, btport);
}

/* ---- the function driver interface ---- */

struct USBFDIFace;

static uint32 fd_obtain(struct Interface *Self) { return ++Self->Data.RefCount; }
static uint32 fd_release(struct Interface *Self) { return --Self->Data.RefCount; }

static void fd_getattrsa(struct USBFDIFace *Self, struct TagItem *tags)
{
}

static void fd_getattrs(struct USBFDIFace *Self, ...)
{
}

static int32 fd_runfunction(struct USBFDIFace *Self, struct USBFDStartupMsg *msg)
{
	return USBERR_UNSUPPORTED;
}

/*
 * Apple's Bluetooth module (05AC:1000) starts in HID proxy mode: a boot
 * keyboard and a boot mouse, no HCI interface. Its mouse interface (1)
 * carries a one-byte vendor feature report (usage page FF00, usage 1);
 * writing 0x00 to it makes the module leave the bus and come back as an
 * HCI controller (05AC:8205, class E0), which run() then serves.
 * btswitch.fdclass offers us interface 0 of 05AC:1000 for this.
 */
static int32 switch_to_hci(struct USBFDStartupMsg *msg, struct USBSysIFace *IUSBSys)
{
	struct UsbInterface *ifc;
	struct UsbEndPoint *ep0;
	uint8 *buf;
	uint32 vid = 0, pid = 0;
	int32 err = -1, r = USBERR_UNSUPPORTED;

	if (!(buf = IExec->AllocVecTags(32, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE)))
		return USBERR_UNSUPPORTED;
	if (!(ifc = IUSBSys->USBClaimInterface(msg->Object, (APTR)1, NULL))) {
		IExec->FreeVec(buf);
		return USBERR_UNSUPPORTED;
	}
	if ((ep0 = IUSBSys->USBGetEndPoint(NULL, ifc, 0)) &&
	    !IUSBSys->USBEPControlXfer(msg->USBReq, ep0, USBREQC_GET_DESCRIPTOR, USBSDT_DIR_DEVTOHOST,
	    0x0100, 0, buf, 18, TAG_DONE)) {
		vid = buf[8] | (buf[9] << 8);
		pid = buf[10] | (buf[11] << 8);
	}
	if (ep0 && vid == 0x05AC && pid == 0x1000) {
		buf[0] = 0x00;
		err = IUSBSys->USBEPControlXfer(msg->USBReq, ep0, 0x09 /* SET_REPORT */,
		    USBSDT_DIR_HOSTTODEV | USBSDT_TYP_CLASS | USBSDT_REC_INTERFACE,
		    0x0300 /* feature report, ID 0 */, 1 /* interface */, buf, 1, TAG_DONE);
		/* the module drops off the bus at once: a timeout (or the
		   device going away) means it switched; a refusal means it
		   did not, and the HID driver may have the interface */
		if (err == USBERR_NOERROR || err == USBERR_TIMEOUT || err == USBERR_DETACHED) {
			LOG("%04lx:%04lx: switched to HCI mode (%ld)\n", vid, pid, err);
			r = USBERR_NOERROR;
		} else
			LOG("%04lx:%04lx: switch to HCI mode refused (%ld)\n", vid, pid, err);
	}
	IUSBSys->USBDeclaimInterface(ifc);
	IExec->FreeVec(buf);
	return r;
}

static int32 fd_runinterface(struct USBFDIFace *Self, struct USBFDStartupMsg *msg)
{
	struct USBBusIntDsc *id;
	struct USBSysIFace *IUSBSys;

	if (!msg || !msg->Object || !msg->Descriptor || !msg->USBReq)
		return USBERR_UNSUPPORTED;
	id = (struct USBBusIntDsc *)msg->Descriptor;
	if (id->id_Class == 0x03) {
		/* only through btswitch.fdclass: Apple's module in HID proxy mode */
		int32 r = USBERR_UNSUPPORTED;
		if (id->id_InterfaceID != 0)
			return USBERR_UNSUPPORTED;
		IUSBSys = (struct USBSysIFace *)IExec->GetInterface((struct Library *)msg->USBReq->io_Device,
		    "main", 1, NULL);
		if (IUSBSys) {
			r = switch_to_hci(msg, IUSBSys);
			IExec->DropInterface((struct Interface *)IUSBSys);
		}
		return r;
	}
	/* the HCI interface; the SCO interface (also E0/01/01) has no
	   interrupt endpoint and is turned down in run() */
	if (id->id_Class != 0xE0 || id->id_Subclass != 0x01 || id->id_Protocol != 0x01)
		return USBERR_UNSUPPORTED;
	if (id->id_NumEndPoints < 1)
		return USBERR_UNSUPPORTED;

	IUSBSys = (struct USBSysIFace *)IExec->GetInterface((struct Library *)msg->USBReq->io_Device,
	    "main", 1, NULL);
	if (!IUSBSys)
		return USBERR_UNSUPPORTED;
	run(msg, IUSBSys, id->id_InterfaceID);
	IExec->DropInterface((struct Interface *)IUSBSys);
	return USBERR_NOERROR;
}

/* ---- the library ---- */

static struct Interface *open_lib(const char *name)
{
	struct Library *base = IExec->OpenLibrary(name, 50);
	struct Interface *ifc;

	if (!base)
		return NULL;
	ifc = IExec->GetInterface(base, "main", 1, NULL);
	if (!ifc)
		IExec->CloseLibrary(base);
	return ifc;
}

static void close_lib(struct Interface *ifc)
{
	struct Library *base;

	if (!ifc)
		return;
	base = ifc->Data.LibBase;
	IExec->DropInterface(ifc);
	IExec->CloseLibrary(base);
}

static void close_libs(void)
{
	close_lib((struct Interface *)IUtility);
	IUtility = NULL;
	close_lib((struct Interface *)IDOS);
	IDOS = NULL;
	if (logsem) {
		IExec->FreeSysObject(ASOT_SEMAPHORE, logsem);
		logsem = NULL;
	}
}

static struct Library *lib_open(struct LibraryManagerInterface *Self, uint32 version)
{
	struct Library *lib = Self->Data.LibBase;

	lib->lib_OpenCnt++;
	lib->lib_Flags &= ~LIBF_DELEXP;
	return lib;
}

static BPTR lib_expunge(struct LibraryManagerInterface *Self)
{
	struct BtBase *bb = (struct BtBase *)Self->Data.LibBase;
	BPTR seg;

	if (bb->lib.lib_OpenCnt) {
		bb->lib.lib_Flags |= LIBF_DELEXP;
		return 0;
	}
	seg = bb->seglist;
	close_libs();
	IExec->Remove(&bb->lib.lib_Node);
	IExec->DeleteLibrary(&bb->lib);
	return seg;
}

static BPTR lib_close(struct LibraryManagerInterface *Self)
{
	struct Library *lib = Self->Data.LibBase;

	if (lib->lib_OpenCnt)
		lib->lib_OpenCnt--;
	if (!lib->lib_OpenCnt && (lib->lib_Flags & LIBF_DELEXP))
		return lib_expunge(Self);
	return 0;
}

static uint32 mgr_obtain(struct LibraryManagerInterface *Self) { return ++Self->Data.RefCount; }
static uint32 mgr_release(struct LibraryManagerInterface *Self) { return --Self->Data.RefCount; }

static struct Library *lib_init(struct Library *libbase, BPTR seglist, struct ExecIFace *ie)
{
	struct BtBase *bb = (struct BtBase *)libbase;

	IExec = ie;
	bb->seglist = seglist;
	IDOS = (struct DOSIFace *)open_lib("dos.library");
	IUtility = (struct UtilityIFace *)open_lib("utility.library");
	logsem = IExec->AllocSysObjectTags(ASOT_SEMAPHORE, TAG_DONE);
	bb->lib.lib_Node.ln_Type = NT_LIBRARY;
	bb->lib.lib_Node.ln_Pri = 0;
	bb->lib.lib_Node.ln_Name = (STRPTR)LIBNAME;
	bb->lib.lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
	bb->lib.lib_Version = VERSION;
	bb->lib.lib_Revision = REVISION;
	bb->lib.lib_IdString = (STRPTR)VSTRING;
	return libbase;
}

static const APTR mgr_vectors[] = {
	(APTR)mgr_obtain,
	(APTR)mgr_release,
	NULL,
	NULL,
	(APTR)lib_open,
	(APTR)lib_close,
	(APTR)lib_expunge,
	NULL,
	(APTR)-1
};

static const struct TagItem mgr_tags[] = {
	{ MIT_Name,        (Tag)"__library" },
	{ MIT_VectorTable, (Tag)mgr_vectors },
	{ MIT_Version,     1 },
	{ TAG_DONE,        0 }
};

static const APTR main_vectors[] = {
	(APTR)fd_obtain,
	(APTR)fd_release,
	NULL,
	NULL,
	(APTR)fd_getattrsa,
	(APTR)fd_getattrs,
	(APTR)fd_runfunction,
	(APTR)fd_runinterface,
	(APTR)-1
};

static const struct TagItem main_tags[] = {
	{ MIT_Name,        (Tag)"main" },
	{ MIT_VectorTable, (Tag)main_vectors },
	{ MIT_Version,     1 },
	{ TAG_DONE,        0 }
};

static const CONST_APTR lib_interfaces[] = { mgr_tags, main_tags, NULL };

static const struct TagItem lib_create_tags[] = {
	{ CLT_DataSize,   sizeof(struct BtBase) },
	{ CLT_InitFunc,   (Tag)lib_init },
	{ CLT_Interfaces, (Tag)lib_interfaces },
	{ TAG_DONE,       0 }
};

static const struct Resident rom_tag __attribute__((used)) = {
	RTC_MATCHWORD,
	(struct Resident *)&rom_tag,
	(APTR)(&rom_tag + 1),
	RTF_NATIVE | RTF_AUTOINIT,
	VERSION,
	NT_LIBRARY,
	0,
	(STRPTR)LIBNAME,
	(STRPTR)VSTRING,
	(APTR)lib_create_tags
};
