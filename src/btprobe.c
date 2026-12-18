/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * btprobe.usbfd - read-only probe of the Apple Bluetooth module (05AC:1000)
 * while it is in HID proxy mode. A function driver for the module's first
 * HID interface (it outranks the system HID drivers by priority, like
 * pbkbd), it reads through endpoint 0 the device and configuration
 * descriptors, the string descriptors and the HID report descriptor of
 * each interface, writes them as hex to LOGFILE, and lets the interface go.
 * It also tries to read the vendor feature report of interface 1 (usage
 * page FF00). If SYS:btprobe.value exists, it deletes it and sends its
 * one hex byte to that feature report once (SET_REPORT), then watches for
 * 10 s whether the module leaves the bus. Nothing else is written.
 * The second interface is left to the system's HID driver.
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
#include <usb/usb.h>
#include <usb/system.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/utility.h>
#include <proto/usbsys.h>

#define LIBNAME  "btprobe.usbfd"
#define VERSION  0
#define REVISION 3
#define VSTRING  "btprobe.usbfd 0.3 (17.12.2026)\r\n"

static const char __attribute__((used)) vtag[] = "$VER: btprobe.usbfd 0.3 (17.12.2026)";

#define LOGFILE "RAM:btprobe.log"
#define SAVEFILE "SYS:btprobe.log"
#define VALUEFILE "SYS:btprobe.value"

/* Entry point if someone runs the file: do nothing. */
int32 _start(void)
{
	return RETURN_FAIL;
}

struct ExecIFace *IExec;
static struct DOSIFace *IDOS;
static struct UtilityIFace *IUtility;

/* the dump is put together in memory and written once RAM: is there */
static char *out;
static uint32 outlen, outmax;

static void VARARGS68K logf(const char *fmt, ...)
{
	char line[256];
	va_list ap;
	uint32 i;

	if (!IUtility || !out)
		return;
	va_startlinear(ap, fmt);
	IUtility->VSNPrintf(line, sizeof(line), fmt, va_getlinearva(ap, APTR));
	va_end(ap);
	for (i = 0; line[i] && outlen < outmax; i++)
		out[outlen++] = line[i];
}
#define LOG(...) logf(__VA_ARGS__)

struct BtBase {
	struct Library lib;
	BPTR seglist;
};

static void hexdump(const char *what, const uint8 *p, uint32 n)
{
	uint32 i;
	char l[64];

	LOG("%s (%ld bytes):\n", what, n);
	for (i = 0; i < n; i += 16) {
		uint32 k, m = 0;
		for (k = i; k < n && k < i + 16; k++) {
			static const char hx[] = "0123456789abcdef";
			l[m++] = hx[p[k] >> 4]; l[m++] = hx[p[k] & 15]; l[m++] = ' ';
		}
		l[m] = 0;
		LOG("  %s\n", l);
	}
}

static LONG get_desc(struct USBSysIFace *IUSBSys, struct IORequest *req, struct UsbEndPoint *ep0,
    uint8 rtype, uint16 val, uint16 idx, uint8 *buf, uint32 len)
{
	uint32 i;
	for (i = 0; i < len; i++)
		buf[i] = 0;
	return IUSBSys->USBEPControlXfer(req, ep0, USBREQC_GET_DESCRIPTOR, rtype, val, idx, buf, len, TAG_DONE);
}

static struct Interface *open_lib(const char *name);
static struct Interface *open_lib_dos(void) { return open_lib("dos.library"); }

/* at boot the USB stack comes up before DOS does: wait for a volume */
static BOOL wait_volume(const char *vol)
{
	uint32 i;
	for (i = 0; i < 180; i++) {
		BPTR l;
		if (!IDOS)
			IDOS = (struct DOSIFace *)open_lib_dos();
		if (IDOS && (l = IDOS->Lock(vol, SHARED_LOCK))) {
			IDOS->UnLock(l);
			return TRUE;
		}
		if (IDOS)
			IDOS->Delay(50);
		else {
			volatile uint32 spin;
			for (spin = 0; spin < 20000000; spin++)
				;
		}
	}
	return FALSE;
}

static int hexval(const char *t)
{
	int v = -1, n = 0;
	for (; *t && n < 2; t++) {
		int d;
		if (*t >= '0' && *t <= '9') d = *t - '0';
		else if (*t >= 'a' && *t <= 'f') d = *t - 'a' + 10;
		else if (*t >= 'A' && *t <= 'F') d = *t - 'A' + 10;
		else if (n) break;
		else continue;
		v = (v < 0 ? 0 : v) * 16 + d;
		n++;
	}
	return v;
}

static void probe(struct USBFDStartupMsg *msg, struct USBSysIFace *IUSBSys, uint32 vid, uint32 pid)
{
	struct UsbInterface *ifc;
	struct UsbEndPoint *ep0;
	struct IORequest *req = msg->USBReq;
	uint8 *buf;
	uint16 rlen[8], tl;
	uint8 ifs[8], nifs = 0;
	uint32 i, k;
	LONG err;
	BPTR fh;

	buf = IExec->AllocVecTags(4096, AVT_Type, MEMF_SHARED, AVT_Alignment, 32, TAG_DONE);
	outmax = 32768;
	out = IExec->AllocVecTags(outmax, AVT_Type, MEMF_SHARED, TAG_DONE);
	if (!buf || !out)
		goto done;
	LOG("%s", VSTRING);
	LOG("offered interface 0 of %04lx:%04lx\n", vid, pid);
	if (!(ifc = IUSBSys->USBClaimInterface(msg->Object, (APTR)1, NULL))) {
		LOG("cannot claim the interface\n");
		goto write;
	}
	if (!(ep0 = IUSBSys->USBGetEndPoint(NULL, ifc, 0))) {
		LOG("no endpoint 0\n");
		goto declaim;
	}
	err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST, 0x0100, 0, buf, 18);
	LOG("device descriptor: err %ld\n", err);
	if (!err)
		hexdump("device descriptor", buf, 18);

	err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST, 0x0200, 0, buf, 9);
	tl = buf[2] | (buf[3] << 8);
	if (tl > 4096 || tl < 9)
		tl = 9;
	err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST, 0x0200, 0, buf, tl);
	LOG("configuration descriptor: err %ld\n", err);
	if (!err) {
		hexdump("configuration", buf, tl);
		for (i = 0; i + 1 < tl && buf[i] >= 2; i += buf[i]) {
			if (buf[i + 1] == USBDESC_INTERFACE && nifs < 8) {
				ifs[nifs] = buf[i + 2];
				rlen[nifs] = 0;
				nifs++;
			}
			if (buf[i + 1] == 0x21 && nifs && buf[i] >= 9 && buf[i + 6] == 0x22)
				rlen[nifs - 1] = buf[i + 7] | (buf[i + 8] << 8);
		}
	}
	for (i = 0; i < nifs; i++) {
		uint32 len = rlen[i] ? rlen[i] : 256;
		err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST | USBSDT_REC_INTERFACE, 0x2200, ifs[i], buf, len);
		LOG("interface %ld report descriptor (HID length %ld): err %ld\n", (int32)ifs[i], (int32)rlen[i], err);
		if (!err)
			hexdump("report descriptor", buf, len);
	}
	for (i = 1; i <= 3; i++) {
		err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST, 0x0300 | i, 0x0409, buf, 64);
		if (!err && buf[0] >= 2 && buf[0] <= 64) {
			char s[33];
			uint32 n = 0;
			for (k = 2; k + 1 < buf[0] && n < 32; k += 2)
				s[n++] = (buf[k] >= 32 && buf[k] < 127) ? buf[k] : '?';
			s[n] = 0;
			LOG("string %ld: \"%s\"\n", i, s);
		} else
			LOG("string %ld: err %ld\n", i, err);
	}
	/* the vendor feature report of interface 1 (usage page FF00, usage 1,
	   one byte, no report ID): read it, twice, to see if it is stable */
	for (k = 0; k < 2; k++) {
		for (i = 0; i < 8; i++)
			buf[i] = 0xEE;
		err = IUSBSys->USBEPControlXfer(req, ep0, 0x01 /* GET_REPORT */,
		    USBSDT_DIR_DEVTOHOST | USBSDT_TYP_CLASS | USBSDT_REC_INTERFACE,
		    0x0300 /* feature, ID 0 */, 1, buf, 1, TAG_DONE);
		LOG("GET_REPORT feature, interface 1: err %ld, value %02lx (buffer %02lx %02lx)\n",
		    err, (uint32)buf[0], (uint32)buf[1], (uint32)buf[2]);
	}
	/* SET_REPORT with the value in VALUEFILE (one hex byte), once: the
	   file is deleted before the write */
	if (wait_volume("SYS:")) {
		char t[16];
		int v = -1;
		LONG n;
		if ((fh = IDOS->Open(VALUEFILE, MODE_OLDFILE))) {
			n = IDOS->Read(fh, t, sizeof(t) - 1);
			IDOS->Close(fh);
			t[n > 0 ? n : 0] = 0;
			v = hexval(t);
			IDOS->Delete(VALUEFILE);
		}
		if (v < 0)
			LOG("no %s: nothing written\n", VALUEFILE);
		else {
			uint32 gone_at = 0;
			buf[0] = (uint8)v;
			err = IUSBSys->USBEPControlXfer(req, ep0, 0x09 /* SET_REPORT */,
			    USBSDT_DIR_HOSTTODEV | USBSDT_TYP_CLASS | USBSDT_REC_INTERFACE,
			    0x0300 /* feature, ID 0 */, 1, buf, 1, TAG_DONE);
			LOG("SET_REPORT feature, interface 1, value %02lx: err %ld\n", (uint32)v, err);
			/* does the module stay? ask for its device descriptor every 250 ms */
			for (i = 1; i <= 40; i++) {
				IDOS->Delay(12);
				err = get_desc(IUSBSys, req, ep0, USBSDT_DIR_DEVTOHOST, 0x0100, 0, buf, 18);
				if (err) {
					gone_at = i;
					LOG("after %ld ms: device descriptor err %ld (gone?)\n", i * 250, err);
					break;
				}
			}
			if (!gone_at)
				LOG("still there after 10 s, descriptor %02lx%02lx:%02lx%02lx\n",
				    (uint32)buf[9], (uint32)buf[8], (uint32)buf[11], (uint32)buf[10]);
		}
	}
declaim:
	IUSBSys->USBDeclaimInterface(ifc);
write:
	if (wait_volume("RAM:") && (fh = IDOS->Open(LOGFILE, MODE_NEWFILE))) {
		IDOS->Write(fh, out, outlen);
		IDOS->Close(fh);
	}
	if (wait_volume("SYS:") && (fh = IDOS->Open(SAVEFILE, MODE_NEWFILE))) {
		IDOS->Write(fh, out, outlen);
		IDOS->Close(fh);
	}
done:
	IExec->FreeVec(buf);
	IExec->FreeVec(out);
	out = NULL;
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

static int32 fd_runinterface(struct USBFDIFace *Self, struct USBFDStartupMsg *msg)
{
	struct USBBusIntDsc *id;
	struct USBSysIFace *IUSBSys;
	uint32 vid = 0, pid = 0;

	if (!msg || !msg->Object || !msg->Descriptor || !msg->USBReq)
		return USBERR_UNSUPPORTED;
	id = (struct USBBusIntDsc *)msg->Descriptor;
	if (id->id_InterfaceID != 0)
		return USBERR_UNSUPPORTED;
	IUSBSys = (struct USBSysIFace *)IExec->GetInterface((struct Library *)msg->USBReq->io_Device,
	    "main", 1, NULL);
	if (!IUSBSys)
		return USBERR_UNSUPPORTED;
	/* btprobe.fdclass offers only 05AC:1000; the IDs are logged, not checked */
	IUSBSys->USBGetRawInterfaceAttrs(msg->Object, USBA_VendorID, &vid, USBA_ProductID, &pid, TAG_DONE);
	probe(msg, IUSBSys, vid, pid);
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
