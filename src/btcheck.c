/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * btcheck - is rolsen74's Bluetooth2 stack running? Looks for its master
 * process and opens bluetooth2.device to get the "main" interface.
 */
#include <exec/exec.h>
#include <dos/dos.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <interfaces/bluetooth2.h>

static const char vers[] __attribute__((used)) = "$VER: btcheck 0.1 (17.12.2026)";

struct ExecIFace *IExec;
struct DOSIFace *IDOS;

int32 _start(STRPTR args, int32 len, struct ExecBase *sysbase)
{
    struct Library *dosbase;
    struct MsgPort *port;
    struct IORequest *io;
    struct Task *master;
    (void)args; (void)len;

    IExec = (struct ExecIFace *)sysbase->MainInterface;
    if (!(dosbase = IExec->OpenLibrary("dos.library", 50))) return RETURN_FAIL;
    if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(dosbase, "main", 1, NULL))) { IExec->CloseLibrary(dosbase); return RETURN_FAIL; }

    IExec->Forbid();
    master = IExec->FindTask("Bluetooth");
    IExec->Permit();
    IDOS->Printf("master process \"Bluetooth\": %s\n", master ? "running" : "not found");

    port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    io = port ? IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct IOStdReq), ASOIOR_ReplyPort, port, TAG_DONE) : NULL;
    if (io && !IExec->OpenDevice(BLUETOOTH2_NAME, 0, io, 0))
    {
        struct Library *dev = (struct Library *)io->io_Device;
        struct Interface *bt = IExec->GetInterface(dev, BLUETOOTH2_INTERFACE, BLUETOOTH2_INTERFACE_VERSION, NULL);
        IDOS->Printf("%s %ld.%ld opened, \"%s\" interface v%ld: %s\n", BLUETOOTH2_NAME, (int32)dev->lib_Version, (int32)dev->lib_Revision,
                     BLUETOOTH2_INTERFACE, (int32)BLUETOOTH2_INTERFACE_VERSION, bt ? "yes" : "no");
        if (bt) IExec->DropInterface(bt);
        IExec->CloseDevice(io);
    }
    else IDOS->Printf("cannot open %s unit 0\n", BLUETOOTH2_NAME);
    if (io) IExec->FreeSysObject(ASOT_IOREQUEST, io);
    if (port) IExec->FreeSysObject(ASOT_PORT, port);
    IExec->DropInterface((struct Interface *)IDOS);
    IExec->CloseLibrary(dosbase);
    return master ? RETURN_OK : RETURN_WARN;
}
