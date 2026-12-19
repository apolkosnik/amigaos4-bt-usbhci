/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * btaudio.audio - AHI driver (V6, OS4 "main" interface) that plays to the
 * Bluetooth headphones or speaker chosen with "Use for system audio" in
 * Bluetooth2 Prefs, through bluetooth2.device (bt2) and its audio-route
 * interface. Playback only.
 *
 * One stream to the peer serves every program that plays through the
 * driver. A worker process reads the saved route (local adapter and peer)
 * and asks bt2 to stream to it. bt2 sets up A2DP and then pulls PCM from
 * read_pcm() on the controller's task, at the rate it sends the SBC
 * stream; read_pcm() runs each playing program's AHI player and mixer
 * hooks for that much audio and adds the results, so bt2's pacing is
 * AHI's timing.
 *
 * When the last program stops, the stream goes on with silence for the
 * linger time (LINGER_S seconds, or ENV:BTAUDIO_LINGER), so the next sound
 * plays at once instead of after a new connection. Stop() never waits for
 * the link.
 *
 * Until the stream runs, and whenever it cannot (no route saved, peer off
 * or out of range, adapter busy), the worker keeps AHI's clock going by
 * mixing in real time into nothing, and tries to connect again every
 * RETRY_S seconds, so a program that plays through AHI never waits for
 * the headphones.
 */
#include <stdarg.h>
#include <stdint.h>
#include <exec/exec.h>
#include <exec/resident.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <utility/hooks.h>
#include <devices/ahi.h>
#include <libraries/ahi_sub.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/utility.h>
#include <interfaces/ahi_sub.h>
#include <interfaces/bluetooth2.h>
#include <interfaces/bluetooth2audio.h>
#include <interfaces/bluetooth2control.h>

#define VERSION   6
#define REVISION  2
#define VSTRING   "btaudio.audio 6.2 (18.12.2026)\r\n"

#ifndef LOGFILE
#define LOGFILE "RAM:btaudio.log"
#endif

#define RETRY_S     10          /* between attempts to reach the peer */
#define LINGER_S    30          /* silence kept streaming after the last program stops */
#define MAX_CLIENTS 4           /* programs playing at once */
#define CHUNK       512         /* frames mixed per step */
#define TICK_FRAMES(rate) ((rate) / 50)

struct ExecIFace *IExec;
struct UtilityIFace *IUtility;
struct DOSIFace *IDOS;
struct Library *UtilityBase, *DOSBase;

struct BTABase {
    struct Library lib;
    BPTR seglist;
};

/* one program playing: an AHIAudioCtrlDrv between Start and Stop */
struct bta {
    struct AHIAudioCtrlDrv *ac;
    int16 *mixbuf;
    uint32 mixbuf_size;
    uint32 mix_left;            /* mixed frames not yet copied */
    uint32 mix_pos;             /* first of them, in frames */
    uint32 rate;
    uint32 frames, underruns;
};

/* the one stream, shared by everything that plays */
static struct {
    struct SignalSemaphore lock;
    struct Library *base;
    struct bta *clients[MAX_CLIENTS];
    uint32 count;
    struct Process *worker;
    uint32 rate;                /* of the stream bt2 runs now */
    uint32 linger;              /* frames of silence before it ends */
    uint32 idle;                /* frames of silence sent since the last client left */
    int streaming;
    int restart;                /* ended for a client at another rate */
    uint32 sent;
    struct BTAudioRoute route;
    int16 scratch[2 * CHUNK];
    int32 sum[2 * CHUNK];
} g;

void *memset(void *d, int c, unsigned long n)
{
    uint8 *p = d;
    while (n--)
        *p++ = c;
    return d;
}

void *memcpy(void *d, const void *s, unsigned long n)
{
    uint8 *p = d;
    const uint8 *q = s;
    while (n--)
        *p++ = *q++;
    return d;
}

static void VARARGS68K logf(const char *fmt, ...)
{
    char line[200];
    va_list ap;
    BPTR fh;

    va_startlinear(ap, fmt);
    IUtility->VSNPrintf(line, sizeof(line), fmt, va_getlinearva(ap, APTR));
    va_end(ap);
    IExec->DebugPrintF("btaudio: %s", line);
    fh = IDOS->Open(LOGFILE, MODE_READWRITE);
    if (fh) {
        IDOS->ChangeFilePosition(fh, 0, OFFSET_END);
        IDOS->FPuts(fh, line);
        IDOS->Close(fh);
    }
}

/* ------------------------------------------------------------------ */

/* Mix n frames (n <= CHUNK) of one program with AHI's hooks into dst as
   native interleaved stereo, or into nothing if dst is NULL. Called with
   g.lock held. */
static void mix(struct bta *b, int16 *dst, uint32 n)
{
    struct AHIAudioCtrlDrv *ac = b->ac;
    int stereo = ac->ahiac_BuffType == AHIST_S16S;
    uint32 i, k;

    IExec->Forbid();            /* no task runs AHI calls into a half-done mix */
    while (n) {
        if (b->mix_left == 0) {
            if (ac->ahiac_PlayerFunc)
                IUtility->CallHookPkt(ac->ahiac_PlayerFunc, ac, NULL);
            if (!ac->ahiac_MixerFunc || !b->mixbuf || ac->ahiac_BuffSamples == 0 ||
                ac->ahiac_BuffSamples * (stereo ? 4 : 2) > b->mixbuf_size) {
                if (dst)
                    memset(dst, 0, n * 4);
                b->underruns++;
                break;
            }
            IUtility->CallHookPkt(ac->ahiac_MixerFunc, ac, b->mixbuf);
            b->mix_left = ac->ahiac_BuffSamples;
            b->mix_pos = 0;
        }
        k = n < b->mix_left ? n : b->mix_left;
        if (dst) {
            if (stereo) {
                const int16 *src = b->mixbuf + 2 * b->mix_pos;
                for (i = 0; i < 2 * k; i++)
                    *dst++ = src[i];
            } else {
                const int16 *src = b->mixbuf + b->mix_pos;
                for (i = 0; i < k; i++, dst += 2)
                    dst[0] = dst[1] = src[i];
            }
        }
        b->mix_pos += k;
        b->mix_left -= k;
        b->frames += k;
        n -= k;
    }
    IExec->Permit();
}

/* Keep the clock of programs at another rate than the stream going:
   the frames they would have played in n frames of the stream. */
static void mix_aside(struct bta *b, uint32 n, uint32 rate)
{
    uint32 m = (uint32)((uint64)n * b->rate / rate);

    while (m) {
        uint32 k = m < CHUNK ? m : CHUNK;
        mix(b, NULL, k);
        m -= k;
    }
}

static int any_at(uint32 rate)
{
    uint32 i;

    for (i = 0; i < g.count; i++)
        if (g.clients[i]->rate == rate)
            return 1;
    return 0;
}

/* bt2 pulls the next stretch of audio, on the controller's task. Returning
   0 ends the stream. */
static int32_t read_pcm(void *context, uint8_t *data, uint32_t length)
{
    uint32 frames = length / 4, n, i, j;
    int32 v;

    IExec->ObtainSemaphore(&g.lock);
    g.streaming = 1;
    if (g.count && !any_at(g.rate)) {
        g.restart = 1;          /* everyone left plays at another rate */
        IExec->ReleaseSemaphore(&g.lock);
        return 0;
    }
    if (!g.count) {
        if (g.idle >= g.linger) {
            IExec->ReleaseSemaphore(&g.lock);
            return 0;
        }
        g.idle += frames;
        IExec->ReleaseSemaphore(&g.lock);
        memset(data, 0, length);
        return length;
    }
    g.idle = 0;
    while (frames) {
        n = frames < CHUNK ? frames : CHUNK;
        memset(g.sum, 0, n * 8);
        for (i = 0; i < g.count; i++) {
            struct bta *b = g.clients[i];
            if (b->rate != g.rate) {
                mix_aside(b, n, g.rate);
                continue;
            }
            mix(b, g.scratch, n);
            for (j = 0; j < 2 * n; j++)
                g.sum[j] += g.scratch[j];
        }
        for (j = 0; j < 2 * n; j++, data += 2) {
            v = g.sum[j];
            if (v > 32767)
                v = 32767;
            else if (v < -32768)
                v = -32768;
            data[0] = v & 0xff;
            data[1] = (v >> 8) & 0xff;
        }
        frames -= n;
    }
    IExec->ReleaseSemaphore(&g.lock);
    memset(data, 0, length & 3);
    return length;
}

static void sent_pcm(void *context, uint32_t frames)
{
    g.sent = frames;
}

/* With no stream: keep every program's clock going for about s seconds,
   mixing into nothing. Returns 0 as soon as nobody plays. */
static int run_silent(uint32 s)
{
    uint32 ticks, i;
    int playing = 1;

    for (ticks = 0; ticks < s * 50 && playing; ticks++) {
        IDOS->Delay(1);
        IExec->ObtainSemaphore(&g.lock);
        for (i = 0; i < g.count; i++)
            mix_aside(g.clients[i], TICK_FRAMES(g.clients[i]->rate), g.clients[i]->rate);
        playing = g.count != 0;
        IExec->ReleaseSemaphore(&g.lock);
    }
    return playing;
}

static uint32 linger_seconds(void)
{
    char buf[12];
    int32 v;

    if (IDOS->GetVar("BTAUDIO_LINGER", buf, sizeof(buf), 0) > 0 && IDOS->StrToLong(buf, &v) > 0 && v >= 0)
        return (uint32)v;
    return LINGER_S;
}

/* One stream to the saved route, at rate. Returns when it ends: 1 if it
   ran, 0 if it never started. */
static int play_once(uint32 rate)
{
    struct MsgPort *port;
    struct IORequest *io = NULL;
    struct Bluetooth2IFace *bt;
    struct Bluetooth2AudioIFace *audio;
    struct BT2AudioOutput out;
    struct BTHCIError error;
    enum BTHCIResult result;
    uint32 linger = linger_seconds();
    int ran = 0;

    port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    if (port)
        io = IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct IOStdReq),
                                       ASOIOR_ReplyPort, port, TAG_DONE);
    if (!io || IExec->OpenDevice(BLUETOOTH2_NAME, 0, io, 0)) {
        logf(io ? "cannot open %s\n" : "out of memory\n", BLUETOOTH2_NAME);
        if (io)
            IExec->FreeSysObject(ASOT_IOREQUEST, io);
        if (port)
            IExec->FreeSysObject(ASOT_PORT, port);
        return 0;
    }
    bt = (struct Bluetooth2IFace *)IExec->GetInterface((struct Library *)io->io_Device,
        BLUETOOTH2_INTERFACE, BLUETOOTH2_INTERFACE_VERSION, NULL);
    audio = (struct Bluetooth2AudioIFace *)IExec->GetInterface((struct Library *)io->io_Device,
        BLUETOOTH2_AUDIO_INTERFACE, BLUETOOTH2_AUDIO_VERSION, NULL);
    if (!bt || !audio) {
        logf("%s has no %s interface\n", BLUETOOTH2_NAME, bt ? "audio-route" : "main");
    } else if (bt->control_AudioOutput(&out, FALSE) != BT_HCI_OK || !out.Selected) {
        logf("no output chosen: use \"Use for system audio\" in Bluetooth2 Prefs\n");
    } else {
        IExec->ObtainSemaphore(&g.lock);
        memset(&g.route, 0, sizeof(g.route));
        memcpy(g.route.PCM.Audio.Address, out.Peer, 6);
        g.route.PCM.Audio.Rate = rate;
        g.route.PCM.Read = read_pcm;
        g.route.Sent = sent_pcm;
        g.rate = rate;
        g.linger = linger * rate;
        g.idle = 0;
        g.sent = 0;
        g.streaming = 0;
        g.restart = 0;
        IExec->ReleaseSemaphore(&g.lock);
        memset(&error, 0, sizeof(error));
        logf("connecting to %02lx:%02lx:%02lx:%02lx:%02lx:%02lx at %lu Hz, linger %lu s\n",
            (uint32)out.Peer[0], (uint32)out.Peer[1], (uint32)out.Peer[2], (uint32)out.Peer[3],
            (uint32)out.Peer[4], (uint32)out.Peer[5], rate, linger);
        result = audio->PlayController(out.Local, &g.route, &error);
        logf("stream %s: result %ld, HCI %04lx status %02lx, transport %ld, AVDTP %02lx/%02lx, %lu frames sent\n",
            g.restart ? "ended for a new rate" : g.streaming ? "ended" : "did not start",
            (int32)result, (uint32)error.Opcode, (uint32)error.Status, error.TransportError,
            (uint32)g.route.PCM.Audio.Signal, (uint32)g.route.PCM.Audio.Status, g.sent);
        ran = g.streaming;
        g.streaming = 0;
    }
    if (audio)
        IExec->DropInterface((struct Interface *)audio);
    if (bt)
        IExec->DropInterface((struct Interface *)bt);
    IExec->CloseDevice(io);
    IExec->FreeSysObject(ASOT_IOREQUEST, io);
    IExec->FreeSysObject(ASOT_PORT, port);
    return ran;
}

/* Runs while anybody plays or the stream lingers. It keeps the library
   open, so its code stays loaded. */
static void worker(void)
{
    uint32 rate;

    for (;;) {
        IExec->ObtainSemaphore(&g.lock);
        if (!g.count) {
            g.worker = NULL;
            g.base->lib_OpenCnt--;
            IExec->ReleaseSemaphore(&g.lock);
            logf("link closed\n");
            return;
        }
        rate = g.clients[0]->rate;
        IExec->ReleaseSemaphore(&g.lock);

        /* after a stream that ran (lingered out, a new rate, or the peer
           went away) try again at once; after a failed connect, wait */
        if (!play_once(rate))
            run_silent(RETRY_S);
    }
}

/* ------------------------------------------------------------------ */

static uint32 rate_index(uint32 freq)
{
    return freq >= 46050 ? 1 : 0;
}

static uint32 rate_of(uint32 index)
{
    return index ? 48000 : 44100;
}

static ULONG _AllocAudio(struct AHIsubIFace *Self, struct TagItem *tags, struct AHIAudioCtrlDrv *ac)
{
    struct bta *b;

    b = IExec->AllocVecTags(sizeof *b, AVT_Type, MEMF_SHARED, AVT_ClearWithValue, 0, TAG_DONE);
    ac->ahiac_DriverData = b;
    if (!b)
        return AHISF_ERROR;
    b->ac = ac;
    ac->ahiac_MixFreq = rate_of(rate_index(ac->ahiac_MixFreq));
    b->rate = ac->ahiac_MixFreq;
    return AHISF_MIXING | AHISF_TIMING | AHISF_KNOWSTEREO;
}

/* Take a program off the stream. The stream itself lingers. */
static void stop_play(struct bta *b)
{
    uint32 i;
    int found = 0;

    IExec->ObtainSemaphore(&g.lock);
    for (i = 0; i < g.count; i++) {
        if (g.clients[i] == b)
            found = 1;
        if (found && i + 1 < g.count)
            g.clients[i] = g.clients[i + 1];
    }
    if (found)
        g.count--;
    IExec->ReleaseSemaphore(&g.lock);
    if (found)
        logf("stop: %lu frames mixed, %lu without mixer; %lu still playing\n", b->frames, b->underruns, g.count);
    if (b->mixbuf)
        IExec->FreeVec(b->mixbuf);
    b->mixbuf = NULL;
}

static void _FreeAudio(struct AHIsubIFace *Self, struct AHIAudioCtrlDrv *ac)
{
    struct bta *b = ac ? ac->ahiac_DriverData : NULL;

    if (b) {
        stop_play(b);
        IExec->FreeVec(b);
        ac->ahiac_DriverData = NULL;
    }
}

static void _Disable(struct AHIsubIFace *Self, struct AHIAudioCtrlDrv *ac)
{
    IExec->Forbid();
}

static void _Enable(struct AHIsubIFace *Self, struct AHIAudioCtrlDrv *ac)
{
    IExec->Permit();
}

static ULONG _Start(struct AHIsubIFace *Self, ULONG flags, struct AHIAudioCtrlDrv *ac)
{
    struct bta *b = ac->ahiac_DriverData;
    ULONG rc = AHIE_OK;
    const char *link;

    if (!b)
        return AHIE_NOMEM;
    if (!(flags & AHISF_PLAY))
        return AHIE_UNKNOWN;
    stop_play(b);
    b->mixbuf_size = ac->ahiac_BuffSize;
    b->mixbuf = IExec->AllocVecTags(b->mixbuf_size + 16, AVT_Type, MEMF_SHARED, AVT_Alignment, 16,
                                    AVT_ClearWithValue, 0, TAG_DONE);
    if (!b->mixbuf)
        return AHIE_NOMEM;
    b->mix_left = b->mix_pos = 0;
    b->frames = b->underruns = 0;

    IExec->ObtainSemaphore(&g.lock);
    if (g.count >= MAX_CLIENTS) {
        rc = AHIE_UNKNOWN;
    } else {
        g.clients[g.count++] = b;
        if (!g.worker) {
            g.base->lib_OpenCnt++;
            g.worker = IDOS->CreateNewProcTags(
                NP_Entry, (APTR)worker,
                NP_Name, "btaudio.audio",
                NP_Priority, 21,
                NP_Child, FALSE,
                NP_Input, ZERO,
                NP_Output, ZERO,
                NP_CloseInput, FALSE,
                NP_CloseOutput, FALSE,
                TAG_DONE);
            if (!g.worker) {
                g.base->lib_OpenCnt--;
                g.count--;
                rc = AHIE_NOMEM;
            }
        }
    }
    link = g.streaming ? "streaming" : "connecting";
    IExec->ReleaseSemaphore(&g.lock);
    if (rc != AHIE_OK)
        return rc;
    logf("start: %ld Hz, buffer %ld samples (%ld bytes, type %lx); link %s\n",
         b->rate, ac->ahiac_BuffSamples, ac->ahiac_BuffSize, ac->ahiac_BuffType, link);
    return AHIE_OK;
}

static ULONG _Update(struct AHIsubIFace *Self, ULONG flags, struct AHIAudioCtrlDrv *ac)
{
    return 0;
}

static ULONG _Stop(struct AHIsubIFace *Self, ULONG flags, struct AHIAudioCtrlDrv *ac)
{
    struct bta *b = ac ? ac->ahiac_DriverData : NULL;

    if (b && (flags & AHISF_PLAY))
        stop_play(b);
    return 0;
}

static ULONG _SetVol(struct AHIsubIFace *Self, UWORD ch, Fixed vol, sposition pan, struct AHIAudioCtrlDrv *ac, ULONG flags)
{
    return AHIS_UNKNOWN;
}

static ULONG _SetFreq(struct AHIsubIFace *Self, UWORD ch, ULONG freq, struct AHIAudioCtrlDrv *ac, ULONG flags)
{
    return AHIS_UNKNOWN;
}

static ULONG _SetSound(struct AHIsubIFace *Self, UWORD ch, UWORD snd, ULONG off, LONG len, struct AHIAudioCtrlDrv *ac, ULONG flags)
{
    return AHIS_UNKNOWN;
}

static ULONG _SetEffect(struct AHIsubIFace *Self, APTR effect, struct AHIAudioCtrlDrv *ac)
{
    return AHIS_UNKNOWN;
}

static ULONG _LoadSound(struct AHIsubIFace *Self, UWORD snd, ULONG type, APTR info, struct AHIAudioCtrlDrv *ac)
{
    return AHIS_UNKNOWN;
}

static ULONG _UnloadSound(struct AHIsubIFace *Self, UWORD snd, struct AHIAudioCtrlDrv *ac)
{
    return AHIS_UNKNOWN;
}

static LONG _GetAttr(struct AHIsubIFace *Self, ULONG attr, LONG arg, LONG def, struct TagItem *tags, struct AHIAudioCtrlDrv *ac)
{
    switch (attr) {
    case AHIDB_Bits:            return 16;
    case AHIDB_Frequencies:     return 2;
    case AHIDB_Frequency:       return rate_of(arg);
    case AHIDB_Index:           return rate_index(arg);
    case AHIDB_Author:          return (LONG)"Adam Polkosnik";
    case AHIDB_Copyright:       return (LONG)"GPL-2.0-or-later";
    case AHIDB_Version:         return (LONG)VSTRING;
    case AHIDB_Annotation:
        return (LONG)"Bluetooth headphones or speaker (A2DP) through bluetooth2.device.\n"
                     "Choose the device with \"Use for system audio\" in Bluetooth2 Prefs.";
    case AHIDB_Record:
    case AHIDB_FullDuplex:      return FALSE;
    case AHIDB_Realtime:        return TRUE;
    case AHIDB_MaxRecordSamples: return 0;
    case AHIDB_MinMonitorVolume:
    case AHIDB_MaxMonitorVolume:
    case AHIDB_MinOutputVolume:
    case AHIDB_MaxOutputVolume: return 0;
    case AHIDB_Inputs:          return 0;
    case AHIDB_Outputs:         return 1;
    case AHIDB_Output:          return (LONG)"Bluetooth";
    }
    return def;
}

static LONG _HardwareControl(struct AHIsubIFace *Self, ULONG attr, LONG arg, struct AHIAudioCtrlDrv *ac)
{
    return FALSE;
}

/* ------------------------------------------------------------------ */
/* library and interfaces */

int32 _start(void)
{
    return RETURN_FAIL;
}

static uint32 _Obtain(struct Interface *Self)  { return Self->Data.RefCount++; }
static uint32 _Release(struct Interface *Self) { return Self->Data.RefCount--; }

static const struct Resident lib_res;

static struct Library *libOpen(struct LibraryManagerInterface *Self, ULONG version)
{
    struct Library *base = Self->Data.LibBase;

    base->lib_OpenCnt++;
    base->lib_Flags &= ~LIBF_DELEXP;
    return base;
}

static void close_libs(void)
{
    if (IDOS)
        IExec->DropInterface((struct Interface *)IDOS);
    if (DOSBase)
        IExec->CloseLibrary(DOSBase);
    if (IUtility)
        IExec->DropInterface((struct Interface *)IUtility);
    if (UtilityBase)
        IExec->CloseLibrary(UtilityBase);
    IDOS = NULL;
    DOSBase = NULL;
    IUtility = NULL;
    UtilityBase = NULL;
}

static APTR libExpunge(struct LibraryManagerInterface *Self)
{
    struct BTABase *base = (struct BTABase *)Self->Data.LibBase;
    APTR seg;

    if (base->lib.lib_OpenCnt) {
        base->lib.lib_Flags |= LIBF_DELEXP;
        return NULL;
    }
    seg = (APTR)base->seglist;
    IExec->Remove((struct Node *)base);
    close_libs();
    IExec->DeleteLibrary((struct Library *)base);
    return seg;
}

static APTR libClose(struct LibraryManagerInterface *Self)
{
    struct Library *base = Self->Data.LibBase;

    base->lib_OpenCnt--;
    if (base->lib_OpenCnt == 0 && (base->lib_Flags & LIBF_DELEXP))
        return libExpunge(Self);
    return NULL;
}

static struct Library *libInit(struct Library *lb, APTR seglist, struct Interface *exec)
{
    struct BTABase *base = (struct BTABase *)lb;

    IExec = (struct ExecIFace *)exec;
    base->lib.lib_Node.ln_Type = NT_LIBRARY;
    base->lib.lib_Node.ln_Pri = 0;
    base->lib.lib_Node.ln_Name = (STRPTR)lib_res.rt_Name;
    base->lib.lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    base->lib.lib_Version = VERSION;
    base->lib.lib_Revision = REVISION;
    base->lib.lib_IdString = (STRPTR)VSTRING;
    base->seglist = (BPTR)seglist;
    IExec->InitSemaphore(&g.lock);
    g.base = (struct Library *)base;

    UtilityBase = IExec->OpenLibrary("utility.library", 50);
    if (UtilityBase)
        IUtility = (struct UtilityIFace *)IExec->GetInterface(UtilityBase, "main", 1, NULL);
    DOSBase = IExec->OpenLibrary("dos.library", 50);
    if (DOSBase)
        IDOS = (struct DOSIFace *)IExec->GetInterface(DOSBase, "main", 1, NULL);
    if (!IUtility || !IDOS) {
        close_libs();
        return NULL;
    }
    return (struct Library *)base;
}

static const APTR manager_vectors[] = {
    (APTR)_Obtain, (APTR)_Release, NULL, NULL,
    (APTR)libOpen, (APTR)libClose, (APTR)libExpunge, NULL,
    (APTR)-1
};

static const struct TagItem managerTags[] = {
    { MIT_Name,        (Tag)"__library"     },
    { MIT_VectorTable, (Tag)manager_vectors },
    { MIT_Version,     1                    },
    { TAG_DONE,        0                    }
};

static const APTR main_vectors[] = {
    (APTR)_Obtain, (APTR)_Release, NULL, NULL,
    (APTR)_AllocAudio, (APTR)_FreeAudio, (APTR)_Disable, (APTR)_Enable,
    (APTR)_Start, (APTR)_Update, (APTR)_Stop,
    (APTR)_SetVol, (APTR)_SetFreq, (APTR)_SetSound, (APTR)_SetEffect,
    (APTR)_LoadSound, (APTR)_UnloadSound,
    (APTR)_GetAttr, (APTR)_HardwareControl,
    (APTR)-1
};

static const struct TagItem mainTags[] = {
    { MIT_Name,        (Tag)"main"       },
    { MIT_VectorTable, (Tag)main_vectors },
    { MIT_Version,     1                 },
    { TAG_DONE,        0                 }
};

static const CONST_APTR interfaces[] = { managerTags, mainTags, NULL };

static const struct TagItem createTags[] = {
    { CLT_DataSize,   sizeof(struct BTABase) },
    { CLT_InitFunc,   (Tag)libInit           },
    { CLT_Interfaces, (Tag)interfaces        },
    { TAG_DONE,       0                      }
};

static const struct Resident lib_res __attribute__((used)) = {
    RTC_MATCHWORD,
    (struct Resident *)&lib_res,
    (APTR)(&lib_res + 1),
    RTF_NATIVE | RTF_AUTOINIT,
    VERSION,
    NT_LIBRARY,
    0,
    "btaudio.audio",
    VSTRING,
    (APTR)createTags
};

static const char verstag[] __attribute__((used)) = "\0$VER: " VSTRING;
