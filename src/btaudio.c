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
 * or out of range, adapter busy), a clock task keeps AHI's clock going in
 * real time, so a program that plays through AHI never waits for the
 * headphones. What it mixes goes into a buffer of up to RING_S seconds,
 * which the stream plays first once it runs, so the sound that started the
 * connection is heard. Silence at the front of that buffer is dropped, so
 * the delay goes back to nothing at the next pause. If the connection
 * fails, the buffer is emptied, and the worker tries again every RETRY_S
 * seconds.
 *
 * Output volume: one for the device. It is the output volume in AHI
 * Prefs of the unit set to the Bluetooth mode: the Music unit if it is,
 * else the first numbered unit that is. AHI hands a driver a unit's volume
 * only when a program opens the unit, and not at all when Use is clicked,
 * so the clock task watches ENV:Sys/ahi.prefs itself and takes each new
 * setting at once; the volumes AHI passes on opening are ignored.
 * Headphones with AVRCP absolute volume keep the volume and apply it
 * themselves: they report each change (bt2's SetVolumeHandler,
 * audio-route version 2), which becomes the device volume, and they are
 * sent the device volume when they connect and when AHI Prefs changes it
 * (SetSinkVolume). With other sinks the driver scales the stream itself,
 * and their volume and mute buttons, sent as AVRCP commands
 * (SetButtonHandler), change it in 3 dB steps.
 */
#include <stdarg.h>
#include <stdint.h>
#include <exec/exec.h>
#include <exec/resident.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <dos/notify.h>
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
#define REVISION  7
#define VSTRING   "btaudio.audio 6.7 (19.12.2026)\r\n"

#ifndef LOGFILE
#define LOGFILE "RAM:btaudio.log"
#endif

#define RETRY_S     10          /* between attempts to reach the peer */
#define LINGER_S    30          /* silence kept streaming after the last program stops */
#define MAX_CLIENTS 4           /* programs playing at once */
#define CHUNK       512         /* frames mixed per step */
#define RING_S      6           /* most audio kept while the stream is not running */
#define SILENT_BLK  256         /* frames of silence dropped at once from the buffer */
#define SILENT_MAX  4           /* sample values this small count as silence */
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
    int16 mixed[2 * CHUNK];
    int32 sum[2 * CHUNK];
    /* audio mixed while no stream ran, native interleaved stereo */
    int16 *ring;
    uint32 ring_size, ring_head, ring_len;  /* in frames */
    struct Process *clock;
    int clock_quit;
    volatile uint32 gain;       /* the device volume, 0x10000 = 0 dB */
    volatile int muted;
    volatile int absolute;      /* the sink reports and applies the volume */
    struct Bluetooth2AudioIFace *audio2;   /* while a stream runs, under lock */
    int32 sink_request;         /* a volume for the headphones, 0-127, or -1 */
    uint32 prefs_volume;        /* the last one read from AHI's prefs */
    int prefs_set;
} g;

/* volume steps for the buttons: 0 dB down to -60 dB, 3 dB apart */
static const uint32 steps[] = {
    65536, 46396, 32846, 23253, 16462, 11654, 8250, 5841, 4135, 2927, 2072,
    1467, 1039, 735, 521, 369, 261, 185, 131, 93, 66
};
#define STEPS (sizeof(steps) / sizeof(steps[0]))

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

/* Mix n frames (n <= CHUNK) of every program into out, as native
   interleaved stereo at the stream's rate. Called with g.lock held. */
static void mix_all(int16 *out, uint32 n)
{
    uint32 i, j, gain;
    int32 v;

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
    gain = g.muted ? 0 : g.absolute ? 0x10000 : g.gain;
    for (j = 0; j < 2 * n; j++) {
        v = gain == 0x10000 ? g.sum[j] : (int32)(((int64)g.sum[j] * gain) >> 16);
        out[j] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
    }
}

/* The buffer of audio mixed while no stream ran. All with g.lock held. */
static void ring_put(const int16 *src, uint32 n)
{
    uint32 tail;

    if (n > g.ring_size) {
        src += 2 * (n - g.ring_size);
        n = g.ring_size;
    }
    if (g.ring_len + n > g.ring_size) {     /* full: drop the oldest */
        uint32 d = g.ring_len + n - g.ring_size;
        g.ring_head = (g.ring_head + d) % g.ring_size;
        g.ring_len -= d;
    }
    while (n) {
        uint32 k;
        tail = (g.ring_head + g.ring_len) % g.ring_size;
        k = g.ring_size - tail;
        if (k > n)
            k = n;
        memcpy(g.ring + 2 * tail, src, k * 4);
        g.ring_len += k;
        src += 2 * k;
        n -= k;
    }
}

static uint32 ring_get(int16 *dst, uint32 n)
{
    uint32 got = 0;

    while (n && g.ring_len) {
        uint32 k = g.ring_size - g.ring_head;
        if (k > g.ring_len)
            k = g.ring_len;
        if (k > n)
            k = n;
        memcpy(dst, g.ring + 2 * g.ring_head, k * 4);
        g.ring_head = (g.ring_head + k) % g.ring_size;
        g.ring_len -= k;
        dst += 2 * k;
        got += k;
        n -= k;
    }
    return got;
}

/* Drop whole blocks of silence at the front, so the delay the buffer adds
   goes away at the next pause. */
static void ring_skip_silence(void)
{
    while (g.ring_len >= SILENT_BLK) {
        uint32 i, f = g.ring_head;
        for (i = 0; i < SILENT_BLK; i++, f = f + 1 == g.ring_size ? 0 : f + 1) {
            int16 l = g.ring[2 * f], r = g.ring[2 * f + 1];
            if (l > SILENT_MAX || l < -SILENT_MAX || r > SILENT_MAX || r < -SILENT_MAX)
                return;
        }
        g.ring_head = (g.ring_head + SILENT_BLK) % g.ring_size;
        g.ring_len -= SILENT_BLK;
    }
}

/* bt2 pulls the next stretch of audio, on the controller's task. Returning
   0 ends the stream. */
static int32_t read_pcm(void *context, uint8_t *data, uint32_t length)
{
    uint32 frames = length / 4, n, k, j;

    IExec->ObtainSemaphore(&g.lock);
    g.streaming = 1;
    if (g.sink_request >= 0 && g.audio2) {
        int32 v = g.sink_request;
        g.sink_request = -1;
        g.audio2->SetSinkVolume(v);
        logf("headphones asked for volume %ld/127\n", v);
    }
    if (g.count && !any_at(g.rate)) {
        g.restart = 1;          /* everyone left plays at another rate */
        IExec->ReleaseSemaphore(&g.lock);
        return 0;
    }
    if (!g.count && !g.ring_len) {
        if (g.idle >= g.linger) {
            IExec->ReleaseSemaphore(&g.lock);
            return 0;
        }
        g.idle += frames;
        IExec->ReleaseSemaphore(&g.lock);
        memset(data, 0, length);
        return length;
    }
    if (g.count)
        g.idle = 0;
    while (frames) {
        n = frames < CHUNK ? frames : CHUNK;
        if (g.ring_len) {
            /* what was mixed before the stream ran plays first; live
               audio queues behind it */
            if (g.count) {
                mix_all(g.mixed, n);
                ring_put(g.mixed, n);
            }
            ring_skip_silence();
            k = ring_get(g.mixed, n);
            if (k < n)
                memset(g.mixed + 2 * k, 0, (n - k) * 4);
        } else if (g.count) {
            mix_all(g.mixed, n);
        } else {
            memset(g.mixed, 0, n * 4);
        }
        for (j = 0; j < 2 * n; j++, data += 2) {
            data[0] = g.mixed[j] & 0xff;
            data[1] = (g.mixed[j] >> 8) & 0xff;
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

static uint32 ticks_now(void)
{
    struct DateStamp ds;

    IDOS->DateStamp(&ds);
    return ((uint32)ds.ds_Days * 1440 + ds.ds_Minute) * 50 * 60 + ds.ds_Tick;
}

#define AHI_PREFS "ENV:Sys/ahi.prefs"

static int same4(const uint8 *p, const char *id)
{
    return p[0] == id[0] && p[1] == id[1] && p[2] == id[2] && p[3] == id[3];
}

static uint32 be32(const uint8 *p)
{
    return (uint32)p[0] << 24 | (uint32)p[1] << 16 | (uint32)p[2] << 8 | p[3];
}

/* The output volume in AHI's prefs of the unit in the Bluetooth mode
   (mode IDs 0x00F5xxxx): the Music unit's if it is, else the first
   numbered unit's. -1 if none is, or the prefs can't be read. */
static int32 prefs_volume(void)
{
    static uint8 buf[2048];
    int32 len, music = -1, numbered = -1;
    uint32 i, size;
    BPTR fh = IDOS->Open(AHI_PREFS, MODE_OLDFILE);

    if (!fh)
        return -1;
    len = IDOS->Read(fh, buf, sizeof(buf));
    IDOS->Close(fh);
    if (len < 12 || !same4(buf, "FORM") || !same4(buf + 8, "PREF"))
        return -1;
    for (i = 12; i + 8 <= (uint32)len; i += 8 + size + (size & 1)) {
        size = be32(buf + i + 4);
        if (i + 8 + size > (uint32)len)
            break;
        /* AHIU: unit, pad, channels (16 bits), audio mode, frequency,
           monitor volume, input gain, output volume, ... */
        if (!same4(buf + i, "AHIU") || size < 24)
            continue;
        if (be32(buf + i + 12) >> 16 != 0x00F5)
            continue;
        if (buf[i + 8] == 0xff)
            music = (int32)be32(buf + i + 28);
        else if (numbered < 0)
            numbered = (int32)be32(buf + i + 28);
    }
    i = (uint32)(music >= 0 ? music : numbered);
    if (music < 0 && numbered < 0)
        return -1;
    return i > 0x10000 ? 0x10000 : (int32)i;
}

/* Take the device volume from AHI's prefs, if it changed there. */
static void read_prefs(void)
{
    int32 v = prefs_volume();

    if (v < 0)
        return;
    IExec->ObtainSemaphore(&g.lock);
    if (!g.prefs_set || (uint32)v != g.prefs_volume) {
        g.prefs_volume = v;
        g.prefs_set = 1;
        g.gain = v;
        g.muted = 0;
        if (g.absolute)
            g.sink_request = ((uint32)v * 127 + 0x8000) >> 16;
        logf("AHI Prefs output volume %08lx\n", (uint32)v);
    }
    IExec->ReleaseSemaphore(&g.lock);
}

/* While no stream runs, run AHI in real time into the buffer. All the
   while, watch AHI's prefs for the volume. */
static void clock_task(void)
{
    uint32 last = ticks_now(), now, dt, acc = 0, n, k;
    struct Task *worker;
    struct NotifyRequest nr;
    int8 sig = IExec->AllocSignal(-1);
    int notify = 0;

    memset(&nr, 0, sizeof(nr));
    if (sig >= 0) {
        nr.nr_Name = AHI_PREFS;
        nr.nr_Flags = NRF_SEND_SIGNAL;
        nr.nr_stuff.nr_Signal.nr_Task = IExec->FindTask(NULL);
        nr.nr_stuff.nr_Signal.nr_SignalNum = sig;
        notify = IDOS->StartNotify(&nr) != 0;
    }
    read_prefs();

    for (;;) {
        IDOS->Delay(1);
        if (notify && (IExec->SetSignal(0, 1UL << sig) & (1UL << sig)))
            read_prefs();
        now = ticks_now();
        dt = now - last;
        last = now;
        if (dt > 10)
            dt = 10;            /* after a stall, do not race to catch up */
        IExec->ObtainSemaphore(&g.lock);
        if (g.clock_quit)
            break;
        if (g.count && !g.streaming && g.rate) {
            acc += dt * g.rate;
            n = acc / 50;
            acc %= 50;
            while (n) {
                k = n < CHUNK ? n : CHUNK;
                mix_all(g.mixed, k);
                ring_put(g.mixed, k);
                n -= k;
            }
        } else {
            acc = 0;
        }
        IExec->ReleaseSemaphore(&g.lock);
    }
    IExec->ReleaseSemaphore(&g.lock);
    if (notify)
        IDOS->EndNotify(&nr);
    if (sig >= 0)
        IExec->FreeSignal(sig);
    IExec->ObtainSemaphore(&g.lock);
    worker = (struct Task *)g.worker;
    IExec->Forbid();
    g.clock = NULL;
    IExec->ReleaseSemaphore(&g.lock);
    IExec->Signal(worker, SIGBREAKF_CTRL_F);
}

/* After a connection that failed: wait about s seconds, while anybody
   plays. */
static void wait_retry(uint32 s)
{
    uint32 ticks;
    int playing = 1;

    for (ticks = 0; ticks < s * 50 && playing; ticks++) {
        IDOS->Delay(1);
        IExec->ObtainSemaphore(&g.lock);
        playing = g.count != 0;
        IExec->ReleaseSemaphore(&g.lock);
    }
}

static uint32 linger_seconds(void)
{
    char buf[12];
    int32 v;

    if (IDOS->GetVar("BTAUDIO_LINGER", buf, sizeof(buf), 0) > 0 && IDOS->StrToLong(buf, &v) > 0 && v >= 0)
        return (uint32)v;
    return LINGER_S;
}

/* The headphones' AVRCP buttons bt2 does not use itself, on the
   controller task while the stream runs. */
#define AVRCP_VOLUME_UP   0x41
#define AVRCP_VOLUME_DOWN 0x42
#define AVRCP_MUTE        0x43

static int32_t button(void *context, uint8_t operation, int32_t pressed)
{
    uint32 i, gain;

    if (operation != AVRCP_VOLUME_UP && operation != AVRCP_VOLUME_DOWN && operation != AVRCP_MUTE)
        return 0;
    if (!pressed)
        return 1;
    if (operation == AVRCP_MUTE) {
        g.muted = !g.muted;
        logf("button: %s\n", g.muted ? "muted" : "unmuted");
        return 1;
    }
    if (operation == AVRCP_VOLUME_UP && g.muted) {
        g.muted = 0;            /* the first press only unmutes */
        logf("button: unmuted\n");
        return 1;
    }
    /* the first step at or below the current volume */
    gain = g.gain;
    for (i = 0; i < STEPS - 1 && steps[i] > gain; i++)
        ;
    if (operation == AVRCP_VOLUME_UP) {
        if (i)
            i--;
    } else if (steps[i] == gain && i < STEPS - 1) {
        i++;
    }
    g.gain = steps[i];
    logf("button: volume %s, -%lu dB\n", operation == AVRCP_VOLUME_UP ? "up" : "down", 3 * i);
    return 1;
}

/* The sink's own volume, 0 to 127, on the controller task. */
static void sink_volume(void *context, uint32_t volume)
{
    if (!g.absolute) {
        uint32 want = (g.gain * 127 + 0x8000) >> 16;

        logf("headphones keep the volume (absolute volume)\n");
        g.absolute = 1;
        logf("headphones volume %lu/127\n", volume);
        if (want != volume)
            g.sink_request = want;  /* they start at the device volume */
        return;
    }
    g.gain = (volume * 0x10000 + 63) / 127;
    logf("headphones volume %lu/127\n", volume);
}

/* One stream to the saved route, at rate. Returns when it ends: 1 if it
   ran, 0 if it never started. */
static int play_once(uint32 rate)
{
    struct MsgPort *port;
    struct IORequest *io = NULL;
    struct Bluetooth2IFace *bt;
    struct Bluetooth2AudioIFace *audio, *audio2;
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
    /* version 2 takes the volume buttons; an older bt2 has only 1 */
    audio2 = (struct Bluetooth2AudioIFace *)IExec->GetInterface((struct Library *)io->io_Device,
        BLUETOOTH2_AUDIO_INTERFACE, BLUETOOTH2_AUDIO_POLLED_VERSION, NULL);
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
        g.linger = linger * rate;
        g.idle = 0;
        g.sent = 0;
        g.restart = 0;
        IExec->ReleaseSemaphore(&g.lock);
        memset(&error, 0, sizeof(error));
        logf("connecting to %02lx:%02lx:%02lx:%02lx:%02lx:%02lx at %lu Hz, linger %lu s\n",
            (uint32)out.Peer[0], (uint32)out.Peer[1], (uint32)out.Peer[2], (uint32)out.Peer[3],
            (uint32)out.Peer[4], (uint32)out.Peer[5], rate, linger);
        if (audio2) {
            audio2->SetButtonHandler(button, NULL);
            audio2->SetVolumeHandler(sink_volume, NULL);
            IExec->ObtainSemaphore(&g.lock);
            g.audio2 = audio2;
            g.sink_request = -1;
            IExec->ReleaseSemaphore(&g.lock);
        }
        result = audio->PlayController(out.Local, &g.route, &error);
        if (audio2) {
            IExec->ObtainSemaphore(&g.lock);
            g.audio2 = NULL;
            IExec->ReleaseSemaphore(&g.lock);
            audio2->SetVolumeHandler(NULL, NULL);
            audio2->SetButtonHandler(NULL, NULL);
        }
        g.absolute = 0;         /* scaled here again until a sink reports */
        logf("stream %s: result %ld, HCI %04lx status %02lx, transport %ld, AVDTP %02lx/%02lx, %lu frames sent\n",
            g.restart ? "ended for a new rate" : g.streaming ? "ended" : "did not start",
            (int32)result, (uint32)error.Opcode, (uint32)error.Status, error.TransportError,
            (uint32)g.route.PCM.Audio.Signal, (uint32)g.route.PCM.Audio.Status, g.sent);
        IExec->ObtainSemaphore(&g.lock);
        ran = g.streaming;
        g.streaming = 0;
        IExec->ReleaseSemaphore(&g.lock);
    }
    if (audio2)
        IExec->DropInterface((struct Interface *)audio2);
    if (audio)
        IExec->DropInterface((struct Interface *)audio);
    if (bt)
        IExec->DropInterface((struct Interface *)bt);
    IExec->CloseDevice(io);
    IExec->FreeSysObject(ASOT_IOREQUEST, io);
    IExec->FreeSysObject(ASOT_PORT, port);
    return ran;
}

/* Start and stop the clock task. Called with g.lock held; stop_clock()
   lets go of it while it waits. */
static void start_clock(void)
{
    g.clock_quit = 0;
    g.clock = IDOS->CreateNewProcTags(
        NP_Entry, (APTR)clock_task,
        NP_Name, "btaudio.audio clock",
        NP_Priority, 21,
        NP_Child, FALSE,
        NP_Input, ZERO,
        NP_Output, ZERO,
        NP_CloseInput, FALSE,
        NP_CloseOutput, FALSE,
        TAG_DONE);
}

static void stop_clock(void)
{
    if (g.clock) {
        g.clock_quit = 1;
        IExec->ReleaseSemaphore(&g.lock);
        IExec->Wait(SIGBREAKF_CTRL_F);
        IExec->ObtainSemaphore(&g.lock);
    }
}

/* Runs while anybody plays or the stream lingers. It keeps the library
   open, so its code stays loaded. */
static void worker(void)
{
    uint32 rate, frames;

    IExec->SetSignal(0, SIGBREAKF_CTRL_F);
    frames = RING_S * 48000;
    g.ring = IExec->AllocVecTags(frames * 4, AVT_Type, MEMF_SHARED, TAG_DONE);
    IExec->ObtainSemaphore(&g.lock);
    g.ring_size = g.ring ? frames : 0;
    g.ring_head = g.ring_len = 0;
    g.streaming = 0;
    g.rate = 0;
    start_clock();
    IExec->ReleaseSemaphore(&g.lock);
    if (!g.ring || !g.clock)
        logf("no %s: AHI waits while connecting\n", g.clock ? "buffer" : "clock task");

    for (;;) {
        IExec->ObtainSemaphore(&g.lock);
        if (!g.count && !g.ring_len) {
            stop_clock();
            if (!g.count)
                break;
            start_clock();      /* somebody started while it stopped */
        }
        rate = g.count ? g.clients[0]->rate : g.rate;
        if (rate != g.rate)
            g.ring_head = g.ring_len = 0;   /* mixed at the old rate */
        g.rate = rate;
        IExec->ReleaseSemaphore(&g.lock);

        /* after a stream that ran (lingered out, a new rate, or the peer
           went away) try again at once; after a failed connect, drop what
           was buffered for it, and wait */
        if (!play_once(rate)) {
            IExec->ObtainSemaphore(&g.lock);
            if (g.ring_len)
                logf("dropped %lu buffered frames\n", g.ring_len);
            g.ring_head = g.ring_len = 0;
            IExec->ReleaseSemaphore(&g.lock);
            wait_retry(RETRY_S);
        }
    }
    /* still holding g.lock */
    if (g.ring)
        IExec->FreeVec(g.ring);
    g.ring = NULL;
    g.ring_size = g.ring_head = g.ring_len = 0;
    g.worker = NULL;
    g.base->lib_OpenCnt--;
    IExec->ReleaseSemaphore(&g.lock);
    logf("link closed\n");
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
    case AHIDB_MinOutputVolume: return 0;
    case AHIDB_MaxOutputVolume: return 0x10000;
    case AHIDB_Inputs:          return 0;
    case AHIDB_Outputs:         return 1;
    case AHIDB_Output:          return (LONG)"Bluetooth";
    }
    return def;
}

static LONG _HardwareControl(struct AHIsubIFace *Self, ULONG attr, LONG arg, struct AHIAudioCtrlDrv *ac)
{
    switch (attr) {
    case AHIC_OutputVolume: {
        /* AHI may call this where nothing may wait: only store values */
        /* a unit's volume as a program opens it: the device volume comes
           from AHI's prefs instead (the clock task) */
        return TRUE;
    }
    case AHIC_OutputVolume_Query:
        return g.muted ? 0 : (LONG)g.gain;
    }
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
    g.gain = 0x10000;
    g.sink_request = -1;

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
