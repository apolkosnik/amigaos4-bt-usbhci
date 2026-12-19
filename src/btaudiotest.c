/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * btaudiotest - play a tone through btaudio.audio, chosen by its audio mode
 * ID, without changing the AHI preferences.
 *
 *   btaudiotest [SECONDS=n] [FREQ=hz] [MODE=id]
 *
 * Plays a FREQ Hz sine (default 440) for SECONDS seconds (default 5) in
 * the mode MODE (default 0x00F50001, "Bluetooth:16 bit stereo++"). Allow
 * a few seconds at the start: bt2 connects to the headphones first.
 */
#include <exec/exec.h>
#include <dos/dos.h>
#include <devices/ahi.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/ahi.h>

#define MIXRATE   44100
#define TONE_LEN  44100         /* one second of samples, an exact number of cycles at whole Hz */

static const char vers[] __attribute__((used)) = "$VER: btaudiotest 1.0 (18.12.2026)";

/* a sine-like wave of a phase in 1/65536 turns, by parabolas, at half scale */
static int16 sine(uint32 phase)
{
    int32 x = (int32)(phase & 0xffff) - 0x8000;    /* -pi..pi as -32768..32767 */
    return (int16)((x * (0x8000 - (x < 0 ? -x : x))) >> 14);
}

int main(void)
{
    struct RDArgs *rd;
    int32 args[3] = { 0, 0, 0 };
    uint32 seconds = 5, freq = 440, mode = 0x00F50001;
    struct MsgPort *port = NULL;
    struct AHIRequest *req = NULL;
    struct AHIIFace *IAHI = NULL;
    struct AHIAudioCtrl *ac = NULL;
    struct AHISampleInfo si;
    int16 *tone = NULL;
    int rc = RETURN_FAIL;
    uint32 i;

    rd = IDOS->ReadArgs("SECONDS/K/N,FREQ/K/N,MODE/K", args, NULL);
    if (!rd) {
        IDOS->PrintFault(IDOS->IoErr(), "btaudiotest");
        return RETURN_FAIL;
    }
    if (args[0])
        seconds = *(int32 *)args[0];
    if (args[1])
        freq = *(int32 *)args[1];
    if (args[2])
        IDOS->HexToLong((STRPTR)args[2], &mode);
    IDOS->FreeArgs(rd);
    if (!freq || freq > 20000)
        freq = 440;

    tone = IExec->AllocVecTags(TONE_LEN * 2, AVT_Type, MEMF_SHARED, TAG_DONE);
    port = IExec->AllocSysObjectTags(ASOT_PORT, TAG_DONE);
    if (port)
        req = IExec->AllocSysObjectTags(ASOT_IOREQUEST, ASOIOR_Size, sizeof(struct AHIRequest),
                                        ASOIOR_ReplyPort, port, TAG_DONE);
    if (!tone || !req) {
        IDOS->Printf("btaudiotest: out of memory\n");
        goto out;
    }
    for (i = 0; i < TONE_LEN; i++)
        tone[i] = sine((uint32)(((uint64)i * freq << 16) / MIXRATE));

    req->ahir_Version = 4;
    if (IExec->OpenDevice(AHINAME, AHI_NO_UNIT, (struct IORequest *)req, 0)) {
        IDOS->Printf("btaudiotest: cannot open ahi.device\n");
        req->ahir_Std.io_Device = NULL;
        goto out;
    }
    IAHI = (struct AHIIFace *)IExec->GetInterface((struct Library *)req->ahir_Std.io_Device, "main", 1, NULL);
    if (!IAHI)
        goto out;

    ac = IAHI->AHI_AllocAudio(AHIA_AudioID, mode, AHIA_MixFreq, MIXRATE,
                              AHIA_Channels, 1, AHIA_Sounds, 1, TAG_DONE);
    if (!ac) {
        IDOS->Printf("btaudiotest: no audio mode %08lx (is DEVS:AudioModes/BLUETOOTH there?)\n", mode);
        goto out;
    }
    si.ahisi_Type = AHIST_M16S;
    si.ahisi_Address = tone;
    si.ahisi_Length = TONE_LEN;
    if (IAHI->AHI_LoadSound(0, AHIST_SAMPLE, &si, ac) != AHIE_OK) {
        IDOS->Printf("btaudiotest: AHI_LoadSound failed\n");
        goto out;
    }
    if (IAHI->AHI_ControlAudio(ac, AHIC_Play, TRUE, TAG_DONE) != AHIE_OK) {
        IDOS->Printf("btaudiotest: AHI_ControlAudio failed\n");
        goto out;
    }
    IAHI->AHI_Play(ac, AHIP_BeginChannel, 0, AHIP_Freq, MIXRATE, AHIP_Vol, 0x10000, AHIP_Pan, 0x8000,
                   AHIP_Sound, 0, AHIP_EndChannel, 0, TAG_DONE);
    IDOS->Printf("btaudiotest: %lu Hz for %lu s in mode %08lx\n", freq, seconds, mode);
    IDOS->Delay(seconds * 50);
    IAHI->AHI_ControlAudio(ac, AHIC_Play, FALSE, TAG_DONE);
    rc = RETURN_OK;

out:
    if (ac)
        IAHI->AHI_FreeAudio(ac);
    if (IAHI)
        IExec->DropInterface((struct Interface *)IAHI);
    if (req && req->ahir_Std.io_Device)
        IExec->CloseDevice((struct IORequest *)req);
    if (req)
        IExec->FreeSysObject(ASOT_IOREQUEST, req);
    if (port)
        IExec->FreeSysObject(ASOT_PORT, port);
    if (tone)
        IExec->FreeVec(tone);
    return rc;
}
