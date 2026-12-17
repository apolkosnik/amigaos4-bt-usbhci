/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * loadkmod - load a Kickstart module (.kmod) after boot and start its
 * residents, for trying a module without changing the Kicklayout.
 *
 *   loadkmod FILE/A,COLDONLY/S,DRY/S
 *
 * The file is loaded with LoadSeg and stays in memory. Every Resident
 * structure in its loaded sections (match word 0x4AFC, match tag pointing
 * to itself) is started with InitResident, RTF_COLDSTART and RTF_SINGLETASK
 * ones first, then RTF_AFTERDOS ones, each group by priority. COLDONLY
 * skips the after-DOS residents; DRY only lists what was found.
 * A module whose first resident's name is already a device or library
 * in the system is not started again.
 */
#include <exec/exec.h>
#include <exec/resident.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <libraries/elf.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/elf.h>

static const char vers[] __attribute__((used)) = "$VER: loadkmod 0.1 (17.12.2026)";

#define MAX_RES 16

struct ExecIFace *IExec;
struct DOSIFace *IDOS;
struct ElfIFace *IElf;

static BOOL in_system(struct ExecBase *sb, CONST_STRPTR name)
{
    BOOL f;
    if (!name) return FALSE;
    IExec->Forbid();
    f = IExec->FindName(&sb->DeviceList, name) || IExec->FindName(&sb->LibList, name) || IExec->FindResident(name);
    IExec->Permit();
    return f;
}

static int group(const struct Resident *r)
{
    return (r->rt_Flags & RTF_AFTERDOS) ? 1 : 0;
}

int32 _start(STRPTR args, int32 len, struct ExecBase *sysbase)
{
    struct Library *dosbase = NULL, *elfbase = NULL;
    struct Resident *res[MAX_RES];
    int32 opts[3] = { 0, 0, 0 };
    struct RDArgs *rda = NULL;
    BPTR seg = 0;
    Elf32_Handle eh = NULL;
    uint32 nres = 0, i, j, s;
    int32 rc = RETURN_FAIL;
    (void)args; (void)len;

    IExec = (struct ExecIFace *)sysbase->MainInterface;
    if (!(dosbase = IExec->OpenLibrary("dos.library", 50))) return RETURN_FAIL;
    if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(dosbase, "main", 1, NULL))) goto out;
    if (!(elfbase = IExec->OpenLibrary("elf.library", 50))) goto out;
    if (!(IElf = (struct ElfIFace *)IExec->GetInterface(elfbase, "main", 1, NULL))) goto out;
    if (!(rda = IDOS->ReadArgs("FILE/A,COLDONLY/S,DRY/S", opts, NULL))) { IDOS->PrintFault(IDOS->IoErr(), "loadkmod"); goto out; }

    if (!(seg = IDOS->LoadSeg((STRPTR)opts[0]))) { IDOS->PrintFault(IDOS->IoErr(), (STRPTR)opts[0]); goto out; }
    if (!IDOS->GetSegListInfoTags(seg, GSLI_ElfHandle, &eh, TAG_DONE) || !eh)
    { IDOS->Printf("%s: not an ELF module\n", (STRPTR)opts[0]); goto out; }

    /* scan every loaded section for Resident structures */
    for (s = 1; s < 512 && nres < MAX_RES; s++)
    {
        Elf32_Shdr *sh = IElf->GetSectionHeaderTags(eh, GST_SectionIndex, s, TAG_DONE);
        uint8 *p;
        if (!sh) break;
        if (!(sh->sh_flags & SWF_ALLOC) || sh->sh_type == SHT_NOBITS || sh->sh_size < sizeof(struct Resident)) continue;
        if (!(p = IElf->GetSectionTags(eh, GST_SectionIndex, s, TAG_DONE))) continue;
        for (i = 0; i + sizeof(struct Resident) <= sh->sh_size && nres < MAX_RES; i += 2)
        {
            struct Resident *r = (struct Resident *)(p + i);
            if (r->rt_MatchWord == RTC_MATCHWORD && r->rt_MatchTag == r)
                res[nres++] = r;
        }
    }
    if (!nres) { IDOS->Printf("%s: no resident found\n", (STRPTR)opts[0]); goto out; }

    /* cold-start group first, then after-DOS; inside a group higher priority first */
    for (i = 0; i < nres; i++)
        for (j = i + 1; j < nres; j++)
            if (group(res[j]) < group(res[i]) || (group(res[j]) == group(res[i]) && res[j]->rt_Pri > res[i]->rt_Pri))
            { struct Resident *t = res[i]; res[i] = res[j]; res[j] = t; }

    for (i = 0; i < nres; i++)
        IDOS->Printf("resident %ld: \"%s\" version %ld pri %ld flags %02lx%s\n", i, res[i]->rt_Name ? res[i]->rt_Name : (STRPTR)"?",
                     (int32)res[i]->rt_Version, (int32)res[i]->rt_Pri, (uint32)res[i]->rt_Flags,
                     in_system(sysbase, res[i]->rt_Name) ? " (already in the system)" : "");
    if (opts[2]) { rc = RETURN_OK; goto out; }
    if (in_system(sysbase, res[0]->rt_Name))
    { IDOS->Printf("already loaded, nothing done\n"); rc = RETURN_WARN; goto out; }

    for (i = 0; i < nres; i++)
    {
        APTR r;
        if (opts[1] && group(res[i])) continue;
        r = IExec->InitResident(res[i], seg);
        IDOS->Printf("InitResident \"%s\" -> %08lx\n", res[i]->rt_Name ? res[i]->rt_Name : (STRPTR)"?", (uint32)r);
    }
    seg = 0;                                   /* stays in memory */
    rc = RETURN_OK;

out:
    if (seg) IDOS->UnLoadSeg(seg);
    if (rda) IDOS->FreeArgs(rda);
    if (IElf) IExec->DropInterface((struct Interface *)IElf);
    if (elfbase) IExec->CloseLibrary(elfbase);
    if (IDOS) IExec->DropInterface((struct Interface *)IDOS);
    if (dosbase) IExec->CloseLibrary(dosbase);
    return rc;
}
