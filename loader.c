/* loader.c - host-side replication of shim/loader.c loader_boot():
 * parses the Android boot image, finds the raw OP2XNU01 payload in the
 * ramdisk section, copies segments/ADT into guest physical memory and
 * builds the xnu-8020 boot_args. No chained fixups are re-applied
 * (mkpayload.py already applied them on the host).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "loader.h"
#include "mem.h"

struct payload_seg {
    uint64_t vmaddr, vmsize, file_off, file_size;
};

static uint32_t rd32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static uint64_t rd64(const uint8_t *p) { uint64_t v; memcpy(&v, p, 8); return v; }

/* Force "cpus=4" -> "cpus=1" (we emulate one CPU core). */
static void rewrite_cmdline(char *cl)
{
    char *p = strstr(cl, "cpus=4");
    if (p)
        p[5] = '1';                 /* '4' is at offset 5 in "cpus=4" */
}

int loader_load(const char *boot_img_path, const char *cmdline_override,
                struct load_result *res)
{
    FILE *f = fopen(boot_img_path, "rb");
    if (!f) {
        fprintf(stderr, "loader: cannot open %s\n", boot_img_path);
        return -1;
    }
    uint8_t hdr[0x1000];
    if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr)) {
        fprintf(stderr, "loader: short read on boot image header\n");
        fclose(f);
        return -1;
    }
    if (memcmp(hdr, "ANDROID!", 8) != 0) {
        fprintf(stderr, "loader: not an Android boot image\n");
        fclose(f);
        return -1;
    }
    uint32_t kernel_size = rd32(hdr + 8);
    uint32_t ramdisk_size = rd32(hdr + 0x10);
    uint32_t page_size = rd32(hdr + 0x24);
    if (page_size == 0)
        page_size = 0x1000;
    uint64_t rd_off = (uint64_t)page_size +
                      (((uint64_t)kernel_size + page_size - 1) / page_size) * page_size;
    fprintf(stderr, "[loader] boot image: kernel_size=0x%x ramdisk_size=0x%x "
            "page=0x%x ramdisk@0x%llx\n",
            kernel_size, ramdisk_size, page_size, (unsigned long long)rd_off);

    if (fseek(f, (long)rd_off, SEEK_SET) != 0 ||
        fread(hdr, 1, 0x2a8 + 32 * 64, f) != 0x2a8 + 32 * 64) {
        /* header + segment table may be short; read what we need below */
        fprintf(stderr, "loader: cannot read payload header\n");
        fclose(f);
        return -1;
    }
    const uint8_t *ph = hdr;
    if (memcmp(ph, "OP2XNU01", 8) != 0) {
        fprintf(stderr, "loader: payload magic mismatch: '%.8s'\n", ph);
        fclose(f);
        return -1;
    }
    uint32_t version = rd32(ph + 8);
    uint32_t nsegs = rd32(ph + 12);
    if (version != 1 || nsegs > 64) {
        fprintf(stderr, "loader: bad payload version=%u nsegs=%u\n", version, nsegs);
        fclose(f);
        return -1;
    }
    uint64_t virt_base  = rd64(ph + 0x10);
    uint64_t entry_va   = rd64(ph + 0x18);
    uint64_t adt_off    = rd64(ph + 0x20);
    uint64_t adt_size   = rd64(ph + 0x28);
    uint64_t kernel_end = rd64(ph + 0x30);
    uint64_t phys_base  = rd64(ph + 0x38);
    uint64_t mem_size   = rd64(ph + 0x40);
    char cmdline[608];
    memcpy(cmdline, ph + 0x48, 608);
    cmdline[607] = 0;

    struct payload_seg segs[64];
    for (uint32_t i = 0; i < nsegs; i++) {
        const uint8_t *s = ph + 0x2a8 + i * 32;
        segs[i].vmaddr   = rd64(s + 0);
        segs[i].vmsize   = rd64(s + 8);
        segs[i].file_off = rd64(s + 16);
        segs[i].file_size= rd64(s + 24);
    }

    uint64_t diff = phys_base - virt_base;   /* wraparound intended */

    fprintf(stderr, "[loader] OP2XNU01 v%u nsegs=%u\n"
            "  virt_base=0x%llx phys_base=0x%llx mem_size=0x%llx\n"
            "  entry_va=0x%llx kernel_end=0x%llx adt_off=0x%llx adt_size=0x%llx\n"
            "  diff=0x%llx\n",
            version, nsegs,
            (unsigned long long)virt_base, (unsigned long long)phys_base,
            (unsigned long long)mem_size,
            (unsigned long long)entry_va, (unsigned long long)kernel_end,
            (unsigned long long)adt_off, (unsigned long long)adt_size,
            (unsigned long long)diff);

    /* 1. Copy segments */
    for (uint32_t i = 0; i < nsegs; i++) {
        uint64_t dst_pa = segs[i].vmaddr + diff;
        uint8_t *buf = malloc(segs[i].file_size ? segs[i].file_size : 1);
        if (!buf) { fclose(f); return -1; }
        if (fseek(f, (long)(rd_off + segs[i].file_off), SEEK_SET) != 0 ||
            fread(buf, 1, segs[i].file_size, f) != segs[i].file_size) {
            fprintf(stderr, "loader: short read on segment %u\n", i);
            free(buf); fclose(f); return -1;
        }
        mem_ram_copy_in(dst_pa, buf, segs[i].file_size);
        free(buf);
        if (segs[i].vmsize > segs[i].file_size) {
            uint64_t padded = (segs[i].file_size + 7) & ~7ULL;
            if (segs[i].vmsize > padded)
                mem_ram_zero(dst_pa + padded, segs[i].vmsize - padded);
        }
        fprintf(stderr, "  [loader] seg %u: dst_pa=0x%llx file_size=0x%llx vmsize=0x%llx\n",
                i, (unsigned long long)dst_pa,
                (unsigned long long)segs[i].file_size,
                (unsigned long long)segs[i].vmsize);
    }

    /* 2. ADT */
    uint64_t adt_pa = kernel_end + diff;
    uint8_t *adb = malloc(adt_size ? adt_size : 1);
    if (!adb) { fclose(f); return -1; }
    if (fseek(f, (long)(rd_off + adt_off), SEEK_SET) != 0 ||
        fread(adb, 1, adt_size, f) != adt_size) {
        fprintf(stderr, "loader: short read on ADT\n");
        free(adb); fclose(f); return -1;
    }
    mem_ram_copy_in(adt_pa, adb, adt_size);
    free(adb);
    fprintf(stderr, "  [loader] ADT at PA 0x%llx (%llu bytes)\n",
            (unsigned long long)adt_pa, (unsigned long long)adt_size);

    /* 3. boot_args */
    uint64_t ba_pa = (adt_pa + adt_size + 0xfff) & ~0xfffULL;
    mem_ram_zero(ba_pa, 0x1000);
    struct boot_args ba;
    memset(&ba, 0, sizeof(ba));
    ba.Revision = 2;
    ba.Version = 2;
    ba.virtBase = virt_base;
    ba.physBase = phys_base;
    ba.memSize = mem_size;
    ba.topOfKernelData = ba_pa + 0x1000;
    /* all six Video fields = 0 -> serial mode */
    ba.machineType = 0;
    ba.deviceTreeP = adt_pa - diff;      /* VA when MMU is on */
    ba.deviceTreeLength = (uint32_t)adt_size;
    if (cmdline_override) {
        strncpy(ba.CommandLine, cmdline_override, 607);
    } else {
        rewrite_cmdline(cmdline);
        strncpy(ba.CommandLine, cmdline, 607);
    }
    ba.CommandLine[607] = 0;
    ba.bootFlags = 0;
    ba.memSizeActual = mem_size;
    mem_ram_copy_in(ba_pa, &ba, sizeof(ba));

    uint64_t entry_pa = entry_va + diff;

    fprintf(stderr, "  [loader] boot_args at PA 0x%llx, topOfKernelData=0x%llx\n"
            "  entry_pa=0x%llx deviceTreeP(VA)=0x%llx\n"
            "  cmdline: %s\n",
            (unsigned long long)ba_pa,
            (unsigned long long)ba.topOfKernelData,
            (unsigned long long)entry_pa,
            (unsigned long long)ba.deviceTreeP,
            ba.CommandLine);

    res->entry_pa = entry_pa;
    res->adt_pa = adt_pa;
    res->ba_pa = ba_pa;
    res->top_of_kernel_data = ba.topOfKernelData;
    res->deviceTreeP_va = ba.deviceTreeP;
    res->virt_base = virt_base;
    res->phys_base = phys_base;
    res->mem_size = mem_size;
    res->seg0_pa = segs[0].vmaddr + diff;
    res->seg0_size = segs[0].file_size;
    strncpy(res->cmdline, ba.CommandLine, 607);
    res->cmdline[607] = 0;
    res->nsegs = (int)nsegs;

    fclose(f);
    return 0;
}
