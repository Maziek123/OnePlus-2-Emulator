/* loader.h - host-side OP2XNU01 payload loader (replicates shim/loader.c) */
#ifndef OP2_LOADER_H
#define OP2_LOADER_H

#include <stdint.h>

struct boot_args {
    uint16_t Revision, Version;
    uint32_t _pad0;
    uint64_t virtBase, physBase, memSize, topOfKernelData;
    struct {
        uint64_t v_baseAddr, v_display, v_rowBytes, v_width, v_height, v_depth;
    } Video;
    uint32_t machineType, _pad1;
    uint64_t deviceTreeP;
    uint32_t deviceTreeLength;
    char CommandLine[608];
    uint32_t _pad2;
    uint64_t bootFlags, memSizeActual;
};

_Static_assert(__builtin_offsetof(struct boot_args, Video) == 40, "Video");
_Static_assert(__builtin_offsetof(struct boot_args, CommandLine) == 108, "CommandLine");
_Static_assert(__builtin_offsetof(struct boot_args, bootFlags) == 720, "bootFlags");
_Static_assert(sizeof(struct boot_args) == 736, "boot_args size");

struct load_result {
    uint64_t entry_pa;
    uint64_t adt_pa;
    uint64_t ba_pa;
    uint64_t top_of_kernel_data;
    uint64_t deviceTreeP_va;
    uint64_t virt_base, phys_base, mem_size;
    uint64_t seg0_pa, seg0_size;
    char     cmdline[608];
    int      nsegs;
};

/* Parse Android boot image + OP2XNU01 payload from boot_img_path and load
 * everything into guest physical memory. Fills *res. Returns 0 on success.
 * If cmdline_override != NULL it replaces the payload cmdline (after the
 * cpus=4 -> cpus=1 rewrite). */
int loader_load(const char *boot_img_path, const char *cmdline_override,
                struct load_result *res);

#endif
