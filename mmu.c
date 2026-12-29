/* mmu.c - ARMv8.0 EL1 4KB-granule software page walk, no TLB cache.
 *
 * Every fetch/load/store walks the guest page tables when SCTLR_EL1.M==1,
 * so TLBI/DSB/ISB are safe no-ops and TTBR/TCR/MAIR/SCTLR writes take
 * effect immediately. Page-table descriptor reads use PHYSICAL memory
 * access (mem_ram_read) to avoid recursive translation.
 */
#include <stdint.h>
#include <stdio.h>
#include "mmu.h"
#include "mem.h"

int g_mmu_trace = 0;

#define DESC_MASK   0x0000FFFFFFFFF000ULL   /* table/page base mask */
#define DESC_TYPE   0x3ULL

static uint64_t block_mask(int s)
{
    return DESC_MASK & ~((1ULL << s) - 1);
}

int mmu_translate(uint64_t va, uint64_t ttbr0, uint64_t ttbr1, uint64_t tcr,
                  uint64_t *pa_out, int *level_out)
{
    int trace = g_mmu_trace ||
        (va & ~0xfffULL) == 0xfffffff1a8d0b000ULL;
    uint32_t t0sz = tcr & 0x3f;
    uint32_t t1sz = (tcr >> 16) & 0x3f;

    /* TTBR1 if the top T1SZ bits of the VA are all 1 */
    uint64_t ttbr;
    uint32_t txsz;
    if (t1sz > 0 && va >= (~0ULL << (64 - t1sz))) {
        ttbr = ttbr1;
        txsz = t1sz;
    } else {
        ttbr = ttbr0;
        txsz = t0sz;
    }

    int bits = 64 - (int)txsz;          /* input-address width, 16..48 */
    if (bits < 16 || bits > 48)
        return -1;

    /* Root level: first (smallest) candidate shift s in {12,21,30,39}
     * with s + 9 >= bits. */
    static const int cand[4] = {12, 21, 30, 39};
    int s = -1;
    for (int i = 0; i < 4; i++) {
        if (cand[i] + 9 >= bits) {
            s = cand[i];
            break;
        }
    }
    if (s < 0)
        return -1;

    uint64_t table = ttbr & DESC_MASK;
    if (trace)
        fprintf(stderr, "[mmu] va=0x%llx ttbr0=0x%llx ttbr1=0x%llx tcr=0x%llx "
                "select=%s txsz=%u bits=%d root_s=%d\n",
                (unsigned long long)va, (unsigned long long)ttbr0,
                (unsigned long long)ttbr1, (unsigned long long)tcr,
                ttbr == ttbr1 ? "TTBR1" : "TTBR0", txsz, bits, s);

    while (s >= 12) {
        int n = bits - s;               /* index bits at this level */
        if (n > 9)
            n = 9;
        if (n < 0)
            n = 0;
        uint64_t index = (va >> s) & ((1ULL << n) - 1);
        uint64_t desc = mem_ram_read(table + index * 8, 8);
        uint32_t type = desc & DESC_TYPE;
        if (trace)
            fprintf(stderr, "[mmu]   level_s=%d table=0x%llx index=0x%llx "
                    "desc_addr=0x%llx desc=0x%llx type=%u\n",
                    s, (unsigned long long)table, (unsigned long long)index,
                    (unsigned long long)(table + index * 8),
                    (unsigned long long)desc, type);

        if (type == 0)                  /* translation fault */
            goto fault;

        if (type == 3) {
            if (s == 12) {
                /* L3: 4KB page */
                *pa_out = (desc & DESC_MASK) | (va & 0xfffULL);
                return 0;
            }
            /* table descriptor: next level */
            table = desc & DESC_MASK;
            s -= 9;
            continue;
        }

        /* type == 1: block descriptor (L1: 1GiB, L2: 2MiB) */
        if (s == 30 || s == 21) {
            *pa_out = (desc & block_mask(s)) | (va & ((1ULL << s) - 1));
            return 0;
        }
        /* L0 block / L3 type-1: unsupported -> fault */
        goto fault;
    }

fault:
    if (level_out)
        *level_out = (39 - s) / 9;      /* architectural level 0..3 */
    return -1;
}
