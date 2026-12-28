/* mmu.h - ARMv8.0 EL1 4KB-granule software page walk (no TLB) */
#ifndef OP2_MMU_H
#define OP2_MMU_H

#include <stdint.h>

/* Translate VA -> PA using the given EL1 translation regime.
 * Returns 0 on success (*pa_out set), -1 on translation fault
 * (*level_out set to the faulting level shift, or -1 if undetermined). */
int mmu_translate(uint64_t va, uint64_t ttbr0, uint64_t ttbr1, uint64_t tcr,
                  uint64_t *pa_out, int *level_out);

/* Enable descriptor-level tracing (the CLI --trace-mmu option). */
extern int g_mmu_trace;

#endif
