/* cpu.h - single-core ARMv8.0-A (EL1) interpreter state */
#ifndef OP2_CPU_H
#define OP2_CPU_H

#include <stdint.h>

struct sysreg_ent {
    uint32_t key;       /* encoding with Rt and bit21 masked out */
    uint64_t val;
};

typedef struct cpu {
    uint64_t x[31];         /* x0..x30 */
    uint64_t sp[2];         /* sp[0] = SP0, sp[1] = SP_EL1 */
    int      sp_sel;        /* SPSel: 0 -> SP0, 1 -> SP_EL1 */
    uint64_t pc;
    uint64_t v[32][2];      /* SIMD/FP registers, [n][0] = low 64 bits */

    uint64_t nzcv;          /* flags at PSTATE bits 31..28 */
    uint64_t daif;          /* mask bits at PSTATE 9..6 (D=9,A=8,I=7,F=6) */

    /* EL1 system registers */
    uint64_t sctlr_el1, tcr_el1, ttbr0_el1, ttbr1_el1, mair_el1, vbar_el1;
    uint64_t cpacr_el1, spsr_el1, elr_el1, esr_el1, far_el1;
    uint64_t tpidr_el1, tpidr_el0, tpidrro_el0;
    uint64_t par_el1, dczid_el0;

    /* generic backing store for all other system registers */
    struct sysreg_ent sysregs[512];
    int nsysregs;

    /* exclusive monitor (single CPU) */
    int      ex_valid;
    uint64_t ex_addr;

    /* stats / debug */
    uint64_t insns;
    uint64_t pc_ring[64];
    int      pc_ring_idx;
    int      halted;
    int      mmu_announced;
} cpu_t;

/* ticks per instruction (CLI) */
extern uint64_t g_ticks_per_insn;

void cpu_init(cpu_t *c, uint64_t entry_pa, uint64_t ba_pa);
void cpu_step(cpu_t *c);

/* Exception entry helpers (also used by selftest) */
void cpu_take_sync(cpu_t *c, uint32_t ec, uint32_t iss, uint64_t far, uint64_t elr);
void cpu_take_irq(cpu_t *c);

/* VA -> PA helpers with fault -> synchronous exception */
uint64_t cpu_ld_va(cpu_t *c, uint64_t va, int size, int *fault);
void     cpu_st_va(cpu_t *c, uint64_t va, int size, uint64_t val, int *fault);
uint32_t cpu_fetch_va(cpu_t *c, uint64_t va, int *fault, int *level);

/* register access helpers (31 = SP or XZR depending on sp_ok) */
uint64_t cpu_get_reg(cpu_t *c, int r, int sp_ok);
void     cpu_set_reg(cpu_t *c, int r, uint64_t val, int sp_ok);
uint64_t cpu_get_sp(cpu_t *c);
void     cpu_set_sp(cpu_t *c, uint64_t v);

/* decodeBitMasks (also used by selftest) */
int cpu_decode_bit_masks(int width, uint64_t N, uint64_t imms, uint64_t immr,
                         uint64_t *imm_out, int *carry_out);

/* condition evaluation (also used by selftest) */
int cpu_cond_holds(cpu_t *c, int cond);

#endif
