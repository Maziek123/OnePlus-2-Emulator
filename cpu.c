/* cpu.c - single-core ARMv8.0-A EL1 interpreter.
 *
 * Golden rule: never silently treat an unknown instruction as NOP.
 * Unrecognized opcode => dump PC, opcode, registers and halt nonzero.
 * Only explicitly whitelisted sysops (NOP/YIELD/WFE/DSB/DMB/ISB, most
 * DC/IC/TLBI, WFI) are no-ops.
 *
 * All encodings in this decoder were verified against the offline
 * clang arm64 assembler; do not "fix" them from memory.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "cpu.h"
#include "mem.h"
#include "mmu.h"
#include "gic.h"
#include "timer.h"

uint64_t g_ticks_per_insn = 1;
uint64_t g_current_pc = 0;          /* for MMIO logging in mem.c */

#define SCTLR_RES1      0x0000000030d00800ULL

/* ---- helpers defined at the bottom of this file ---- */
uint64_t shift_reg(uint64_t v, int type, int amount, int width, uint64_t *carry);
uint64_t extend_reg(uint64_t v, int option, int width);
int      ctz64(uint64_t v);
static uint64_t fp_raw(cpu_t *c, int r, int t);
static double   fp_val(cpu_t *c, int r, int t);
static void     fp_store(cpu_t *c, int r, int t, double v);
static uint64_t fp_imm_bits(uint32_t imm8, int t);
static uint64_t fp_to_int(double v, int rmode, int unsign, int is64);
static void     fp_set_nzcv(cpu_t *c, int n, int z, int cc, int v);
static void     fp_compare(cpu_t *c, double a, double b);
static void do_load_store(cpu_t *c, uint32_t insn, uint64_t pc);
static void do_pair(cpu_t *c, uint32_t insn, uint64_t pc);
static void do_exclusive(cpu_t *c, uint32_t insn, uint64_t pc);

static inline uint64_t wid_mask(int width) { return width == 64 ? ~0ULL : 0xFFFFFFFFULL; }

static int64_t sext(uint64_t v, int bits)
{
    uint64_t m = 1ULL << (bits - 1);
    v &= (bits >= 64) ? ~0ULL : ((1ULL << bits) - 1);
    return (int64_t)((v ^ m) - m);
}

/* ------------------------------------------------------------------ */
/* register access                                                     */
/* ------------------------------------------------------------------ */

uint64_t cpu_get_sp(cpu_t *c) { return c->sp[c->sp_sel ? 1 : 0]; }
void cpu_set_sp(cpu_t *c, uint64_t v) {
    uint64_t old = cpu_get_sp(c);
    int old_in_stack_range = old >= 0xfffffff007ec0000ULL &&
                             old < 0xfffffff007f10000ULL;
    int new_in_stack_range = v >= 0xfffffff007ec0000ULL &&
                             v < 0xfffffff007f10000ULL;
    uint64_t sp_delta = old > v ? old - v : v - old;
    if (new_in_stack_range && (sp_delta > 0x1000ULL ||
                              !old_in_stack_range)) {
        static int sp_transition_count = 0;
        if (sp_transition_count++ < 100)
            fprintf(stderr, "[sp-transition] insn=%llu pc=%llx sel=%d old=%llx new=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)g_current_pc,
                    c->sp_sel, (unsigned long long)old, (unsigned long long)v);
    }
    c->sp[c->sp_sel ? 1 : 0] = v;
}

uint64_t cpu_get_reg(cpu_t *c, int r, int sp_ok)
{
    if (r == 31)
        return sp_ok ? cpu_get_sp(c) : 0;
    return c->x[r];
}

void cpu_set_reg(cpu_t *c, int r, uint64_t val, int sp_ok)
{
    if (r == 31) {
        if (sp_ok)
            cpu_set_sp(c, val);
        return;                     /* XZR: discard */
    }
    c->x[r] = val;
}

/* ------------------------------------------------------------------ */
/* flags                                                               */
/* ------------------------------------------------------------------ */

static void set_nz(cpu_t *c, uint64_t r, int width)
{
    r &= wid_mask(width);
    c->nzcv &= 0x3FFFFFFFULL;               /* clear N,Z only (keep C,V) */
    if (r == 0) c->nzcv |= 0x40000000ULL;   /* Z */
    if ((width == 64 && (r & 0x8000000000000000ULL)) ||
        (width == 32 && (r & 0x80000000ULL)))
        c->nzcv |= 0x80000000ULL;           /* N */
}

static void set_nzc_cv_add(cpu_t *c, uint64_t a, uint64_t b, uint64_t cin,
                           uint64_t r, int width)
{
    unsigned __int128 t = (unsigned __int128)(a & wid_mask(width)) +
                          (b & wid_mask(width)) + cin;
    int carry = (int)((t >> width) & 1);
    uint64_t sign = (width == 64) ? 0x8000000000000000ULL : 0x80000000ULL;
    int v = (int)((~(a ^ b) & (a ^ r) & sign) != 0);
    c->nzcv &= 0x0FFFFFFFULL;
    if (carry) c->nzcv |= 0x20000000ULL;                /* C */
    if (v)     c->nzcv |= 0x10000000ULL;                /* V */
    set_nz(c, r, width);
}

static void set_nzc_cv_sub(cpu_t *c, uint64_t a, uint64_t b, uint64_t bin,
                           uint64_t r, int width)
{
    int borrow = ((unsigned __int128)(b & wid_mask(width)) + bin) >
                 (a & wid_mask(width));
    uint64_t sign = (width == 64) ? 0x8000000000000000ULL : 0x80000000ULL;
    int v = (int)(((a ^ b) & (a ^ r) & sign) != 0);
    c->nzcv &= 0x0FFFFFFFULL;
    if (!borrow) c->nzcv |= 0x20000000ULL;              /* C = NOT borrow */
    if (v)       c->nzcv |= 0x10000000ULL;              /* V */
    set_nz(c, r, width);
}

static uint64_t plain_add(uint64_t a, uint64_t b, uint64_t cin, int width)
{ return (a + b + cin) & wid_mask(width); }
static uint64_t plain_sub(uint64_t a, uint64_t b, uint64_t bin, int width)
{ return (a - b - bin) & wid_mask(width); }

/* ------------------------------------------------------------------ */
/* conditions                                                          */
/* ------------------------------------------------------------------ */

int cpu_cond_holds(cpu_t *c, int cond)
{
    int N = (c->nzcv >> 31) & 1, Z = (c->nzcv >> 30) & 1;
    int C = (c->nzcv >> 29) & 1, V = (c->nzcv >> 28) & 1;
    switch (cond & 0xf) {
    case 0: return Z;
    case 1: return !Z;
    case 2: return C;
    case 3: return !C;
    case 4: return N;
    case 5: return !N;
    case 6: return V;
    case 7: return !V;
    case 8: return C && !Z;
    case 9: return !C || Z;
    case 10: return N == V;
    case 11: return N != V;
    case 12: return !Z && (N == V);
    case 13: return Z || (N != V);
    default: return 1;
    }
}

/* ------------------------------------------------------------------ */
/* decodeBitMasks (verified against assembler: and #0xff, orr #...0000) */
/* ------------------------------------------------------------------ */

int cpu_decode_bit_masks(int width, uint64_t N, uint64_t imms, uint64_t immr,
                         uint64_t *imm_out, int *carry_out)
{
    /* len = HighestSetBit(N : ~imms) -- empirically solved against 13
     * assembler-verified (N,imms,immr,width,value) data points. */
    uint64_t nimms = (N << 6) | (~imms & 0x3f);
    int len = 63;
    while (len > 0 && !((nimms >> len) & 1))
        len--;
    if (len < 1)
        return -1;
    uint64_t levels = (1ULL << len) - 1;
    uint64_t S = imms & levels;
    uint64_t R = immr & levels;
    if (S == levels)
        return -1;                  /* reserved */
    int esize = 1 << len;
    uint64_t elem = (1ULL << (S + 1)) - 1;

    uint64_t val = 0;
    for (int off = 0; off < width; off += esize)
        val |= elem << off;

    if (R) {
        uint64_t emask = (esize == 64) ? ~0ULL : ((1ULL << esize) - 1);
        for (int off = 0; off < width; off += esize) {
            uint64_t e = (val >> off) & emask;
            e = ((e >> R) | (e << (esize - R))) & emask;
            val = (val & ~(emask << off)) | (e << off);
        }
    }
    *imm_out = val & wid_mask(width);
    if (carry_out) {
        if (R == 0)
            *carry_out = (int)((elem >> (esize - 1)) & 1);
        else
            *carry_out = (int)((elem >> (R - 1)) & 1);
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* exceptions                                                          */
/* ------------------------------------------------------------------ */

static uint64_t pstate_value(cpu_t *c)
{
    return (c->nzcv & 0xF0000000ULL) | (c->daif & 0x3C0ULL) | 0x5ULL; /* EL1h */
}

void cpu_take_sync(cpu_t *c, uint32_t ec, uint32_t iss, uint64_t far, uint64_t elr)
{
    int old_sp = c->sp_sel;
    c->elr_el1 = elr;
    c->spsr_el1 = pstate_value(c);
    /* ESR_EL1.IL (bit 25) is set for AArch64 exceptions; XNU's
     * ESR_INSTR_IS_2BYTES panics when it is clear. */
    c->esr_el1 = (1ULL << 25) | ((uint64_t)ec << 26) | (iss & 0x1FFFFFFULL);
    c->far_el1 = far;
    c->daif |= 0x3C0ULL;            /* mask D,A,I,F */
    c->ex_valid = 0;                /* exception entry clears monitor */
    /* SPSel is preserved on exception entry; the vector offset above
     * already encodes the pre-exception SP selection. */
    c->pc = c->vbar_el1 + (old_sp ? 0x200 : 0x000);
    {
        static int sync_log_count = 0;
        if (sync_log_count++ < 20)
            fprintf(stderr, "[sync] elr=%llx far=%llx esr=%llx vector=%llx sp=%llx x18=%llx x0=%llx x8=%llx x9=%llx x30=%llx spsr=%llx\\n",
                    (unsigned long long)elr, (unsigned long long)far,
                    (unsigned long long)c->esr_el1, (unsigned long long)c->pc,
                    (unsigned long long)cpu_get_sp(c), (unsigned long long)c->x[18],
                    (unsigned long long)c->x[0], (unsigned long long)c->x[8],
                    (unsigned long long)c->x[9], (unsigned long long)c->x[30],
                    (unsigned long long)c->spsr_el1);
    }
}

void cpu_take_irq(cpu_t *c)
{
    int old_sp = c->sp_sel;
    c->elr_el1 = c->pc;             /* next instruction to execute */
    c->spsr_el1 = pstate_value(c);
    c->esr_el1 = 0;
    c->daif |= 0x80ULL;             /* mask I */
    c->ex_valid = 0;                /* exception entry clears monitor */
    /* SPSel preserved, as on real exception entry. */
    c->pc = c->vbar_el1 + (old_sp ? 0x280 : 0x080);
}

/* ------------------------------------------------------------------ */
/* VA memory access with translation faults -> sync exception          */
/* ------------------------------------------------------------------ */

static int mmu_on(cpu_t *c) { return (c->sctlr_el1 & 1) != 0; }

static int translate_or_identity(cpu_t *c, uint64_t va, uint64_t *pa, int *level)
{
    if (!mmu_on(c)) {
        *pa = va;
        return 0;
    }
    return mmu_translate(va, c->ttbr0_el1, c->ttbr1_el1, c->tcr_el1, pa, level);
}

uint32_t cpu_fetch_va(cpu_t *c, uint64_t va, int *fault, int *level)
{
    uint64_t pa;
    if (translate_or_identity(c, va, &pa, level) != 0) {
        *fault = 1;
        return 0;
    }
    *fault = 0;
    return (uint32_t)mem_read(pa, 4);
}

uint64_t cpu_ld_va(cpu_t *c, uint64_t va, int size, int *fault)
{
    uint64_t pa;
    int level;
    if (translate_or_identity(c, va, &pa, &level) != 0) {
        *fault = 1;
        int fsc = (level >= 0 && level <= 3) ? 4 + level : 4;
        cpu_take_sync(c, 0x25, fsc, va, c->pc - 4); /* data abort, read */
        return 0;
    }
    *fault = 0;
    if (va == 0xfffffff0082cb600ULL) {
        static int pte_read_count = 0;
        if (pte_read_count++ < 20)
            fprintf(stderr, "[pte-read] va=%llx pa=%llx level=%d size=%d value=%llx\\n",
                    (unsigned long long)va, (unsigned long long)pa, level, size,
                    (unsigned long long)mem_read(pa, size));
    }
    return mem_read(pa, size);
}

void cpu_st_va(cpu_t *c, uint64_t va, int size, uint64_t val, int *fault)
{
    uint64_t pa;
    int level;
    if (translate_or_identity(c, va, &pa, &level) != 0) {
        *fault = 1;
        int fsc = (level >= 0 && level <= 3) ? 4 + level : 4;
        cpu_take_sync(c, 0x25, fsc | (1u << 6), va, c->pc - 4); /* WnR=1 */
        return;
    }
    *fault = 0;
    if (va == 0xfffffff007e12e08ULL) {              /* &sk_sys_obj debug */
        fprintf(stderr, "[syssobj] insn=%llu pc=%llx size=%d val=%llx\n",
                (unsigned long long)c->insns, (unsigned long long)g_current_pc,
                size, (unsigned long long)val);
    }
    if (va >= 0xfffffff007bb45f8ULL && va < 0xfffffff007bb4638ULL &&
        c->insns > 345900000ULL) {
        static int vstore_count = 0;
        if (vstore_count++ < 80)
            fprintf(stderr, "[vstore] insn=%llu pc=%llx va=%llx size=%d val=%llx\n",
                    (unsigned long long)c->insns, (unsigned long long)g_current_pc,
                    (unsigned long long)va, size, (unsigned long long)val);
    }
    if (pa <= 0x110c58f0ULL && pa + size > 0x110c58f0ULL) {
        static int thread_cpu_watch_count = 0;
        if (thread_cpu_watch_count++ < 10) {
            fprintf(stderr, "[thread-cpu-watch] insn=%llu pc=%llx sp=%llx sp0=%llx sp1=%llx sel=%d x25=%llx x26=%llx size=%d val=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)g_current_pc,
                    (unsigned long long)cpu_get_sp(c), (unsigned long long)c->sp[0],
                    (unsigned long long)c->sp[1], c->sp_sel,
                    (unsigned long long)c->x[25], (unsigned long long)c->x[26],
                    size, (unsigned long long)val);
            if (g_current_pc == 0xfffffff0078737f8ULL) {
                int start = (c->pc_ring_idx - 48) & 63;
                for (int k = 0; k < 48; k++)
                    fprintf(stderr, "[thread-pc] %llx\\n",
                            (unsigned long long)c->pc_ring[(start + k) & 63]);
            }
        }
    }
    mem_write(pa, size, val);
    if (pa == 0x114dca30ULL) {              /* PTE slot for wild VA */
        fprintf(stderr, "[pteslot] insn=%llu pc=%llx size=%d val=%llx\n",
                (unsigned long long)c->insns, (unsigned long long)g_current_pc,
                size, (unsigned long long)val);
    }
}

/* ------------------------------------------------------------------ */
/* system registers                                                    */
/* ------------------------------------------------------------------ */

/* keys are normalized: Rt [4:0] masked out, bit21 cleared (MSR form).
 * Derived from assembler-verified MRS encodings. */
#define K_SCTLR   0xd5181000u
#define K_TCR     0xd5182040u
#define K_TTBR0   0xd5182000u
#define K_TTBR1   0xd5182020u
#define K_MAIR    0xd518a200u
#define K_VBAR    0xd518c000u
#define K_CPACR   0xd5181040u
#define K_SPSR    0xd5184000u
#define K_ELR     0xd5184020u
#define K_ESR     0xd5185200u
#define K_FAR     0xd5186000u
#define K_CURRENTEL 0xd5184240u
#define K_DAIF    0xd51b4220u
#define K_NZCV    0xd51b4200u
#define K_SP_EL0  0xd5184100u
#define K_SP_EL1  0xd51c4100u
#define K_SPSEL   0xd5184200u
#define K_TPIDR_EL0 0xd51bd040u
#define K_TPIDR_EL1 0xd518d080u
#define K_TPIDRRO 0xd51bd060u
#define K_MIDR    0xd5180000u
#define K_MPIDR   0xd51800a0u
#define K_REVIDR  0xd51800c0u
#define K_AIDR    0xd51900e0u
#define K_DCZID   0xd51b00e0u
#define K_CNTFRQ  0xd51be000u
#define K_CNTPCT  0xd51be020u
#define K_CNTVCT  0xd51be040u
#define K_CNTP_CTL  0xd51be220u
#define K_CNTP_CVAL 0xd51be240u
#define K_CNTV_CTL  0xd51be320u
#define K_CNTV_CVAL 0xd51be340u
#define K_CNTP_TVAL 0xd51be200u   /* (3,3,14,2,0) */
#define K_CNTV_TVAL 0xd51be300u   /* (3,3,14,3,0) */
#define K_PAR     0xd5187400u
#define K_CTR     0xd51b0020u
#define K_CCSIDR  0xd5190000u
#define K_CLIDR   0xd5190020u
#define K_CSSELR  0xd51a0000u

/* MRS-form (bit21 set) keys for the timer module */
#define M_CNTFRQ   0xd53be000u
#define M_CNTPCT   0xd53be020u
#define M_CNTVCT   0xd53be040u
#define M_CNTP_CTL  0xd53be220u
#define M_CNTP_CVAL 0xd53be240u
#define M_CNTV_CTL  0xd53be320u
#define M_CNTV_CVAL 0xd53be340u
#define M_CNTP_TVAL 0xd53be200u
#define M_CNTV_TVAL 0xd53be300u

static struct sysreg_ent *sysreg_find(cpu_t *c, uint32_t key, int create)
{
    for (int i = 0; i < c->nsysregs; i++)
        if (c->sysregs[i].key == key)
            return &c->sysregs[i];
    if (!create || c->nsysregs >= 512)
        return NULL;
    c->sysregs[c->nsysregs].key = key;
    c->sysregs[c->nsysregs].val = 0;
    return &c->sysregs[c->nsysregs++];
}

static uint64_t sysreg_read(cpu_t *c, uint32_t key)
{
    switch (key) {
    case K_SCTLR:   return c->sctlr_el1;
    case K_TCR:     return c->tcr_el1;
    case K_TTBR0:   return c->ttbr0_el1;
    case K_TTBR1:   return c->ttbr1_el1;
    case K_MAIR:    return c->mair_el1;
    case K_VBAR:    return c->vbar_el1;
    case K_CPACR:   return c->cpacr_el1;
    case K_SPSR:    return c->spsr_el1;
    case K_ELR:     return c->elr_el1;
    case K_ESR:     return c->esr_el1;
    case K_FAR:     return c->far_el1;
    case K_CURRENTEL: return 4;           /* EL1 */
    case K_DAIF:    return c->daif & 0x3C0ULL;
    case K_NZCV:    return c->nzcv & 0xF0000000ULL;
    case K_SP_EL0:  return c->sp[0];
    case K_SP_EL1:  return c->sp[1];
    case K_SPSEL:   return (uint64_t)c->sp_sel;
    case K_TPIDR_EL0: return c->tpidr_el0;
    case K_TPIDR_EL1: return c->tpidr_el1;
    case K_TPIDRRO: return c->tpidrro_el0;
    case K_MIDR:    return 0x411fd050ULL; /* Cortex-A57-ish */
    case K_MPIDR:   return 0;
    case K_REVIDR:  return 0;
    case K_AIDR:    return 0;
    case K_DCZID:   return 4;             /* 64-byte ZVA block */
    case K_CTR:     return 0x8444c004ULL;
    case K_PAR:     return c->par_el1;
    case K_CLIDR:   return 0x12000024ULL; /* L1+L2 WB, PoU/PoC = L2 */
    case K_CCSIDR: {
        /* selection lives in the generic store written by MSR CSSELR_EL1 */
        struct sysreg_ent *sel = sysreg_find(c, K_CSSELR, 0);
        uint32_t csselr = sel ? (uint32_t)sel->val : 0;
        uint32_t level = (csselr >> 1) & 7;      /* 0=L1 1=L2 2=L3 */
        /* Kryo-like geometry: 64B lines.
         * L1: 32KB, 4-way, 128 sets, WB -> c_linesz=64
         * L2: 2MB,  16-way, 2048 sets, WB                  */
        if (level == 0)
            return 0x400FE01AULL;   /* WB, NumSets=127, Assoc=3, LineSize=2 */
        if (level == 1)
            return 0x40FFE07AULL;   /* WB, NumSets=2047, Assoc=15, LineSize=2 */
        return 0;
    }
    case K_CNTFRQ:  return TIMER_FREQ;
    case K_CNTPCT:
    case K_CNTVCT:  return timer_count();
    case K_CNTP_CTL: {
        uint64_t ctl = timer_sysreg_read(M_CNTP_CTL);
        uint64_t cval = timer_sysreg_read(M_CNTP_CVAL);
        if (ctl == 0xffffffffffffffffULL) break;
        uint32_t v = (uint32_t)ctl & 3;
        if ((ctl & 1) && timer_count() >= cval) v |= 4;
        return v;
    }
    case K_CNTV_CTL: {
        uint64_t ctl = timer_sysreg_read(M_CNTV_CTL);
        uint64_t cval = timer_sysreg_read(M_CNTV_CVAL);
        if (ctl == 0xffffffffffffffffULL) break;
        uint32_t v = (uint32_t)ctl & 3;
        if ((ctl & 1) && timer_count() >= cval) v |= 4;
        return v;
    }
    case K_CNTP_CVAL: {
        uint64_t v = timer_sysreg_read(M_CNTP_CVAL);
        if (v != 0xffffffffffffffffULL) return v;
        break;
    }
    case K_CNTV_CVAL: {
        uint64_t v = timer_sysreg_read(M_CNTV_CVAL);
        if (v != 0xffffffffffffffffULL) return v;
        break;
    }
    case K_CNTP_TVAL:
    case K_CNTV_TVAL: {
        uint64_t cval = (key == K_CNTP_TVAL) ?
            timer_sysreg_read(M_CNTP_CVAL) : timer_sysreg_read(M_CNTV_CVAL);
        if (cval != 0xffffffffffffffffULL)
            return (uint32_t)(cval - timer_count());
        break;
    }
    default: break;
    }
    /* generic backing store */
    struct sysreg_ent *e = sysreg_find(c, key, 1);
    static int read_log_count = 0;
    if (e && read_log_count++ < 32)
        fprintf(stderr, "[sysreg] read unknown sysreg key=0x%x -> 0x%llx\n",
                key, (unsigned long long)e->val);
    return e ? e->val : 0;
}

static void sysreg_write(cpu_t *c, uint32_t key, uint64_t val)
{
    switch (key) {
    case K_SCTLR: {
        uint64_t old = c->sctlr_el1;
        c->sctlr_el1 = (val & ~SCTLR_RES1) | SCTLR_RES1;
        if (!(old & 1) && (c->sctlr_el1 & 1) && !c->mmu_announced) {
            c->mmu_announced = 1;
            fprintf(stderr, "[cpu] MMU ENABLED TTBR1=0x%llx TTBR0=0x%llx TCR=0x%llx\n",
                    (unsigned long long)c->ttbr1_el1,
                    (unsigned long long)c->ttbr0_el1,
                    (unsigned long long)c->tcr_el1);
        }
        return;
    }
    case K_TCR:     c->tcr_el1 = val; return;
    case K_TTBR0:   c->ttbr0_el1 = val; return;
    case K_TTBR1:   c->ttbr1_el1 = val; return;
    case K_MAIR:    c->mair_el1 = val; return;
    case K_VBAR:    c->vbar_el1 = val; return;
    case K_CPACR:   c->cpacr_el1 = val; return;   /* FP always allowed v1 */
    case K_SPSR:    c->spsr_el1 = val; return;
    case K_ELR:     c->elr_el1 = val; return;
    case K_ESR:     c->esr_el1 = val; return;
    case K_FAR:     c->far_el1 = val; return;
    case K_DAIF:    c->daif = val & 0x3C0ULL; return;
    case K_NZCV:    c->nzcv = val & 0xF0000000ULL; return;
    case K_SP_EL0:  c->sp[0] = val; return;
    case K_SP_EL1:  c->sp[1] = val; return;
    case K_SPSEL:   c->sp_sel = (int)(val & 1); return;
    case K_TPIDR_EL0: c->tpidr_el0 = val; return;
    case K_TPIDR_EL1:
        c->tpidr_el1 = val;
        return;
    case K_TPIDRRO: c->tpidrro_el0 = val; return;
    case K_PAR:     c->par_el1 = val; return;
    case K_DCZID:   return;                        /* read-only */
    case K_CNTP_CTL:
        if (timer_sysreg_write(M_CNTP_CTL, val)) return;
        break;
    case K_CNTV_CTL:
        if (timer_sysreg_write(M_CNTV_CTL, val)) return;
        break;
    case K_CNTP_CVAL:
        if (timer_sysreg_write(M_CNTP_CVAL, val)) return;
        break;
    case K_CNTV_CVAL:
        if (timer_sysreg_write(M_CNTV_CVAL, val)) return;
        break;
    case K_CNTP_TVAL:
    case K_CNTV_TVAL: {
        int32_t tval = (int32_t)val;
        uint64_t base = timer_count() + (uint64_t)(int64_t)tval;
        if (key == K_CNTP_TVAL)
            timer_sysreg_write(M_CNTP_CVAL, base);
        else
            timer_sysreg_write(M_CNTV_CVAL, base);
        return;
    }
    default: break;
    }
    struct sysreg_ent *e = sysreg_find(c, key, 1);
    if (e) {
        e->val = val;
        static int write_log_count = 0;
        if (write_log_count++ < 32)
            fprintf(stderr, "[sysreg] write unknown sysreg key=0x%x val=0x%llx\n",
                    key, (unsigned long long)val);
    }
}

/* ------------------------------------------------------------------ */
/* init                                                                */
/* ------------------------------------------------------------------ */

void cpu_init(cpu_t *c, uint64_t entry_pa, uint64_t ba_pa)
{
    memset(c, 0, sizeof(*c));
    c->pc = entry_pa;
    c->x[0] = ba_pa;
    c->sp[0] = 0x00400000;
    c->sp[1] = 0x00400000;
    c->sp_sel = 1;                  /* EL1h: SP_EL1 selected */
    c->sctlr_el1 = SCTLR_RES1;      /* MMU off (bit M = 0) */
    c->cpacr_el1 = 0x00300000;      /* FPEN = 3 */
    c->dczid_el0 = 4;
}

/* ------------------------------------------------------------------ */
/* halt / unknown instruction                                          */
/* ------------------------------------------------------------------ */

extern void op2emu_halt(const char *why);

static void dump_cpu_state(cpu_t *c, uint32_t insn, uint64_t pc)
{
    fprintf(stderr, "\n=== STOP at pc=0x%llx insn=0x%08x ===\n",
            (unsigned long long)pc, insn);
    fprintf(stderr, "ELR=0x%llx SPSR=0x%llx ESR=0x%llx FAR=0x%llx VBAR=0x%llx\n",
            (unsigned long long)c->elr_el1, (unsigned long long)c->spsr_el1,
            (unsigned long long)c->esr_el1, (unsigned long long)c->far_el1,
            (unsigned long long)c->vbar_el1);
    fprintf(stderr, "SCTLR=0x%llx TCR=0x%llx TTBR0=0x%llx TTBR1=0x%llx\n",
            (unsigned long long)c->sctlr_el1, (unsigned long long)c->tcr_el1,
            (unsigned long long)c->ttbr0_el1, (unsigned long long)c->ttbr1_el1);
    for (int i = 0; i <= 28; i += 2)
        fprintf(stderr, "x%-2d=0x%016llx  x%-2d=0x%016llx\n",
                i, (unsigned long long)c->x[i],
                i + 1, (unsigned long long)c->x[i + 1]);
    fprintf(stderr, "x30=0x%016llx SP=0x%016llx NZCV=0x%llx\n",
            (unsigned long long)c->x[30],
            (unsigned long long)cpu_get_sp(c), (unsigned long long)c->nzcv);
    fprintf(stderr, "recent PCs:");
    for (int i = 0; i < 16; i++) {
        int idx = (c->pc_ring_idx - 16 + i) & 63;
        fprintf(stderr, " %llx", (unsigned long long)c->pc_ring[idx]);
    }
    fprintf(stderr, "\n");
}

static void unknown_insn(cpu_t *c, uint32_t insn, uint64_t pc, const char *why)
{
    fprintf(stderr, "\n[halt] %s\n", why);
    dump_cpu_state(c, insn, pc);
    c->halted = 1;
    op2emu_halt("unimplemented instruction");
}

/* ------------------------------------------------------------------ */
/* main decode                                                         */
/* ------------------------------------------------------------------ */

static void execute(cpu_t *c, uint32_t insn, uint64_t pc)
{
    /* ---------- system instructions ---------- */
    if ((insn & 0xFFE00000) == 0xD5200000) {            /* MRS */
        uint32_t key = insn & 0xFFDFFFE0u;
        int rt = insn & 0x1f;
        cpu_set_reg(c, rt, sysreg_read(c, key), 0);
        return;
    }
    if (insn == 0xD69F03E0) {                           /* ERET */
        c->nzcv = c->spsr_el1 & 0xF0000000ULL;
        c->daif = c->spsr_el1 & 0x3C0ULL;
        c->ex_valid = 0;                /* exception return clears monitor */
        /* SPSel is not part of SPSR and is unchanged by ERET. */
        c->pc = c->elr_el1;
        return;
    }
    if ((insn & 0xFFFFFC1F) == 0xD65F0000) {            /* RET */
        c->pc = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        return;
    }
    if ((insn & 0xFFFFFC1F) == 0xD61F0000) {            /* BR */
        c->pc = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        return;
    }
    if ((insn & 0xFFFFFC1F) == 0xD63F0000) {            /* BLR */
        uint64_t t = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        c->x[30] = c->pc;
        c->pc = t;
        return;
    }
    if (insn == 0xe7ffdefeU || insn == 0xe7ffdeffU) {
        /* XNU GDB_TRAP_INSTR1/2: uncategorized synchronous exception.
         * kdp_trap() advances the saved PC by four before ERET. */
        static int gdb_trace_count = 0;
        if (gdb_trace_count++ == 0) {
            int start = (c->pc_ring_idx - 64) & 63;
            for (int k = 0; k < 64; k++)
                fprintf(stderr, "[gdb-pc] %llx\\n",
                        (unsigned long long)c->pc_ring[(start + k) & 63]);
        }
        cpu_take_sync(c, 0x00, 0, 0, pc);
        return;
    }
    if ((insn & 0xFFE0001F) == 0xD4000001) {            /* SVC */
        uint32_t imm16 = (insn >> 5) & 0xffff;
        cpu_take_sync(c, 0x15, imm16, 0, c->pc);        /* ELR = pc+4 */
        return;
    }
    if ((insn & 0xFFE0001F) == 0xD4000002 ||
        (insn & 0xFFE0001F) == 0xD4000003) {            /* HVC / SMC */
        static int logged = 0;
        if (!logged) {
            logged = 1;
            fprintf(stderr, "[cpu] HVC/SMC at pc=0x%llx insn=0x%08x (NO_MONITOR "
                    "platform: returning x0=0)\n",
                    (unsigned long long)pc, insn);
        }
        c->x[0] = 0;
        return;
    }
    if ((insn & 0xFFFFF01F) == 0xD503301F) {            /* hint/barrier */
        int op = (insn >> 5) & 7;
        if (op == 3) {                                  /* WFI */
            uint64_t next = 0, ctl, cval;
            ctl = timer_sysreg_read(M_CNTV_CTL);
            cval = timer_sysreg_read(M_CNTV_CVAL);
            if (ctl != 0xffffffffffffffffULL && (ctl & 1) && !(ctl & 2) &&
                cval > timer_count())
                next = cval;
            ctl = timer_sysreg_read(M_CNTP_CTL);
            cval = timer_sysreg_read(M_CNTP_CVAL);
            if (ctl != 0xffffffffffffffffULL && (ctl & 1) && !(ctl & 2) &&
                cval > timer_count() && (!next || cval < next))
                next = cval;
            if (!next)
                next = timer_count() + 100000;
            timer_advance(next - timer_count());
        }
        /* NOP/YIELD/WFE/DSB/DMB/ISB: no-ops in this interpreter */
        return;
    }
    if ((insn & 0xFFFFFFE0) == 0xD50B7420) {            /* DC ZVA */
        uint64_t va = cpu_get_reg(c, insn & 0x1f, 0);
        uint64_t pa;
        int level;
        if (translate_or_identity(c, va, &pa, &level) != 0) {
            int fsc = (level >= 0 && level <= 3) ? 4 + level : 4;
            cpu_take_sync(c, 0x25, fsc | (1u << 6), va, pc);
            return;
        }
        uint64_t base = pa & ~63ULL;                    /* DCZID_EL0 = 4 */
        for (uint64_t i = 0; i < 64; i += 8)
            mem_write(base + i, 8, 0);
        return;
    }
    if ((insn & 0xFFFFFC1F) == 0xD5087800) {            /* AT S1E1R/W, S1E0R/W */
        uint64_t va = cpu_get_reg(c, insn & 0x1f, 0);
        uint64_t pa = va;
        int level = -1;
        int rc = 0;
        if (mmu_on(c))
            rc = mmu_translate(va, c->ttbr0_el1, c->ttbr1_el1, c->tcr_el1,
                               &pa, &level);
        if (rc == 0) {
            /* PAR_EL1.F == 0; address field is the translated page base. */
            c->par_el1 = pa & 0x0000FFFFFFFFF000ULL;
        } else {
            /* PAR_EL1.F == 1 denotes a translation fault.  The detailed
             * fault status is not needed by the early XNU address helpers. */
            c->par_el1 = 1;
        }
        return;
    }
    if ((insn & 0xFFFF0000) == 0xD5080000) {            /* IC / TLBI */
        static int n = 0;
        if (n < 8) {
            n++;
            fprintf(stderr, "[cpu] sysop nop: ic/tlbi insn=0x%08x pc=0x%llx\n",
                    insn, (unsigned long long)pc);
        }
        return;
    }
    if ((insn & 0xFFFF0000) == 0xD50B0000) {            /* other DC ops */
        return;                                         /* cache maintenance: nop */
    }
    /* MSR (immediate) forms used by XNU for SPSel and DAIF.
     * The four-bit immediate is at bits 11:8; Rt is fixed at 31. */
    if ((insn & 0xFFFFF0E0U) == 0xD50040A0U) {         /* SPSel */
        c->sp_sel = (int)((insn >> 8) & 1);
        return;
    }
    if ((insn & 0xFFFFF0E0U) == 0xD50340C0U) {         /* DAIFSet */
        c->daif |= ((insn >> 8) & 0xf) << 6;
        return;
    }
    if ((insn & 0xFFFFF0E0U) == 0xD50340E0U) {         /* DAIFClr */
        c->daif &= ~(((insn >> 8) & 0xf) << 6);
        return;
    }
    if ((insn & 0xFFE00000) == 0xD5000000) {            /* MSR (register) */
        uint32_t key = insn & 0xFFDFFFE0u;
        int rt = insn & 0x1f;
        sysreg_write(c, key, cpu_get_reg(c, rt, 0));
        return;
    }
    if ((insn & 0xFF000000) == 0xD5000000) {            /* other sysops */
        static int n = 0;
        if (n < 8) {
            n++;
            fprintf(stderr, "[cpu] sysop nop: insn=0x%08x pc=0x%llx\n",
                    insn, (unsigned long long)pc);
        }
        return;
    }

    /* ---------- branches ---------- */
    if ((insn & 0x7C000000) == 0x14000000) {            /* B / BL */
        int64_t imm = sext(insn & 0x3FFFFFF, 26) << 2;
        if (insn & 0x80000000)
            c->x[30] = c->pc;
        c->pc = pc + imm;
        return;
    }
    if ((insn & 0xFF000010) == 0x54000000) {            /* B.cond */
        if (cpu_cond_holds(c, insn & 0xf)) {
            int64_t imm = sext((insn >> 5) & 0x7ffff, 19) << 2;
            c->pc = pc + imm;
        }
        return;
    }
    if ((insn & 0x7F000000) == 0x34000000 ||
        (insn & 0x7F000000) == 0x35000000) {            /* CBZ / CBNZ */
        int width = (insn >> 31) & 1 ? 64 : 32;
        int nonzero = (insn >> 24) & 1;
        uint64_t v = cpu_get_reg(c, insn & 0x1f, 0) & wid_mask(width);
        if ((v == 0) != (nonzero != 0)) {
            int64_t imm = sext((insn >> 5) & 0x7ffff, 19) << 2;
            c->pc = pc + imm;
        }
        return;
    }
    if ((insn & 0x7F000000) == 0x36000000 ||
        (insn & 0x7F000000) == 0x37000000) {            /* TBZ / TBNZ */
        int bitnum = (((insn >> 31) & 1) << 5) | ((insn >> 19) & 0x1f);
        int nonzero = (insn >> 24) & 1;
        uint64_t v = cpu_get_reg(c, insn & 0x1f, 0);
        int bit = (int)((v >> bitnum) & 1);
        /* TBZ branches for zero; TBNZ branches for one. */
        if ((bit == 0) != (nonzero != 0)) {
            int64_t imm = sext((insn >> 5) & 0x3fff, 14) << 2;
            c->pc = pc + imm;
        }
        return;
    }

    /* ---------- ADR / ADRP ---------- */
    if ((insn & 0x1F000000) == 0x10000000) {
        int is_adrp = (insn >> 31) & 1;
        uint64_t imm = (((uint64_t)((insn >> 5) & 0x7ffff)) << 2) |
                       ((insn >> 29) & 3);
        imm = (uint64_t)sext(imm, 21);
        uint64_t val = is_adrp ? ((pc & ~0xfffULL) + (imm << 12)) : (pc + imm);
        cpu_set_reg(c, insn & 0x1f, val, 0);
        return;
    }

    /* ---------- LDR literal ---------- */
    if ((insn & 0x3B000000) == 0x18000000) {            /* bits[29]=0,[28:27]=11,[25:24]=00 */
        int opc = (insn >> 30) & 3;                     /* 0=32b 1=64b 2=SIMD 3=prfm */
        if (opc == 3) return;                           /* PRFM: nop */
        int64_t imm = sext((insn >> 5) & 0x7ffff, 19) << 2;
        uint64_t addr = pc + imm;
        int rt = insn & 0x1f;
        int fault = 0;
        if (opc == 0) {
            cpu_set_reg(c, rt, (uint32_t)cpu_ld_va(c, addr, 4, &fault), 0);
        } else if (opc == 1) {
            cpu_set_reg(c, rt, cpu_ld_va(c, addr, 8, &fault), 0);
        } else {                                        /* SIMD 128 (V=1) */
            c->v[rt][0] = cpu_ld_va(c, addr, 8, &fault);
            c->v[rt][1] = cpu_ld_va(c, addr + 8, 8, &fault);
        }
        return;
    }

    /* ---------- add/sub immediate ---------- */
    if ((insn & 0x1F800000) == 0x11000000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 30) & 1;
        int S = (insn >> 29) & 1;
        uint64_t imm = (insn >> 10) & 0xfff;
        if ((insn >> 22) & 1) imm <<= 12;
        int rn = (insn >> 5) & 0x1f;
        int rd = insn & 0x1f;
        uint64_t a = cpu_get_reg(c, rn, 1);             /* SP allowed */
        uint64_t r;
        if (!op) {
            r = plain_add(a, imm, 0, width);
            if (S) set_nzc_cv_add(c, a, imm, 0, r, width);
        } else {
            r = plain_sub(a, imm, 0, width);
            if (S) set_nzc_cv_sub(c, a, imm, 0, r, width);
        }
        /* S=1 with Rd=31 is CMP/CMN: register 31 is XZR, not SP. */
        cpu_set_reg(c, rd, r, !S);
        return;
    }

    /* ---------- add/sub shifted & extended register ---------- */
    if ((insn & 0x1F200000) == 0x0B000000 ||
        (insn & 0x1F200000) == 0x0B200000) {
        int extended = (insn & 0x00200000) != 0;
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 30) & 1;
        int S = (insn >> 29) & 1;
        uint64_t a = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint64_t b = cpu_get_reg(c, (insn >> 16) & 0x1f, 0);
        if (!extended) {
            int type = (insn >> 22) & 3;
            int amount = (insn >> 10) & 0x3f;
            if (type != 0 && amount == 0) amount = width;
            uint64_t carry = (c->nzcv >> 29) & 1;
            b = shift_reg(b, type, amount, width, &carry);
        } else {
            int option = (insn >> 13) & 7;
            int imm3 = (insn >> 10) & 7;
            b = extend_reg(b, option, width);
            b = (b << imm3) & wid_mask(width);
        }
        uint64_t r;
        if (!op) {
            r = plain_add(a, b, 0, width);
            if (S) set_nzc_cv_add(c, a, b, 0, r, width);
        } else {
            r = plain_sub(a, b, 0, width);
            if (S) set_nzc_cv_sub(c, a, b, 0, r, width);
        }
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- multiply high (64-bit signed/unsigned) ---------- */
    if ((insn & 0xFFE0FC00U) == 0x9B407C00U ||
        (insn & 0xFFE0FC00U) == 0x9BC07C00U) {
        int is_unsigned = (insn >> 23) & 1;
        uint64_t a = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint64_t b = cpu_get_reg(c, (insn >> 16) & 0x1f, 0);
        uint64_t r;
        if (is_unsigned) {
            unsigned __int128 p = (unsigned __int128)a * (unsigned __int128)b;
            r = (uint64_t)(p >> 64);
        } else {
            __int128 p = (__int128)(int64_t)a * (__int128)(int64_t)b;
            r = (uint64_t)((unsigned __int128)p >> 64);
        }
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- multiply long / multiply-add-long ---------- */
    uint32_t long_family = insn & 0xFFE00000U;
    if (long_family == 0x9B200000U || long_family == 0x9BA00000U) {
        int is_unsigned = (long_family == 0x9BA00000U);
        int is_sub = (insn >> 15) & 1;
        uint32_t a = (uint32_t)cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint32_t b = (uint32_t)cpu_get_reg(c, (insn >> 16) & 0x1f, 0);
        uint64_t acc = cpu_get_reg(c, (insn >> 10) & 0x1f, 0);
        uint64_t product;
        if (is_unsigned)
            product = (uint64_t)a * (uint64_t)b;
        else
            product = (uint64_t)((int64_t)(int32_t)a * (int64_t)(int32_t)b);
        uint64_t r = is_sub ? acc - product : acc + product;
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- MADD / MSUB ---------- */
    if ((insn & 0x1FE00000) == 0x1B000000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 15) & 1;                      /* 0=madd 1=msub */
        uint64_t a = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint64_t b = cpu_get_reg(c, (insn >> 16) & 0x1f, 0);
        uint64_t acc = cpu_get_reg(c, (insn >> 10) & 0x1f, 0);
        uint64_t r = (a * b) & wid_mask(width);
        r = !op ? (r + acc) & wid_mask(width) : (acc - r) & wid_mask(width);
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- family bits[28:24]=11010: ADC/SBC, CCMP/CCMN, CSEL, div ---------- */
    if ((insn & 0x1F000000) == 0x1A000000) {
        int bit23 = (insn >> 23) & 1;
        int bit22 = (insn >> 22) & 1;
        int width = (insn >> 31) & 1 ? 64 : 32;
        int rm = (insn >> 16) & 0x1f;
        int rn = (insn >> 5) & 0x1f;
        int rd = insn & 0x1f;

        if (!bit23 && !bit22) {                         /* ADC / SBC */
            int op = (insn >> 30) & 1;                  /* 0=adc 1=sbc */
            int S = (insn >> 29) & 1;
            uint64_t carry = (c->nzcv >> 29) & 1;
            uint64_t a = cpu_get_reg(c, rn, 0);
            uint64_t b = cpu_get_reg(c, rm, 0);
            uint64_t r;
            if (!op) {
                r = plain_add(a, b, carry, width);
                if (S) set_nzc_cv_add(c, a, b, carry, r, width);
            } else {
                r = plain_sub(a, b, !carry, width);
                if (S) set_nzc_cv_sub(c, a, b, !carry, r, width);
            }
            cpu_set_reg(c, rd, r, 0);
            return;
        }
        if (!bit23 && bit22) {                          /* CCMP / CCMN */
            int op = (insn >> 30) & 1;                  /* 1=ccmp 0=ccmn */
            int cond = (insn >> 12) & 0xf;
            int imm_flag = (insn >> 11) & 1;
            uint64_t nzcv = insn & 0x1f;
            uint64_t a = cpu_get_reg(c, rn, 0);
            uint64_t b = imm_flag ? (uint64_t)rm : cpu_get_reg(c, rm, 0);
            if (cpu_cond_holds(c, cond)) {
                if (op) {
                    uint64_t r = plain_sub(a, b, 0, width);
                    set_nzc_cv_sub(c, a, b, 0, r, width);
                } else {
                    uint64_t r = plain_add(a, b, 0, width);
                    set_nzc_cv_add(c, a, b, 0, r, width);
                }
            } else {
                c->nzcv = (c->nzcv & 0x0FFFFFFFULL) | (nzcv << 28);
            }
            return;
        }
        if (bit23 && !bit22) {                          /* CSEL family */
            int cond = (insn >> 12) & 0xf;
            int op2 = (((insn >> 30) & 1) << 1) | ((insn >> 10) & 1);
            uint64_t rn_v = cpu_get_reg(c, rn, 0);
            uint64_t rm_v = cpu_get_reg(c, rm, 0);
            int hold = cpu_cond_holds(c, cond);
            uint64_t r;
            switch (op2) {
            case 0: r = hold ? rn_v : rm_v; break;
            case 1: r = hold ? rn_v : (rm_v + 1) & wid_mask(width); break;
            case 2: r = hold ? rn_v : (~rm_v) & wid_mask(width); break;
            default: r = hold ? rn_v : (~rm_v + 1) & wid_mask(width); break;
            }
            cpu_set_reg(c, rd, r, 0);
            return;
        }
        /* ---------- data-processing (1 source) ---------- */
        /* sf op S 11010110 opcode 10000 Rn Rd — REV/RBIT/CLZ/CLS.
         * bits[30:29]=10 distinguishes this group from 2-source. */
        if ((insn & 0x7FE00000) == 0x5AC00000) {
            int width = (insn >> 31) & 1 ? 64 : 32;
            int opc = (insn >> 10) & 0x3f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t a = cpu_get_reg(c, rn, 0) & wid_mask(width);
            uint64_t r = 0;
            switch (opc) {
            case 0x00: {                                    /* RBIT */
                for (int i = 0; i < width; i++)
                    r = (r << 1) | ((a >> i) & 1);
                break;
            }
            case 0x01:                                      /* REV16 */
                for (int i = 0; i < width; i += 16) {
                    uint64_t h = (a >> i) & 0xffff;
                    r |= ((h & 0xff) << 8 | (h >> 8)) << i;
                }
                break;
            case 0x02:                                      /* REV32 */
                for (int i = 0; i < width; i += 32) {
                    uint64_t w = (a >> i) & 0xffffffffULL;
                    r |= __builtin_bswap32((uint32_t)w) << i;
                }
                break;
            case 0x03:                                      /* REV / REV64 */
                if (width == 64)
                    r = __builtin_bswap64(a);
                else {
                    uint64_t w = a & 0xffffffffULL;
                    r = __builtin_bswap32((uint32_t)w);
                }
                break;
            case 0x04: {                                    /* CLZ */
                uint64_t m = (width == 64) ? 0x8000000000000000ULL
                                           : 0x80000000ULL;
                int n = 0;
                while (n < width && !(a & m)) { n++; m >>= 1; }
                r = n;
                break;
            }
            case 0x05: {                                    /* CLS */
                uint64_t sign = (width == 64) ? 0x8000000000000000ULL
                                               : 0x80000000ULL;
                int s = (a & sign) ? 1 : 0, n = 0;
                uint64_t m = sign;
                while (n < width && (((a & m) ? 1 : 0) == s)) {
                    n++; m >>= 1;
                }
                r = (n > 0) ? n - 1 : 0;
                break;
            }
            default:
                unknown_insn(c, insn, pc, "unknown 1-source opcode");
                return;
            }
            cpu_set_reg(c, rd, r & wid_mask(width), 0);
            return;
        }

        /* bit23=1, bit22=1: div / variable shift / clz / rbit */
        /* bits[30:29] must be 00 for the 2-source group; the 1-source
         * group (REV/RBIT/CLZ/CLS) has bits[30:29]=10 and shares
         * bits[28:21], so it is decoded separately below. */
        if ((insn & 0x7FE00000) == 0x1AC00000) {
            int op2 = (insn >> 10) & 0x3f;
            uint64_t a = cpu_get_reg(c, rn, 0) & wid_mask(width);
            uint64_t b = cpu_get_reg(c, rm, 0) & wid_mask(width);
            uint64_t r = 0;
            switch (op2) {
            case 0x00: {    /* RBIT */
                uint64_t r2 = 0;
                for (int i = 0; i < width; i++)
                    r2 = (r2 << 1) | ((a >> i) & 1);
                r = r2;
                break;
            }
            case 0x02: r = (b == 0) ? 0 : (a / b); break;               /* UDIV */
            case 0x03: {                                                /* SDIV */
                int64_t sa = (width == 64) ? (int64_t)a : (int32_t)a;
                int64_t sb = (width == 64) ? (int64_t)b : (int32_t)b;
                r = (sb == 0) ? 0 : (uint64_t)(sa / sb);
                break;
            }
            case 0x08: r = a << (b & (width - 1)); break;               /* LSLV */
            case 0x09: r = a >> (b & (width - 1)); break;               /* LSRV */
            case 0x0A: {                                                /* ASRV */
                int sh = b & (width - 1);
                r = (width == 64) ? (uint64_t)((int64_t)a >> sh)
                                  : (uint32_t)((int32_t)a >> sh);
                break;
            }
            case 0x0B: {                                                /* RORV */
                int sh = b & (width - 1);
                r = sh ? ((a >> sh) | (a << (width - sh))) : a;
                break;
            }
            case 0x04: {    /* CLZ */
                int n = 0;
                uint64_t m = (width == 64) ? 0x8000000000000000ULL : 0x80000000ULL;
                while (n < width && !(a & m)) { n++; m >>= 1; }
                r = n;
                break;
            }
            case 0x05: {    /* CLS */
                int n = 0, s = (a & ((width == 64) ? 0x8000000000000000ULL : 0x80000000ULL)) ? 1 : 0;
                uint64_t m = (width == 64) ? 0x8000000000000000ULL : 0x80000000ULL;
                while (n < width && (((a & m) ? 1 : 0) == s)) { n++; m >>= 1; }
                r = (n > 0) ? n - 1 : 0;
                break;
            }
            default:
                unknown_insn(c, insn, pc, "unknown op2 in div/shift family");
                return;
            }
            cpu_set_reg(c, rd, r & wid_mask(width), 0);
            return;
        }
        unknown_insn(c, insn, pc, "unknown 11010-family opcode");
        return;
    }

    /* ---------- logical shifted register ---------- */
    if ((insn & 0x1F000000) == 0x0A000000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 29) & 3;                      /* 0=and 1=orr 2=eor 3=ands */
        uint64_t carry = (c->nzcv >> 29) & 1;
        uint64_t b = cpu_get_reg(c, (insn >> 16) & 0x1f, 0);
        int type = (insn >> 22) & 3;
        int amount = (insn >> 10) & 0x3f;
        if (type != 0 && amount == 0) amount = width;
        b = shift_reg(b, type, amount, width, &carry);
        if ((insn >> 21) & 1) b = ~b & wid_mask(width); /* N: invert Rm */
        uint64_t a = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint64_t r;
        switch (op) {
        case 0: r = a & b; break;
        case 1: r = a | b; break;
        case 2: r = a ^ b; break;
        default: r = a & b; break;
        }
        r &= wid_mask(width);
        if (op == 3) {
            set_nz(c, r, width);
            c->nzcv = (c->nzcv & 0xC0000000ULL) | ((uint64_t)carry << 29);
        }
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- logical immediate ---------- */
    if ((insn & 0x1F800000) == 0x12000000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 29) & 3;
        uint64_t imm;
        int carry;
        if (cpu_decode_bit_masks(width, (insn >> 22) & 1, (insn >> 10) & 0x3f,
                                 (insn >> 16) & 0x3f, &imm, &carry) != 0) {
            unknown_insn(c, insn, pc, "logical immediate decode failed");
            return;
        }
        uint64_t a = cpu_get_reg(c, (insn >> 5) & 0x1f, 0);
        uint64_t r;
        switch (op) {
        case 0: r = a & imm; break;
        case 1: r = a | imm; break;
        case 2: r = a ^ imm; break;
        default: r = a & imm; break;
        }
        r &= wid_mask(width);
        if (op == 3) {
            set_nz(c, r, width);
            c->nzcv = (c->nzcv & 0xC0000000ULL) | ((uint64_t)carry << 29);
        }
        cpu_set_reg(c, insn & 0x1f, r, 0);
        return;
    }

    /* ---------- move wide ---------- */
    if ((insn & 0x1F800000) == 0x12800000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int opc = (insn >> 29) & 3;                     /* 0=movn 2=movz 3=movk */
        int shift = ((insn >> 21) & 3) * 16;
        uint64_t imm = (insn >> 5) & 0xffff;
        int rd = insn & 0x1f;
        uint64_t mask = (uint64_t)0xffff << shift;
        uint64_t old = cpu_get_reg(c, rd, 0);
        uint64_t r;
        if (opc == 0)      r = (~(imm << shift)) & wid_mask(width);
        else if (opc == 2) r = imm << shift;
        else               r = (old & ~mask) | (imm << shift);
        cpu_set_reg(c, rd, r & wid_mask(width), 0);
        return;
    }

    /* ---------- bitfield ---------- */
    if ((insn & 0x1F800000) == 0x13000000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int op = (insn >> 29) & 3;                      /* 0=sbfm 1=bfm 2=ubfm */
        uint64_t immr = (insn >> 16) & 0x3f;
        uint64_t imms = (insn >> 10) & 0x3f;
        uint64_t src = cpu_get_reg(c, (insn >> 5) & 0x1f, 0) & wid_mask(width);
        uint64_t old = cpu_get_reg(c, insn & 0x1f, 0) & wid_mask(width);
        uint64_t len, field;
        int pos;
        if (imms >= immr) {
            len = imms - immr + 1;
            field = (src >> immr) & ((1ULL << len) - 1);
            pos = 0;
        } else {
            len = imms + 1;
            field = src & ((1ULL << len) - 1);
            pos = (width - (int)immr) & (width - 1);
        }
        uint64_t range = (((1ULL << len) - 1) << pos) & wid_mask(width);
        uint64_t r;
        if (op == 2) {                                  /* UBFM */
            r = (field << pos) & wid_mask(width);
        } else if (op == 0) {                           /* SBFM */
            uint64_t v = (field << pos) & wid_mask(width);
            int signbit = pos + (int)len - 1;
            if (signbit < width && ((v >> signbit) & 1)) {
                uint64_t hi = wid_mask(width) & ~((1ULL << (signbit + 1)) - 1);
                v |= hi;
            }
            r = v & wid_mask(width);
        } else {                                        /* BFM */
            r = (old & ~range) | ((field << pos) & range);
        }
        cpu_set_reg(c, insn & 0x1f, r & wid_mask(width), 0);
        return;
    }

    /* ---------- EXTR ---------- */
    if ((insn & 0x1F800000) == 0x13800000) {
        int width = (insn >> 31) & 1 ? 64 : 32;
        int lsb = (insn >> 10) & 0x3f;
        uint64_t xn = cpu_get_reg(c, (insn >> 5) & 0x1f, 0) & wid_mask(width);
        uint64_t xm = cpu_get_reg(c, (insn >> 16) & 0x1f, 0) & wid_mask(width);
        uint64_t r = lsb ? ((xn << (width - lsb)) | (xm >> lsb)) : xm;
        cpu_set_reg(c, insn & 0x1f, r & wid_mask(width), 0);
        return;
    }

    /* ---------- load/store single ---------- */
    if ((insn & 0x38000000) == 0x38000000) {
        do_load_store(c, insn, pc);
        return;
    }

    /* ---------- pair load/store ---------- */
    if ((insn & 0x3A000000) == 0x28000000) {
        /* bit25=0 distinguishes pair load/store from ASIMD opcodes */
        do_pair(c, insn, pc);
        return;
    }

    /* ---------- exclusive ---------- */
    if ((insn & 0x1F000000) == 0x08000000) {
        do_exclusive(c, insn, pc);
        return;
    }

    /* ---------- ASIMD EXT (extract vector bytes) ---------- */
    /* ext.16b v1, v0, v0, #8 = 0x6e004001.  The result is
     * Vn[index..end] followed by Vm[0..index-1]. */
    if ((insn & 0xbfe08400U) == 0x2e000000U) {
        int count = ((insn >> 30) & 1) ? 16 : 8;
        int index = (insn >> 11) & 0xf;
        int rn = (insn >> 5) & 0x1f;
        int rm = (insn >> 16) & 0x1f;
        int rd = insn & 0x1f;
        if (index >= count) {
            unknown_insn(c, insn, pc, "bad EXT byte index");
            return;
        }
        uint64_t r0 = 0, r1 = 0;
        for (int i = 0; i < count; i++) {
            int pos = index + i;
            int reg = pos < count ? rn : rm;
            int byte_index = pos < count ? pos : pos - count;
            uint64_t v = (c->v[reg][byte_index >> 3] >>
                          ((byte_index & 7) * 8)) & 0xff;
            int bit = i * 8;
            if (bit < 64) r0 |= v << bit;
            else          r1 |= v << (bit - 64);
        }
        c->v[rd][0] = r0;
        c->v[rd][1] = count == 16 ? r1 : 0;
        return;
    }

    /* ---------- ASIMD UMOV/MOV lane to general register ---------- */
    /* umov.b w9, v0[1] = 0x0e033c09; mov.d x9, v0[1] = 0x4e183c09. */
    {
        uint32_t fixed = insn & 0xffe0fc00U;
        if (fixed == 0x0e003c00U || fixed == 0x4e003c00U) {
            unsigned field = (insn >> 16) & 0x1f;
            int bytes = 0, index = 0;
            if (fixed == 0x4e003c00U) {
                if ((field & 0xf) == 8) { bytes = 8; index = field >> 4; }
            } else if (field & 1) {
                bytes = 1; index = field >> 1;
            } else if ((field & 3) == 2) {
                bytes = 2; index = field >> 2;
            } else if ((field & 7) == 4) {
                bytes = 4; index = field >> 3;
            }
            int count = bytes ? 16 / bytes : 0;
            if (!bytes || index >= count) {
                unknown_insn(c, insn, pc, "bad UMOV lane index");
                return;
            }
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            int bit = index * bytes * 8;
            uint64_t v = ((bit < 64 ? c->v[rn][0] : c->v[rn][1]) >>
                          (bit & 63));
            if (bytes < 8) v &= (1ULL << (bytes * 8)) - 1;
            cpu_set_reg(c, rd, v, 0);
            return;
        }
    }

    /* ---------- ASIMD SHLL/SHLL2 (signed shift left long) ---------- */
    /* shll.4s v8, v0, #16 = 0x2e613808; shll2 uses bit 30.
     * Size 0/1/2 selects 8/16/32-bit sources and shifts by 8/16/32. */
    if ((insn & 0xbf3ffc00U) == 0x2e213800U) {
        int size = (insn >> 22) & 3;
        if (size > 2) {
            unknown_insn(c, insn, pc, "bad SHLL element size");
            return;
        }
        int element_bits = 8 << size;
        int dest_bits = element_bits * 2;
        int shift = element_bits;
        int count = 64 / element_bits;
        int rn = (insn >> 5) & 0x1f;
        int rd = insn & 0x1f;
        uint64_t src_mask = (1ULL << element_bits) - 1;
        uint64_t dst_mask = dest_bits == 64 ? ~0ULL :
                            ((1ULL << dest_bits) - 1);
        uint64_t src = ((insn >> 30) & 1) ? c->v[rn][1] : c->v[rn][0];
        uint64_t r0 = 0, r1 = 0;
        for (int i = 0; i < count; i++) {
            uint64_t v = (src >> (i * element_bits)) & src_mask;
            if (v & (1ULL << (element_bits - 1))) v |= ~src_mask;
            uint64_t r = (v << shift) & dst_mask;
            int bit = i * dest_bits;
            if (bit < 64) r0 |= r << bit;
            else          r1 |= r << (bit - 64);
        }
        c->v[rd][0] = r0;
        c->v[rd][1] = r1;
        return;
    }

    /* ---------- ASIMD SSHR/USHR immediate ---------- */
    /* The field is 2*element_bits-shift; bit 29 selects unsigned.
     * sshr.4s v0,v0,#24 = 0x4f280400; ushr.4s = 0x6f280400. */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x00ff0000U |
                                  0x000003e0U | 0x1fU);
        unsigned f = (insn >> 16) & 0xff;
        int elem_bits = (f > 16 && f < 32) ? 16 :
                        (f > 32 && f < 64) ? 32 :
                        (f > 8 && f < 16) ? 8 : 0;
        if ((fixed == 0x0f000400U || fixed == 0x2f000400U) && elem_bits) {
            int is_unsigned = (fixed == 0x2f000400U);
            int shift = elem_bits * 2 - (int)f;
            int q = (insn >> 30) & 1;
            int count = (q ? 16 : 8) / (elem_bits / 8);
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t mask = elem_bits == 32 ? 0xffffffffULL :
                            ((1ULL << elem_bits) - 1);
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < count; i++) {
                int bit = i * elem_bits;
                uint64_t v = (c->v[rn][bit >> 6] >> (bit & 63)) & mask;
                uint64_t r;
                if (is_unsigned) {
                    r = v >> shift;
                } else {
                    int64_t sv;
                    if (v & (1ULL << (elem_bits - 1))) v |= ~mask;
                    sv = (int64_t)v;
                    r = (uint64_t)(sv >> shift) & mask;
                }
                if (bit < 64) r0 |= r << bit;
                else          r1 |= r << (bit - 64);
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = q ? r1 : 0;
            return;
        }
    }

    /* ---------- ASIMD SHL immediate and USHLL/USHLL2 ---------- */
    /* The field at bits 23:16 is element_bits + shift: 8+s, 16+s,
     * 32+s, or 64+s.  USHLL uses the low source half; USHLL2 uses
     * the high half.  SHL retains the element width and uses Q for
     * the 64-/128-bit destination length. */
    {
        uint32_t fixed = insn & 0xbf00fc00U;
        if (fixed == 0x2f00a400U || fixed == 0x0f005400U) {
            int is_long = (fixed == 0x2f00a400U);
            unsigned f = (insn >> 16) & 0xff;
            int element_bits = 8;
            while (element_bits < 64 && f >= (unsigned)(element_bits * 2))
                element_bits <<= 1;
            if (f < (unsigned)element_bits ||
                f >= (unsigned)(element_bits * 2) ||
                (is_long && element_bits == 64)) {
                unknown_insn(c, insn, pc, "bad ASIMD shift-immediate field");
                return;
            }
            int shift = (int)f - element_bits;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t r0 = 0, r1 = 0;
            if (is_long) {
                int dest_bits = element_bits * 2;
                int count = 64 / element_bits;
                uint64_t src_mask = element_bits == 64 ? ~0ULL :
                                    ((1ULL << element_bits) - 1);
                uint64_t dst_mask = dest_bits == 64 ? ~0ULL :
                                    ((1ULL << dest_bits) - 1);
                uint64_t src = ((insn >> 30) & 1) ? c->v[rn][1] : c->v[rn][0];
                for (int i = 0; i < count; i++) {
                    uint64_t v = (src >> (i * element_bits)) & src_mask;
                    uint64_t r = (v << shift) & dst_mask;
                    int bit = i * dest_bits;
                    if (bit < 64) r0 |= r << bit;
                    else          r1 |= r << (bit - 64);
                }
            } else {
                int count = ((insn >> 30) & 1 ? 128 : 64) / element_bits;
                uint64_t mask = element_bits == 64 ? ~0ULL :
                                ((1ULL << element_bits) - 1);
                for (int i = 0; i < count; i++) {
                    int bit = i * element_bits;
                    uint64_t v = ((bit < 64 ? c->v[rn][0] : c->v[rn][1]) >>
                                  (bit & 63)) & mask;
                    uint64_t r = (v << shift) & mask;
                    if (bit < 64) r0 |= r << bit;
                    else          r1 |= r << (bit - 64);
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- ASIMD load/store one lane ---------- */
    /* ld1.b {v0}[0],[x1] = 0x0d400020; st1.b = 0x0d000020.
     * The lane index is split between bit 30 and the low lane bits;
     * bit 22 selects load versus store. */
    {
        static const uint32_t type_bits[4] = {
            0x0d000000U, 0x0d004000U, 0x0d008000U, 0x0d008400U
        };
        static const uint32_t lane_masks[4] = {
            0x00001c00U, 0x00001800U, 0x00001000U, 0
        };
        int type = -1;
        for (int t = 0; t < 4; t++) {
            uint32_t variable = 0x40000000U | 0x00800000U |
                                0x001f0000U | 0x000003e0U | 0x1fU |
                                lane_masks[t];
            uint32_t fixed = insn & ~variable;
            uint32_t expected = type_bits[t] | (insn & 0x00400000U);
            if (fixed == expected) { type = t; break; }
        }
        if (type >= 0) {
            int load = (insn >> 22) & 1;
            int post = (insn >> 23) & 1;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rt = insn & 0x1f;
            int elem_bytes = 1 << type;
            int lane;
            if (!post && rm != 0) {
                unknown_insn(c, insn, pc, "bad one-lane addressing mode");
                return;
            }
            switch (type) {
            case 0: lane = ((insn >> 30) & 1) * 8 + ((insn >> 10) & 7); break;
            case 1: lane = ((insn >> 30) & 1) * 4 + ((insn >> 11) & 3); break;
            case 2: lane = ((insn >> 30) & 1) * 2 + ((insn >> 12) & 1); break;
            default: lane = (insn >> 30) & 1; break;
            }
            if (lane >= 16 / elem_bytes) {
                unknown_insn(c, insn, pc, "bad one-lane index");
                return;
            }
            int elem_bits = elem_bytes * 8;
            int bit = lane * elem_bits;
            uint64_t mask = elem_bytes == 8 ? ~0ULL :
                            ((1ULL << elem_bits) - 1);
            uint64_t base = cpu_get_reg(c, rn, 1);
            int fault = 0;
            if (load) {
                uint64_t v = cpu_ld_va(c, base, elem_bytes, &fault);
                if (fault) return;
                int half = bit >> 6, shift = bit & 63;
                uint64_t amask = mask << shift;
                c->v[rt][half] = (c->v[rt][half] & ~amask) |
                                 ((v & mask) << shift);
            } else {
                uint64_t v = (c->v[rt][bit >> 6] >> (bit & 63)) & mask;
                cpu_st_va(c, base, elem_bytes, v, &fault);
                if (fault) return;
            }
            if (post) {
                uint64_t amount = (rm == 31) ? (uint64_t)elem_bytes :
                                  cpu_get_reg(c, rm, 0);
                cpu_set_reg(c, rn, base + amount, 1);
            }
            return;
        }
    }

    /* ---------- ASIMD load/store multiple structures ---------- */
    /* LD4.16b {v0-v3}, [x2] = 0x4c400040; ST4 = 0x4c000040.
     * Bits 11:10 select 1/2/4/8-byte elements; Q selects 8/16 bytes
     * per vector.  Bit 23 selects post-index; Rm=31 denotes the implicit
     * immediate equal to the total byte count.
     * Opcode[15:12]: 0000/0100/1000 = 4/3/2 structures (interleaved);
     * 0010/0110/1010/0111 = ST1/LD1 with 4/3/2/1 registers (each
     * register stored contiguously). */
    if ((insn & 0x3f000000U) == 0x0c000000U) {
        int op = (insn >> 12) & 0xf;
        int single = 0;
        int nreg;
        if (op == 0) nreg = 4;
        else if (op == 4) nreg = 3;
        else if (op == 8) nreg = 2;
        else if (op == 2) { nreg = 4; single = 1; }
        else if (op == 6) { nreg = 3; single = 1; }
        else if (op == 10) { nreg = 2; single = 1; }
        else if (op == 7) { nreg = 1; single = 1; }
        else nreg = 0;
        if (nreg) {
            int load = (insn >> 22) & 1;
            int q = (insn >> 30) & 1;
            int post = (insn >> 23) & 1;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rt = insn & 0x1f;
            int vec_bytes = q ? 16 : 8;
            int elem_bytes = 1 << ((insn >> 10) & 3);
            int elem_count = vec_bytes / elem_bytes;
            int total = nreg * vec_bytes;
            uint64_t elem_mask = elem_bytes == 8 ? ~0ULL :
                                 ((1ULL << (elem_bytes * 8)) - 1);
            uint64_t base = cpu_get_reg(c, rn, 1);
            uint64_t vals[4][2] = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
            int fault = 0;
            if (!post && rm != 0) {
                unknown_insn(c, insn, pc, "bad structure addressing mode");
                return;
            }
            if (load) {
                for (int elem = 0; elem < elem_count; elem++) {
                    for (int j = 0; j < nreg; j++) {
                        uint64_t off = single ?
                            (uint64_t)j * vec_bytes +
                                (uint64_t)elem * elem_bytes :
                            (uint64_t)(elem * nreg + j) * elem_bytes;
                        uint64_t v = cpu_ld_va(c, base + off,
                            elem_bytes, &fault);
                        if (fault) return;
                        int bit = elem * elem_bytes * 8;
                        if (bit < 64) vals[j][0] |= v << bit;
                        else          vals[j][1] |= v << (bit - 64);
                    }
                }
                for (int j = 0; j < nreg; j++) {
                    int reg = (rt + j) & 31;
                    c->v[reg][0] = vals[j][0];
                    c->v[reg][1] = vals[j][1];
                }
            } else {
                for (int elem = 0; elem < elem_count; elem++) {
                    for (int j = 0; j < nreg; j++) {
                        int reg = (rt + j) & 31;
                        int bit = elem * elem_bytes * 8;
                        uint64_t v = (c->v[reg][bit >> 6] >>
                                      (bit & 63)) & elem_mask;
                        uint64_t off = single ?
                            (uint64_t)j * vec_bytes +
                                (uint64_t)elem * elem_bytes :
                            (uint64_t)(elem * nreg + j) * elem_bytes;
                        cpu_st_va(c, base + off, elem_bytes, v, &fault);
                        if (fault) return;
                    }
                }
            }
            if (post) {
                uint64_t amount = (rm == 31) ? (uint64_t)total :
                                  cpu_get_reg(c, rm, 0);
                cpu_set_reg(c, rn, base + amount, 1);
            }
            return;
        }
    }

    /* ---------- ASIMD ADDV (add across vector) ---------- */
    /* addv.16b b0,v0 = 0x4e31b800; addv.8h h0,v0 = 0x4e71b800;
     * addv.4s s0,v0 = 0x4eb1b800.  The result wraps at the element width. */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x000003e0U | 0x1fU);
        int elem_bytes = 0;
        if (fixed == 0x0e31b800U) elem_bytes = 1;
        else if (fixed == 0x0e71b800U) elem_bytes = 2;
        else if (fixed == 0x0eb1b800U) elem_bytes = 4;
        if (elem_bytes) {
            int q = (insn >> 30) & 1;
            int vec_bytes = q ? 16 : 8;
            int count = vec_bytes / elem_bytes;
            int elem_bits = elem_bytes * 8;
            uint64_t mask = elem_bytes == 4 ? 0xffffffffULL :
                            ((1ULL << elem_bits) - 1);
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t sum = 0;
            for (int i = 0; i < count; i++) {
                int bit = i * elem_bits;
                uint64_t v = (c->v[rn][bit >> 6] >> (bit & 63)) & mask;
                sum = (sum + v) & mask;
            }
            c->v[rd][0] = sum;
            c->v[rd][1] = 0;
            return;
        }
    }

    /* ---------- ASIMD ADDP (scalar pairwise) ---------- */
    /* addp d0, v0.2d = 0x5ef1b800.  Dd = Vn.d[0] + Vn.d[1] mod 2^64;
     * the only integer scalar pairwise form. */
    if ((insn & 0xFFFFFC00U) == 0x5EF1B800U) {
        int rn = (insn >> 5) & 0x1f;
        int rd = insn & 0x1f;
        c->v[rd][0] = c->v[rn][0] + c->v[rn][1];
        c->v[rd][1] = 0;
        return;
    }

    /* ---------- ASIMD CNT (population count per byte) ---------- */
    /* cnt.8b v0, v0 = 0x0e205800; cnt.16b v0, v0 = 0x4e205800. */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x000003e0U | 0x1fU);
        if (fixed == 0x0e205800U) {
            int count = ((insn >> 30) & 1) ? 16 : 8;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < count; i++) {
                uint64_t byte = (c->v[rn][i >> 3] >> ((i & 7) * 8)) & 0xff;
                unsigned bits = 0;
                while (byte) {
                    bits += (unsigned)(byte & 1);
                    byte >>= 1;
                }
                if (i < 8) r0 |= (uint64_t)bits << (i * 8);
                else       r1 |= (uint64_t)bits << ((i - 8) * 8);
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = (count == 16) ? r1 : 0;
            return;
        }
    }

    /* ---------- ASIMD REV16 / REV32 / REV64 ---------- */
    /* Two-register misc: reverses the order of elements inside each
     * 16/32/64-bit container.  rev64.2s v0,v0 = 0x0ea00800,
     * rev32.8b = 0x2e200800, rev16.8b = 0x0e201800 (Q in bit30,
     * element size in bits23:22). */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x00c00000U |
                                  0x000003e0U | 0x1fU);
        int rev_bits = 0;
        if      (fixed == 0x0e200800U) rev_bits = 64;
        else if (fixed == 0x2e200800U) rev_bits = 32;
        else if (fixed == 0x0e201800U) rev_bits = 16;
        if (rev_bits) {
            int size = (insn >> 22) & 3;
            int q = (insn >> 30) & 1;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            int elem_bits = 8 << size;
            int max_size = rev_bits == 16 ? 0 : rev_bits == 32 ? 1 : 2;
            if (size > max_size || elem_bits > rev_bits) {
                unknown_insn(c, insn, pc, "bad REV arrangement");
                return;
            }
            int vec_bits = q ? 128 : 64;
            int epc = rev_bits / elem_bits;      /* elements per container */
            int ncont = vec_bits / rev_bits;
            uint64_t mask = elem_bits == 32 ? 0xffffffffULL :
                            ((1ULL << elem_bits) - 1);
            uint64_t r0 = 0, r1 = 0;
            for (int cont = 0; cont < ncont; cont++) {
                for (int p = 0; p < epc; p++) {
                    int src = cont * epc + (epc - 1 - p);
                    int dst = cont * epc + p;
                    int sb = src * elem_bits, db = dst * elem_bits;
                    uint64_t v = (c->v[rn][sb >> 6] >> (sb & 63)) & mask;
                    if (db < 64) r0 |= v << (db & 63);
                    else         r1 |= v << (db & 63);
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = q ? r1 : 0;
            return;
        }
    }

    /* ---------- ASIMD UADDLV (unsigned sum across bytes) ---------- */
    /* uaddlv.8b h0, v0 = 0x2e303800; uaddlv.16b h0, v0 = 0x6e303800. */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x000003e0U | 0x1fU);
        if (fixed == 0x2e303800U) {
            int count = ((insn >> 30) & 1) ? 16 : 8;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint32_t sum = 0;
            for (int i = 0; i < count; i++)
                sum += (uint32_t)((c->v[rn][i >> 3] >> ((i & 7) * 8)) & 0xff);
            c->v[rd][0] = sum;
            c->v[rd][1] = 0;
            return;
        }
    }

    /* ---------- ASIMD pairwise long (ADDLP/ADALP) ---------- */
    /* uadalp v0.2d, v4.4s = 0x6ea06880; sadalp = 0x4ea06880;
     * uaddlp v0.2d, v4.4s = 0x6ea02880; uadalp v0.4s, v4.8h =
     * 0x6e606880; uadalp v0.8h, v4.16b = 0x6e206880.
     * Adjacent pairs of Vn elements are widened to double width and
     * (for ADALP) accumulated into Vd; ADDLP overwrites.  U selects
     * unsigned, opcode[15:12] 0010=ADDLP / 0110=ADALP. */
    if ((insn & 0x9F3F0C00U) == 0x0E200800U) {
        int opc = (insn >> 12) & 0xf;
        if (opc == 0x2 || opc == 0x6) {
            int accum = (opc == 0x6);
            int uns = (insn >> 29) & 1;
            int size = (insn >> 22) & 3;
            int src_bytes = 1 << size;
            int src_bits = src_bytes * 8;
            int q = (insn >> 30) & 1;
            int src_count = ((q ? 16 : 8) >> size);
            int pairs = src_count / 2;
            int dst_bytes = src_bytes * 2;
            uint64_t src_mask = src_bytes == 8 ? ~0ULL :
                                ((1ULL << src_bits) - 1);
            uint64_t dst_mask = dst_bytes == 8 ? ~0ULL :
                                ((1ULL << (dst_bytes * 8)) - 1);
            int64_t src_sign = 1LL << (src_bits - 1);
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            for (int i = 0; i < pairs; i++) {
                uint64_t sum = 0;
                for (int k = 0; k < 2; k++) {
                    int idx = i * 2 + k;
                    int bit = idx * src_bits;
                    uint64_t e = (c->v[rn][bit >> 6] >> (bit & 63)) &
                                 src_mask;
                    if (!uns && (e & src_sign))
                        e |= ~src_mask;      /* sign-extend */
                    sum += e;
                }
                /* destination element i is dst_bytes wide and never
                 * straddles a 64-bit half (dst_bytes <= 8) */
                int dbit = i * dst_bytes * 8;
                int dhalf = dbit >> 6;
                int dshift = dbit & 63;
                uint64_t old = ((dhalf ? c->v[rd][1] : c->v[rd][0]) >>
                                dshift) & dst_mask;
                uint64_t val = accum ? (old + (sum & dst_mask)) & dst_mask
                                     : sum & dst_mask;
                if (dhalf) c->v[rd][1] = (c->v[rd][1] &
                                          ~(dst_mask << dshift)) |
                                         (val << dshift);
                else       c->v[rd][0] = (c->v[rd][0] &
                                          ~(dst_mask << dshift)) |
                                         (val << dshift);
            }
            return;
        }
    }

    /* ---------- ASIMD ADD/SUB (three registers, per element) ---------- */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U | 0x00c00000U);
        if (fixed == 0x0e208400U || fixed == 0x2e208400U) {
            int is_sub = (fixed == 0x2e208400U);
            int size = (insn >> 22) & 3;
            int width = 1 << size;
            int q = (insn >> 30) & 1;
            int count = ((q ? 16 : 8) >> size);
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t element_mask = size == 3 ? ~0ULL :
                                    ((1ULL << (width * 8)) - 1);
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < count; i++) {
                int bit = i * width * 8;
                int half = bit >> 6;
                int shift = bit & 63;
                uint64_t a = ((half ? c->v[rn][1] : c->v[rn][0]) >> shift) &
                             element_mask;
                uint64_t b = ((half ? c->v[rm][1] : c->v[rm][0]) >> shift) &
                             element_mask;
                uint64_t r = (is_sub ? a - b : a + b) & element_mask;
                if (r) {
                    if (half) r1 |= r << shift;
                    else      r0 |= r << shift;
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- ASIMD XTN (vector narrowing, low half) ---------- */
    {
        uint32_t fixed = insn & ~(0x000003e0U | 0x1fU | 0x40000000U |
                                  0x00c00000U);
        if (fixed == 0x0e212800U) {
            int size = (insn >> 22) & 3;
            int q = (insn >> 30) & 1;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            if (q) {
                unknown_insn(c, insn, pc, "unsupported XTN2 form");
                return;
            }
            int src_width = 2 << size;       /* 2, 4, or 8 bytes */
            int dst_width = 1 << size;       /* 1, 2, or 4 bytes */
            int count = 8 >> size;
            uint64_t result = 0;
            for (int i = 0; i < count; i++) {
                int src_bit = i * src_width * 8;
                int src_half = src_bit >> 6;
                int src_shift = src_bit & 63;
                uint64_t src_mask = src_width == 8 ? ~0ULL :
                                    ((1ULL << (src_width * 8)) - 1);
                uint64_t value = ((src_half ? c->v[rn][1] : c->v[rn][0]) >>
                                  src_shift) & src_mask;
                value &= (1ULL << (dst_width * 8)) - 1;
                result |= value << (i * dst_width * 8);
            }
            c->v[rd][0] = result;
            c->v[rd][1] = 0;
            return;
        }
    }

    /* ---------- ASIMD USHL (variable unsigned shift left) ---------- */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U | 0x00c00000U);
        if (fixed == 0x2e204400U) {
            int size = (insn >> 22) & 3;
            int width = 1 << size;
            int q = (insn >> 30) & 1;
            int count = ((q ? 16 : 8) >> size);
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t element_mask = size == 3 ? ~0ULL :
                                    ((1ULL << (width * 8)) - 1);
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < count; i++) {
                int bit = i * width * 8;
                int half = bit >> 6;
                int shift = bit & 63;
                uint64_t a = ((half ? c->v[rn][1] : c->v[rn][0]) >> shift) &
                             element_mask;
                uint64_t amount = ((half ? c->v[rm][1] : c->v[rm][0]) >> shift) &
                                  element_mask;
                uint64_t r = amount >= (unsigned)(width * 8) ? 0 :
                             ((a << amount) & element_mask);
                if (r) {
                    if (half) r1 |= r << shift;
                    else      r0 |= r << shift;
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- ASIMD DUP (general register to vector) ---------- */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U);
        if (fixed == 0x0e000c00U) {
            int code = (insn >> 16) & 0x1f; /* bytes per element: 1,2,4,8 */
            int q = (insn >> 30) & 1;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t value = cpu_get_reg(c, rn, 0);
            uint64_t pattern;
            if (code == 1)
                pattern = 0x0101010101010101ULL * (value & 0xff);
            else if (code == 2)
                pattern = 0x0001000100010001ULL * (value & 0xffff);
            else if (code == 4)
                pattern = 0x0000000100000001ULL * (value & 0xffffffffULL);
            else if (code == 8)
                pattern = value;
            else {
                unknown_insn(c, insn, pc, "bad DUP element size");
                return;
            }
            c->v[rd][0] = pattern;
            c->v[rd][1] = (q && code != 8) ? pattern : (q ? value : 0);
            return;
        }
    }

    /* ---------- ASIMD compare across registers ---------- */
    /* CMEQ/CMHI/CMHS (unsigned) and CMGE/CMGT (signed).  Size is
     * bits [23:22], Q selects the full 128-bit vector, and each result
     * element is all ones or all zeroes. */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U | 0x00c00000U);
        int kind = -1;       /* 0=greater, 1=greater-or-equal, 2=equal */
        int is_signed = 0;
        if (fixed == 0x2e203400U)      kind = 0; /* CMHI */
        else if (fixed == 0x0e203400U) { kind = 0; is_signed = 1; } /* CMGT */
        else if (fixed == 0x2e203c00U) kind = 1; /* CMHS */
        else if (fixed == 0x0e203c00U) { kind = 1; is_signed = 1; } /* CMGE */
        else if (fixed == 0x2e208c00U) kind = 2; /* CMEQ */
        if (kind >= 0) {
            int size = (insn >> 22) & 3;
            int width = 1 << size;             /* bytes per element */
            int count = (((insn >> 30) & 1) ? 16 : 8) >> size;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t r0 = 0, r1 = 0;
            uint64_t element_mask = size == 3 ? ~0ULL :
                                    ((1ULL << (width * 8)) - 1);
            for (int i = 0; i < count; i++) {
                int bit = i * width * 8;
                int half = bit >> 6;
                int shift = bit & 63;
                uint64_t a = (half ? c->v[rn][1] : c->v[rn][0]) >> shift;
                uint64_t b = (half ? c->v[rm][1] : c->v[rm][0]) >> shift;
                a &= element_mask;
                b &= element_mask;
                int take;
                if (kind == 2) {
                    take = a == b;
                } else if (is_signed) {
                    if (size < 3) {
                        uint64_t sign = 1ULL << (width * 8 - 1);
                        if (a & sign) a |= ~element_mask;
                        if (b & sign) b |= ~element_mask;
                    }
                    int64_t sa = (int64_t)a, sb = (int64_t)b;
                    take = kind == 0 ? sa > sb : sa >= sb;
                } else {
                    take = kind == 0 ? a > b : a >= b;
                }
                if (take) {
                    if (half) r1 |= element_mask << shift;
                    else      r0 |= element_mask << shift;
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- ASIMD compare with zero (immediate) ---------- */
    /* CMEQ/CMGE/CMGT/CMLE/CMLT (immediate).  Encoding:
     *   0 Q U 01110 size 100000 opc(6) Vn Vd
     * There is no immediate field: the assembler only accepts #0, so
     * every element is compared against zero (signed for the
     * relational ops, per the architecture). */
    {
        uint32_t fixed = insn & 0x9F3F0000U;
        if (fixed == 0x0E200000U) {
            uint32_t opc = (insn >> 10) & 0x3F;
            int U = (insn >> 29) & 1;
            int kind = -1;      /* 0=eq,1=gt,2=ge,3=lt,4=le */
            if (opc == 0x22) kind = U ? 2 : 1;   /* CMGT / CMGE */
            else if (opc == 0x26) kind = U ? 4 : 0; /* CMEQ / CMLE */
            else if (opc == 0x2A && !U) kind = 3;   /* CMLT */
            if (kind >= 0) {
                int size = (insn >> 22) & 3;
                int width = 1 << size;             /* bytes per element */
                int count = (((insn >> 30) & 1) ? 16 : 8) >> size;
                int rn = (insn >> 5) & 0x1f;
                int rd = insn & 0x1f;
                uint64_t element_mask = size == 3 ? ~0ULL :
                                        ((1ULL << (width * 8)) - 1);
                uint64_t sign_bit = 1ULL << (width * 8 - 1);
                uint64_t r0 = 0, r1 = 0;
                for (int i = 0; i < count; i++) {
                    int bit = i * width * 8;
                    int half = bit >> 6;
                    int shift = bit & 63;
                    uint64_t a = (half ? c->v[rn][1] : c->v[rn][0]) >> shift;
                    a &= element_mask;
                    /* sign-extend for relational compares */
                    int64_t sa;
                    if (width < 8) {
                        sa = (a & sign_bit) ? (int64_t)(a | ~element_mask)
                                            : (int64_t)a;
                    } else {
                        sa = (int64_t)a;
                    }
                    int take;
                    switch (kind) {
                    case 0: take = (a == 0); break;
                    case 1: take = (sa > 0); break;
                    case 2: take = (sa >= 0); break;
                    case 3: take = (sa < 0); break;
                    default: take = (sa <= 0); break;
                    }
                    if (take) {
                        if (half) r1 |= element_mask << shift;
                        else      r0 |= element_mask << shift;
                    }
                }
                c->v[rd][0] = r0;
                c->v[rd][1] = r1;
                return;
            }
        }
    }

    /* ---------- ASIMD across-lane byte min/max ---------- */
    {
        uint32_t fixed = insn & ~(0x000003e0U | 0x1fU);
        int is_min = (fixed == 0x6e31a800U || fixed == 0x2e31a800U);
        int is_max = (fixed == 0x6e30a800U || fixed == 0x2e30a800U);
        if (is_min || is_max) {
            int count = (fixed == 0x6e31a800U || fixed == 0x6e30a800U) ? 16 : 8;
            int src = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint8_t result = is_min ? 0xff : 0;
            for (int i = 0; i < count; i++) {
                uint8_t v = (uint8_t)(c->v[src][i >> 3] >> ((i & 7) * 8));
                if ((is_min && v < result) || (is_max && v > result))
                    result = v;
            }
            c->v[rd][0] = result;
            c->v[rd][1] = 0;
            return;
        }
    }

    /* ---------- ASIMD bitwise three-register operations ---------- */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U);
        int op = -1;
        if (fixed == 0x0ea01c00U) op = 0;       /* ORR */
        else if (fixed == 0x2e201c00U) op = 1;  /* EOR */
        else if (fixed == 0x0e201c00U) op = 2;  /* AND */
        else if (fixed == 0x0e601c00U) op = 3;  /* BIC */
        else if (fixed == 0x0ee01c00U) op = 4;  /* ORN */
        if (op >= 0) {
            int q = (insn >> 30) & 1;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t a0 = c->v[rn][0], b0 = c->v[rm][0];
            uint64_t a1 = c->v[rn][1], b1 = c->v[rm][1];
            uint64_t r0, r1 = 0;
            switch (op) {
            case 0: r0 = a0 | b0; r1 = a1 | b1; break;
            case 1: r0 = a0 ^ b0; r1 = a1 ^ b1; break;
            case 2: r0 = a0 & b0; r1 = a1 & b1; break;
            case 3: r0 = a0 & ~b0; r1 = a1 & ~b1; break;
            default: r0 = a0 | ~b0; r1 = a1 | ~b1; break;
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = q ? r1 : 0;
            return;
        }
    }

    /* ---------- ASIMD BIT/BIF (bit select) ---------- */
    /* bit v0,v1,v2 = (v1 & v2) | (old_v0 & ~v2);
     * bif v0,v1,v2 = (old_v0 & v2) | (v1 & ~v2). */
    {
        uint32_t fixed = insn & ~(0x001f0000U | 0x000003e0U | 0x1fU |
                                  0x40000000U);
        if (fixed == 0x2ea01c00U || fixed == 0x2ee01c00U ||
            fixed == 0x2e601c00U) {
            int is_bif = (fixed == 0x2ee01c00U);
            int is_bsl = (fixed == 0x2e601c00U);
            int q = (insn >> 30) & 1;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t old0 = c->v[rd][0], old1 = c->v[rd][1];
            uint64_t n0 = c->v[rn][0], n1 = c->v[rn][1];
            uint64_t m0 = c->v[rm][0], m1 = c->v[rm][1];
            if (is_bsl) {
                /* mask is the destination's old value */
                c->v[rd][0] = (n0 & old0) | (m0 & ~old0);
                c->v[rd][1] = q ? ((n1 & old1) | (m1 & ~old1)) : 0;
            } else if (is_bif) {
                c->v[rd][0] = (old0 & m0) | (n0 & ~m0);
                c->v[rd][1] = q ? ((old1 & m1) | (n1 & ~m1)) : 0;
            } else {
                c->v[rd][0] = (n0 & m0) | (old0 & ~m0);
                c->v[rd][1] = q ? ((n1 & m1) | (old1 & ~m1)) : 0;
            }
            return;
        }
    }

    /* ---------- ASIMD ORR/BIC (vector, immediate) ---------- */
    /* Modified-immediate logical group: bit31=0, bits[28:24]=01111,
     * bits[23:19]=0, bit12=1, bits[11:10]=01.  bit29 selects ORR(0)
     * or BIC(1); cmode=bits[15:12] picks element size and LSL shift:
     *   cmode 0xx1 -> 32-bit lanes, shift = cmode<2:1>*8
     *   cmode 10x1 -> 16-bit lanes, shift = cmode<1>*8            */
    {
        if ((insn & 0x9ff81c00U) == 0x0f001400U) {
            int cmode = (insn >> 12) & 0xf;
            int is_bic = (insn >> 29) & 1;
            int q = (insn >> 30) & 1;
            int rd = insn & 0x1f;
            uint32_t imm8 = ((insn >> 16) & 7) << 5 | ((insn >> 5) & 0x1f);
            int esize, shift;
            uint64_t lane;
            if ((cmode & 0x9) == 0x1) {
                esize = 32;
                shift = ((cmode >> 1) & 3) * 8;
                lane = ((uint64_t)imm8 << shift) & 0xffffffffULL;
            } else if ((cmode & 0xd) == 0x9) {
                esize = 16;
                shift = ((cmode >> 1) & 1) * 8;
                lane = ((uint64_t)imm8 << shift) & 0xffffULL;
            } else {
                unknown_insn(c, insn, pc, "bad ORR/BIC vector immediate cmode");
                return;
            }
            int nlanes = (q ? 128 : 64) / esize;
            int per_half = 64 / esize;
            uint64_t mask = esize == 32 ? 0xffffffffULL : 0xffffULL;
            uint64_t r0 = c->v[rd][0], r1 = q ? c->v[rd][1] : 0;
            for (int i = 0; i < nlanes; i++) {
                int half = i / per_half;
                int sh = (i % per_half) * esize;
                uint64_t *src = half ? &r1 : &r0;
                uint64_t e = (*src >> sh) & mask;
                e = is_bic ? (e & ~lane) : (e | lane);
                e &= mask;
                *src = (*src & ~(mask << sh)) | (e << sh);
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- ASIMD MOVI (modified immediate) ---------- */
    /* imm8 occupies instruction bits [9:5] and [18:16]; Rd is [4:0].
     * For half/word vectors bits 14:13 encode the left shift. */
    {
        uint32_t fixed = insn & ~0x000703ffU;
        uint32_t base = fixed & ~0x00006000U;
        int is_byte = (fixed == 0x4f00e400U || fixed == 0x0f00e400U);
        int is_half = (base == 0x4f008400U || base == 0x0f008400U);
        int is_word = (base == 0x4f000400U || base == 0x0f000400U);
        int is_dword = (fixed == 0x6f00e400U || fixed == 0x2f00e400U);
        if (is_byte || is_half || is_word || is_dword) {
            uint32_t imm8 = ((insn >> 5) & 0x1f) |
                            (((insn >> 16) & 7) << 5);
            int rd = insn & 0x1f;
            int q = (insn >> 30) & 1;
            if (is_byte) {
                uint64_t pattern = 0x0101010101010101ULL * imm8;
                c->v[rd][0] = pattern;
                c->v[rd][1] = q ? pattern : 0;
                return;
            }
            if (is_half || is_word) {
                int shift = ((fixed >> 13) & 3) * 8;
                if (is_half && shift > 8) {
                    unknown_insn(c, insn, pc, "bad MOVI halfword shift");
                    return;
                }
                uint64_t pattern;
                if (is_half) {
                    uint16_t lane = (uint16_t)(imm8 << shift);
                    pattern = 0x0001000100010001ULL * lane;
                } else {
                    uint32_t lane = (uint32_t)(imm8 << shift);
                    pattern = (uint64_t)lane | ((uint64_t)lane << 32);
                }
                c->v[rd][0] = pattern;
                c->v[rd][1] = q ? pattern : 0;
                return;
            }
            /* cmode=1110: each imm8 bit enables one 0xff byte
             * (assembler-verified against movi d*, #imm forms). */
            {
                uint64_t pattern = 0;
                for (int b = 0; b < 8; b++)
                    if (imm8 & (1U << b))
                        pattern |= 0xffULL << (b * 8);
                c->v[rd][0] = pattern;
                c->v[rd][1] = q ? pattern : 0;
            }
            return;
        }
    }

    /* ---------- ASIMD three-register multiply group ---------- */
    /* MUL/MLA/MLS share the three-same layout; PMUL is the U=1,
     * opcode 10011 form and only exists for byte elements.  Element
     * products are truncated to the element width. */
    {
        uint32_t fixed = insn & ~(0x40000000U | 0x00c00000U | 0x001f0000U |
                                  0x000003e0U | 0x1fU);
        int op = -1;            /* 0=MUL 1=MLA 2=MLS 3=PMUL */
        if      (fixed == 0x0e209c00U) op = 0;
        else if (fixed == 0x0e209400U) op = 1;
        else if (fixed == 0x2e209400U) op = 2;
        else if (fixed == 0x2e209c00U) op = 3;
        if (op >= 0) {
            int size = (insn >> 22) & 3;
            int q = (insn >> 30) & 1;
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            if (size == 3 || (op == 3 && size != 0)) {
                unknown_insn(c, insn, pc, "bad multiply element size");
                return;
            }
            int width = 1 << size;                  /* bytes */
            int count = ((q ? 16 : 8) >> size);
            uint64_t element_mask = (1ULL << (width * 8)) - 1;
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < count; i++) {
                int bit = i * width * 8;
                int half = bit >> 6;
                int shift = bit & 63;
                uint64_t a = ((half ? c->v[rn][1] : c->v[rn][0]) >> shift) &
                             element_mask;
                uint64_t b = ((half ? c->v[rm][1] : c->v[rm][0]) >> shift) &
                             element_mask;
                uint64_t r;
                if (op == 3) {
                    /* carry-less multiply; keep the low byte */
                    uint32_t p = 0;
                    for (int j = 0; j < 8; j++)
                        if ((a >> j) & 1) p ^= (uint32_t)b << j;
                    r = p & element_mask;
                } else {
                    r = (a * b) & element_mask;
                    uint64_t acc = (half ? c->v[rd][1] : c->v[rd][0]) >>
                                   shift & element_mask;
                    if (op == 1) r = (r + acc) & element_mask;
                    else if (op == 2) r = (acc - r) & element_mask;
                }
                if (r) {
                    if (half) r1 |= r << shift;
                    else      r0 |= r << shift;
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = q ? r1 : 0;
            return;
        }
    }

    /* ---------- ASIMD PMULL (64x64 carry-less -> 128) ---------- */
    /* pmull v?.1q, v?.1d, v?.1d: polynomial multiply of the low
     * 64-bit element of each source into the full 128-bit result. */
    {
        uint32_t fixed = insn & ~0x001f03ffU;   /* Rm,Rn,Rd variable */
        if (fixed == 0x0ee0e000U) {
            int rm = (insn >> 16) & 0x1f;
            int rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t a = c->v[rn][0], b = c->v[rm][0];
            uint64_t r0 = 0, r1 = 0;
            for (int i = 0; i < 64; i++) {
                if ((a >> i) & 1) {
                    r0 ^= b << i;
                    if (i) r1 ^= b >> (64 - i);
                }
            }
            c->v[rd][0] = r0;
            c->v[rd][1] = r1;
            return;
        }
    }

    /* ---------- FMOV scalar general <-> SIMD ---------- */
    {
        uint32_t fixed = insn & 0xfffffc00U;
        if (fixed == 0x1e260000U || fixed == 0x1e270000U ||
            fixed == 0x9e660000U || fixed == 0x9e670000U) {
            int is64 = (fixed == 0x9e660000U || fixed == 0x9e670000U);
            int to_general = (fixed == 0x1e260000U || fixed == 0x9e660000U);
            int r = insn & 0x1f;
            int other = (insn >> 5) & 0x1f;
            if (to_general) {
                uint64_t val = c->v[other][0];
                if (!is64) val &= 0xffffffffULL;
                cpu_set_reg(c, r, val, 0);
            } else {
                uint64_t val = cpu_get_reg(c, other, 0);
                if (!is64) val &= 0xffffffffULL;
                c->v[r][0] = val;
                c->v[r][1] = 0;
            }
            return;
        }
    }

    /* ---------- FMOV general <-> SIMD ---------- */
    if ((insn & 0x1FAFFC00) == 0x1C270000) {
        int type64 = (insn >> 22) & 1;
        int to_simd = (insn >> 20) & 1;
        int rn = (insn >> 5) & 0x1f;
        int vd = insn & 0x1f;
        if (to_simd) {
            if (type64) c->v[vd][0] = cpu_get_reg(c, rn, 0);
            else        c->v[vd][0] = cpu_get_reg(c, rn, 0) & 0xFFFFFFFFULL;
        } else {
            if (type64) cpu_set_reg(c, rn, c->v[vd][0], 0);
            else        cpu_set_reg(c, rn, c->v[vd][0] & 0xFFFFFFFFULL, 0);
        }
        return;
    }

    /* ---------- scalar floating-point ---------- */
    /* All scalar FP lives under bits[28:24]=11110 with bit30=0
     * (vector forms use 0x0e/0x4e/0x2e/0x6e tops). */
    if (((insn >> 24) & 0x1f) == 0x1e && ((insn >> 30) & 1) == 0) {
        int ftype = (insn >> 22) & 3;
        int f_bad = (ftype == 2);

        /* FP data-processing (2 source): bits[11:10]=10, bit21=1 */
        if (!f_bad && (insn & 0x1f200c00U) == 0x1e200800U) {
            int opc = (insn >> 12) & 0xf;
            int rm = (insn >> 16) & 0x1f, rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            double a = fp_val(c, rn, ftype), b = fp_val(c, rm, ftype), r;
            switch (opc) {
            case 0:  r = a * b; break;                    /* FMUL */
            case 1:  r = a / b; break;                    /* FDIV */
            case 2:  r = a + b; break;                    /* FADD */
            case 3:  r = a - b; break;                    /* FSUB */
            case 4:  r = (isnan(a) || isnan(b)) ? NAN : fmax(a, b); break;
            case 5:  r = (isnan(a) || isnan(b)) ? NAN : fmin(a, b); break;
            case 6:  r = fmax(a, b); break;               /* FMAXNM: numeric wins */
            case 7:  r = fmin(a, b); break;               /* FMINNM */
            case 8:  r = -(a * b); break;                 /* FNMUL */
            default: unknown_insn(c, insn, pc, "bad FP 2-source opcode"); return;
            }
            fp_store(c, rd, ftype, r);
            return;
        }

        /* FP conditional select: bits[11:10]=11, bit21=1 */
        if (!f_bad && (insn & 0x1f200c00U) == 0x1e200c00U) {
            int cond = (insn >> 12) & 0xf;
            int rm = (insn >> 16) & 0x1f, rn = (insn >> 5) & 0x1f;
            int rd = insn & 0x1f;
            uint64_t raw = cpu_cond_holds(c, cond) ? fp_raw(c, rn, ftype)
                                                   : fp_raw(c, rm, ftype);
            c->v[rd][0] = raw;
            c->v[rd][1] = 0;
            return;
        }

        /* FP compare: bits[11:10]=00 -> FCMP(=2 at [15:12]); =01 -> FCCMP */
        if (!f_bad && (insn & 0x1f200c00U) == 0x1e200000U &&
            ((insn >> 12) & 0xf) == 2) {
            int rn = (insn >> 5) & 0x1f;
            int zero = (insn & 0x1f) == 8;    /* #0.0 form sets Rd field */
            int rm = (insn >> 16) & 0x1f;
            double a = fp_val(c, rn, ftype);
            double b = zero ? 0.0 : fp_val(c, rm, ftype);
            int cmpe = (insn >> 4) & 1;
            if (cmpe && !(isnan(a) || isnan(b))) {
                /* FCMPE raises invalid on SNaN; we have no exceptions */
            }
            fp_compare(c, a, b);
            return;
        }
        if (!f_bad && (insn & 0x1f200c00U) == 0x1e200400U) {
            int cond = (insn >> 12) & 0xf;
            int cmpe = (insn >> 4) & 1;
            uint32_t nzcv = insn & 0xf;
            int rn = (insn >> 5) & 0x1f;
            int rm = (insn >> 16) & 0x1f;
            double a = fp_val(c, rn, ftype);
            double b = fp_val(c, rm, ftype);
            if (cpu_cond_holds(c, cond)) fp_compare(c, a, b);
            else fp_set_nzcv(c, (nzcv >> 3) & 1, (nzcv >> 2) & 1,
                             (nzcv >> 1) & 1, nzcv & 1);
            (void)cmpe;
            return;
        }

        /* FP 1-source: bits[14:10]=10000, bit21=1 */
        if (!f_bad && (insn & 0x1f207c00U) == 0x1e204000U) {
            int opc = (insn >> 15) & 0x3f;
            int rn = (insn >> 5) & 0x1f, rd = insn & 0x1f;
            double a = fp_val(c, rn, ftype);
            int dst;
            switch (opc) {
            case 0:  fp_store(c, rd, ftype, a); return;      /* FMOV reg */
            case 1:  fp_store(c, rd, ftype, fabs(a)); return;/* FABS */
            case 2:  fp_store(c, rd, ftype, -a); return;     /* FNEG */
            case 3:  fp_store(c, rd, ftype, sqrt(a)); return;/* FSQRT */
            case 4:  dst = 0; break;                         /* FCVT -> single */
            case 5:  dst = 1; break;                         /* FCVT -> double */
            case 7:  dst = 3; break;                         /* FCVT -> half */
            case 8:  fp_store(c, rd, ftype, rint(a)); return;       /* FRINTN */
            case 9:  fp_store(c, rd, ftype, ceil(a)); return;       /* FRINTP */
            case 10: fp_store(c, rd, ftype, floor(a)); return;      /* FRINTM */
            case 11: fp_store(c, rd, ftype, trunc(a)); return;      /* FRINTZ */
            case 12: fp_store(c, rd, ftype, round(a)); return;      /* FRINTA */
            default: unknown_insn(c, insn, pc, "bad FP 1-source opcode"); return;
            }
            fp_store(c, rd, dst, a);
            return;
        }

        /* FP <-> integer / FMOV general: bit21=1, bits[15:10]=0 */
        if (!f_bad && (insn & 0x1f20fc00U) == 0x1e200000U) {
            int sf = (insn >> 31) & 1;
            int rmode = (insn >> 19) & 3;
            int opc = (insn >> 16) & 7;
            int rn = (insn >> 5) & 0x1f, rd = insn & 0x1f;
            if (opc == 2 || opc == 3) {          /* SCVTF / UCVTF */
                uint64_t iv = cpu_get_reg(c, rn, 0);
                double d;
                if (opc == 2)
                    d = sf ? (double)(int64_t)iv : (double)(int32_t)(uint32_t)iv;
                else
                    d = sf ? (double)iv : (double)(uint32_t)iv;
                fp_store(c, rd, ftype, d);
                return;
            }
            if (opc <= 1 || (opc >= 4 && opc <= 5)) {
                /* FCVT[rm]S/U and FCVTAS/AU: float -> int */
                int unsign = opc & 1;
                int rm2 = rmode;
                if (opc >= 4) rm2 = 4;            /* ties away */
                uint64_t res = fp_to_int(fp_val(c, rn, ftype),
                                         rm2, unsign, sf);
                cpu_set_reg(c, rd, sf ? res : res & 0xffffffffULL, 0);
                return;
            }
            if (opc == 6) {                       /* FMOV scalar -> general */
                uint64_t v = fp_raw(c, rn, ftype);
                cpu_set_reg(c, rd, sf ? v : v & 0xffffffffULL, 0);
                return;
            }
            if (opc == 7) {                       /* FMOV general -> scalar */
                uint64_t v = cpu_get_reg(c, rn, 0);
                if (!sf) v &= 0xffffffffULL;
                if (ftype == 0) v &= 0xffffffffULL;
                else if (ftype == 3) v &= 0xffffULL;
                c->v[rd][0] = v;
                c->v[rd][1] = 0;
                return;
            }
            unknown_insn(c, insn, pc, "bad FP convert opcode");
            return;
        }

        /* FMOV scalar, immediate: imm8 at [20:13], bits[12:10]=100 */
        if (!f_bad && (insn & 0xff201fe0U) == 0x1e201000U &&
            ((insn >> 5) & 0x1f) == 0) {
            uint32_t imm8 = (insn >> 13) & 0xff;
            int rd = insn & 0x1f;
            c->v[rd][0] = fp_imm_bits(imm8, ftype);
            c->v[rd][1] = 0;
            return;
        }
    }

    unknown_insn(c, insn, pc, "unrecognized opcode");
}

/* ------------------------------------------------------------------ */
/* load/store single                                                   */
/* ------------------------------------------------------------------ */

static void do_load_store(cpu_t *c, uint32_t insn, uint64_t pc)
{
    int size = (insn >> 30) & 3;
    int opc = (insn >> 22) & 3;
    int is_simd = (insn >> 26) & 1;
    int bit24 = (insn >> 24) & 1;
    int bit21 = (insn >> 21) & 1;
    int rt = insn & 0x1f;
    int rn = (insn >> 5) & 0x1f;
    int is_ldr, access;
    /* PRFM (register/immediate forms): size=11, opc=10 — a hint with
     * no architectural memory access; must never fault. */
    if (!((insn >> 26) & 1) && size == 3 && opc == 2)
        return;
    uint64_t addr;
    uint64_t writeback_addr = 0;
    int writeback = 0;

    if (is_simd) {
        if (size == 0) access = (opc & 2) ? 16 : 1;
        else access = 1 << size;
        is_ldr = opc & 1;
    } else {
        access = 1 << size;
        is_ldr = (opc == 1 || opc >= 2);
    }

    if (bit24) {                                        /* unsigned imm12 */
        uint64_t imm12 = (insn >> 10) & 0xfff;
        addr = cpu_get_reg(c, rn, 1) + imm12 * access;
    } else if (bit21) {                                 /* register offset */
        int option = (insn >> 13) & 7;
        int S = (insn >> 12) & 1;
        uint64_t off = extend_reg(cpu_get_reg(c, (insn >> 16) & 0x1f, 0),
                                  option, 64);
        int shift = S ? ctz64(access) : 0;
        addr = cpu_get_reg(c, rn, 1) + (off << shift);
    } else {                                            /* imm9 modes */
        int32_t imm9 = (insn >> 12) & 0x1ff;
        if (imm9 & 0x100) imm9 |= ~0x1ff;
        int mode2 = (insn >> 10) & 3;
        uint64_t base = cpu_get_reg(c, rn, 1);
        int64_t offset = (int64_t)imm9;
        if (mode2 == 1) {                               /* post-index */
            addr = base;                                /* access old base */
            writeback_addr = base + offset;
            writeback = 1;
        } else if (mode2 == 3) {                        /* pre-index */
            addr = base + offset;
            writeback_addr = addr;
            writeback = 1;
        } else if (mode2 == 0) {                        /* unscaled offset */
            addr = base + offset;
        } else {
            unknown_insn(c, insn, pc, "bad imm9 mode");
            return;
        }
    }

    int fault = 0;
    if (!is_simd) {
        if (!is_ldr) {                                  /* STR */
            if (opc != 0) { unknown_insn(c, insn, pc, "bad store opc"); return; }
            uint64_t v = cpu_get_reg(c, rt, 0);
            uint64_t m = (access == 8) ? ~0ULL : ((1ULL << (access * 8)) - 1);
            cpu_st_va(c, addr, access, v & m, &fault);
        } else if (opc == 1) {                          /* LDR */
            uint64_t v = cpu_ld_va(c, addr, access, &fault);
            if (access == 8) cpu_set_reg(c, rt, v, 0);
            else cpu_set_reg(c, rt, v & ((1ULL << (access * 8)) - 1), 0);
        } else {                                        /* LDRSB/H/SW */
            uint64_t v = cpu_ld_va(c, addr, access, &fault);
            int from_bits = access * 8;
            int to_bits = (opc == 2) ? 64 : 32;
            uint64_t fmask = (from_bits >= 64) ? ~0ULL : ((1ULL << from_bits) - 1);
            uint64_t tmask = (to_bits >= 64) ? ~0ULL : ((1ULL << to_bits) - 1);
            v &= fmask;
            if (from_bits < to_bits && ((v >> (from_bits - 1)) & 1))
                v |= ~fmask & tmask;
            cpu_set_reg(c, rt, v & tmask, 0);
        }
    } else {
        if (is_ldr) {
            if (access == 16) {
                c->v[rt][0] = cpu_ld_va(c, addr, 8, &fault);
                c->v[rt][1] = cpu_ld_va(c, addr + 8, 8, &fault);
            } else if (access == 8) {
                c->v[rt][0] = cpu_ld_va(c, addr, 8, &fault);
            } else {
                c->v[rt][0] = cpu_ld_va(c, addr, access, &fault);
            }
        } else {
            if (access == 16) {
                cpu_st_va(c, addr, 8, c->v[rt][0], &fault);
                cpu_st_va(c, addr + 8, 8, c->v[rt][1], &fault);
            } else if (access == 8) {
                cpu_st_va(c, addr, 8, c->v[rt][0], &fault);
            } else {
                uint64_t m = (1ULL << (access * 8)) - 1;
                cpu_st_va(c, addr, access, c->v[rt][0] & m, &fault);
            }
        }
    }
    if (writeback)
        cpu_set_reg(c, rn, writeback_addr, 1);
    (void)fault;
}

/* ------------------------------------------------------------------ */
/* pair load/store                                                     */
/* ------------------------------------------------------------------ */

static void do_pair(cpu_t *c, uint32_t insn, uint64_t pc)
{
    int V = (insn >> 26) & 1;
    int opc = (insn >> 30) & 3;
    int bit24 = (insn >> 24) & 1;
    int bit23 = (insn >> 23) & 1;
    int load = (insn >> 22) & 1;
    int rt = insn & 0x1f;
    int rt2 = (insn >> 10) & 0x1f;
    int rn = (insn >> 5) & 0x1f;

    int access;
    if (!V) access = (opc == 0 || opc == 1) ? 4 : 8;
    else access = (opc == 0) ? 4 : (opc == 1) ? 8 : 16;

    int64_t imm7 = sext((insn >> 15) & 0x7f, 7);
    int64_t offset = imm7 * access;

    uint64_t base = cpu_get_reg(c, rn, 1);
    uint64_t addr;
    int writeback = 0;
    if (!bit23) {                       /* signed offset */
        addr = base + offset;
    } else if (bit24) {                 /* pre-index */
        addr = base + offset;
        writeback = 1;
    } else {                            /* post-index */
        addr = base;
        writeback = 1;
    }

    int fault = 0;
    if (!V) {
        if (load) {
            uint64_t v1 = cpu_ld_va(c, addr, access, &fault);
            uint64_t v2 = cpu_ld_va(c, addr + access, access, &fault);
            if (access == 8) {
                cpu_set_reg(c, rt, v1, 0);
                cpu_set_reg(c, rt2, v2, 0);
            } else if (opc == 1) {                  /* LDPSW: sign-extend */
                cpu_set_reg(c, rt, (uint64_t)sext(v1 & 0xFFFFFFFFULL, 32), 0);
                cpu_set_reg(c, rt2, (uint64_t)sext(v2 & 0xFFFFFFFFULL, 32), 0);
            } else {
                cpu_set_reg(c, rt, v1 & 0xFFFFFFFFULL, 0);
                cpu_set_reg(c, rt2, v2 & 0xFFFFFFFFULL, 0);
            }
        } else {
            uint64_t v1 = cpu_get_reg(c, rt, 0);
            uint64_t v2 = cpu_get_reg(c, rt2, 0);
            if (access == 4) { v1 &= 0xFFFFFFFFULL; v2 &= 0xFFFFFFFFULL; }
            cpu_st_va(c, addr, access, v1, &fault);
            cpu_st_va(c, addr + access, access, v2, &fault);
        }
    } else {
        if (load) {
            if (access == 16) {
                c->v[rt][0] = cpu_ld_va(c, addr, 8, &fault);
                c->v[rt][1] = cpu_ld_va(c, addr + 8, 8, &fault);
                c->v[rt2][0] = cpu_ld_va(c, addr + 16, 8, &fault);
                c->v[rt2][1] = cpu_ld_va(c, addr + 24, 8, &fault);
            } else if (access == 8) {
                c->v[rt][0] = cpu_ld_va(c, addr, 8, &fault);
                c->v[rt2][0] = cpu_ld_va(c, addr + 8, 8, &fault);
            } else {    /* 4 */
                c->v[rt][0] = cpu_ld_va(c, addr, 4, &fault);
                c->v[rt2][0] = cpu_ld_va(c, addr + 4, 4, &fault);
            }
        } else {
            if (access == 16) {
                cpu_st_va(c, addr, 8, c->v[rt][0], &fault);
                cpu_st_va(c, addr + 8, 8, c->v[rt][1], &fault);
                cpu_st_va(c, addr + 16, 8, c->v[rt2][0], &fault);
                cpu_st_va(c, addr + 24, 8, c->v[rt2][1], &fault);
            } else if (access == 8) {
                cpu_st_va(c, addr, 8, c->v[rt][0], &fault);
                cpu_st_va(c, addr + 8, 8, c->v[rt2][0], &fault);
            } else {
                cpu_st_va(c, addr, 4, c->v[rt][0] & 0xFFFFFFFFULL, &fault);
                cpu_st_va(c, addr + 4, 4, c->v[rt2][0] & 0xFFFFFFFFULL, &fault);
            }
        }
    }
    if (writeback) {
        /* pre-index and post-index both write back base + offset */
        cpu_set_reg(c, rn, base + offset, 1);
    }
    (void)pc;
}

/* ------------------------------------------------------------------ */
/* exclusive                                                           */
/* ------------------------------------------------------------------ */

static void do_exclusive(cpu_t *c, uint32_t insn, uint64_t pc)
{
    int size = (insn >> 30) & 3;
    int load = (insn >> 22) & 1;
    int pair = (insn >> 21) & 1;
    int access = 1 << size;
    int rt = insn & 0x1f;
    int rn = (insn >> 5) & 0x1f;
    int rs = (insn >> 16) & 0x1f;
    int rt2 = (insn >> 10) & 0x1f;
    int plain_release = (!pair && rs == 0x1f && ((insn >> 23) & 1));
    /* LDAR/STLR have bit23 set; LDXR/LDAXRB do not. */
    uint64_t addr = cpu_get_reg(c, rn, 1);
    int fault = 0;

    if (!pair && ((insn >> 10) & 0x1f) != 0x1f) {
        unknown_insn(c, insn, pc, "bad exclusive encoding");
        return;
    }

    if (load) {
        if (pair) {
            uint64_t v1 = cpu_ld_va(c, addr, access, &fault);
            uint64_t v2 = cpu_ld_va(c, addr + access, access, &fault);
            if (access == 8) {
                cpu_set_reg(c, rt, v1, 0);
                cpu_set_reg(c, rt2, v2, 0);
            } else {
                cpu_set_reg(c, rt, v1 & 0xFFFFFFFFULL, 0);
                cpu_set_reg(c, rt2, v2 & 0xFFFFFFFFULL, 0);
            }
        } else {
            uint64_t v = cpu_ld_va(c, addr, access, &fault);
            if (access == 8) cpu_set_reg(c, rt, v, 0);
            else cpu_set_reg(c, rt, v & ((1ULL << (access * 8)) - 1), 0);
        }
        c->ex_valid = plain_release ? 0 : 1;
        c->ex_addr = addr;
    } else {
        if (plain_release) {
            uint64_t v = cpu_get_reg(c, rt, 0);
            if (access < 8) v &= (1ULL << (access * 8)) - 1;
            cpu_st_va(c, addr, access, v, &fault);
            c->ex_valid = 0;
            return;
        }
        int ok = c->ex_valid && c->ex_addr == addr;
        if (pair) {
            if (ok) {
                uint64_t v1 = cpu_get_reg(c, rt, 0);
                uint64_t v2 = cpu_get_reg(c, rt2, 0);
                if (access == 4) { v1 &= 0xFFFFFFFFULL; v2 &= 0xFFFFFFFFULL; }
                cpu_st_va(c, addr, access, v1, &fault);
                cpu_st_va(c, addr + access, access, v2, &fault);
            }
            cpu_set_reg(c, rs, ok ? 0 : 1, 0);
        } else {
            if (ok) {
                uint64_t v = cpu_get_reg(c, rt, 0);
                if (access < 8) v &= (1ULL << (access * 8)) - 1;
                cpu_st_va(c, addr, access, v, &fault);
            }
            cpu_set_reg(c, rs, ok ? 0 : 1, 0);
        }
        c->ex_valid = 0;
    }
    (void)pc;
}

/* ------------------------------------------------------------------ */
/* shift/extend helpers                                                */
/* ------------------------------------------------------------------ */

uint64_t shift_reg(uint64_t v, int type, int amount, int width, uint64_t *carry)
{
    uint64_t mask = wid_mask(width);
    v &= mask;
    if (amount >= width) {
        /* out-of-range shift amounts */
        switch (type) {
        case 0: *carry = 0; return 0;                       /* LSL */
        case 1: *carry = 0; return 0;                       /* LSR */
        case 2: {                                           /* ASR */
            int s = (int)((v >> (width - 1)) & 1);
            *carry = s;
            return s ? mask : 0;
        }
        default: amount &= (width - 1); break;              /* ROR */
        }
    }
    uint64_t r;
    switch (type) {
    case 0:                                 /* LSL */
        if (amount == 0) return v;
        *carry = (v >> (width - amount)) & 1;
        return (v << amount) & mask;
    case 1:                                 /* LSR */
        *carry = (v >> (amount - 1)) & 1;
        return v >> amount;
    case 2:                                 /* ASR */
        *carry = (v >> (amount - 1)) & 1;
        if (width == 64) return (uint64_t)((int64_t)v >> amount);
        return (uint32_t)((int32_t)v >> amount);
    default:                                /* ROR */
        if (amount == 0) { *carry = (v >> (width - 1)) & 1; return v; }
        r = (v >> amount) | (v << (width - amount));
        *carry = (r >> (width - 1)) & 1;
        return r & mask;
    }
}

uint64_t extend_reg(uint64_t v, int option, int width)
{
    (void)width;
    switch (option) {
    case 0: return v & 0xff;                        /* UXTB */
    case 1: return v & 0xffff;                      /* UXTH */
    case 2: return v & 0xffffffff;                  /* UXTW */
    case 3: return v;                               /* UXTX */
    case 4: return (uint64_t)(int64_t)(int8_t)v;    /* SXTB */
    case 5: return (uint64_t)(int64_t)(int16_t)v;   /* SXTH */
    case 6: return (uint64_t)(int64_t)(int32_t)v;   /* SXTW */
    default: return v;                              /* SXTX */
    }
}

int ctz64(uint64_t v)
{
    int n = 0;
    while (n < 64 && !(v & (1ULL << n))) n++;
    return n;
}

/* ------------------------------------------------------------------ */
/* scalar floating-point helpers                                       */
/* ------------------------------------------------------------------ */

/* fp type: 0 = single (S), 1 = double (D), 3 = half (H) */
static uint64_t fp_raw(cpu_t *c, int r, int t)
{
    if (t == 1) return c->v[r][0];
    if (t == 0) return c->v[r][0] & 0xffffffffULL;
    return c->v[r][0] & 0xffffULL;
}

static double fp_val(cpu_t *c, int r, int t)
{
    uint64_t raw = fp_raw(c, r, t);
    if (t == 1) { double d; memcpy(&d, &raw, 8); return d; }
    if (t == 0) { uint32_t u = (uint32_t)raw; float f; memcpy(&f, &u, 4); return (double)f; }
    int s = (raw >> 15) & 1, e = (raw >> 10) & 0x1f, m = raw & 0x3ff;
    double v;
    if (e == 0)       v = ldexp((double)m, -24);
    else if (e == 31) v = m ? NAN : INFINITY;
    else              v = ldexp(1024.0 + m, e - 25);
    return s ? -v : v;
}

static uint16_t f32_to_f16(uint32_t x)
{
    uint32_t sign = (x >> 16) & 0x8000;
    int e = (int)((x >> 23) & 0xff) - 127 + 15;
    uint32_t mant = x & 0x7fffff;
    if (((x >> 23) & 0xff) == 0xff)
        return (uint16_t)(sign | 0x7c00 | (mant ? 0x200 : 0));
    if (e <= 0) {
        if (e < -10) return (uint16_t)sign;
        mant |= 0x800000;
        int sh = 14 - e;
        uint32_t m = mant >> sh;
        uint32_t rem = mant & ((1u << sh) - 1);
        uint32_t half = 1u << (sh - 1);
        if (rem > half || (rem == half && (m & 1))) m++;
        return (uint16_t)(sign | m);
    }
    if (e >= 31) return (uint16_t)(sign | 0x7c00);
    uint32_t m = mant >> 13;
    uint32_t rem = mant & 0x1fff;
    if (rem > 0x1000 || (rem == 0x1000 && (m & 1))) {
        m++;
        if (m == 0x400) { m = 0; if (++e >= 31) return (uint16_t)(sign | 0x7c00); }
    }
    return (uint16_t)(sign | ((uint32_t)e << 10) | m);
}

static void fp_store(cpu_t *c, int r, int t, double v)
{
    uint64_t raw;
    if (t == 1) {
        memcpy(&raw, &v, 8);
    } else if (t == 0) {
        float f = (float)v;
        uint32_t u; memcpy(&u, &f, 4);
        raw = u;
    } else {
        float f = (float)v;
        uint32_t u; memcpy(&u, &f, 4);
        raw = f32_to_f16(u);
    }
    c->v[r][0] = raw;
    c->v[r][1] = 0;
}

/* VFPExpandImm: imm8 -> raw IEEE bits of precision t (0=S,1=D,3=H) */
static uint64_t fp_imm_bits(uint32_t imm8, int t)
{
    int E = (t == 0) ? 8 : (t == 1) ? 11 : 5;
    int F = ((t == 0) ? 32 : (t == 1) ? 64 : 16) - E - 1;
    uint64_t sign = (imm8 >> 7) & 1, b6 = (imm8 >> 6) & 1;
    uint64_t exp = (!b6) & 1;
    for (int i = 0; i < E - 3; i++) exp = (exp << 1) | b6;
    exp = (exp << 2) | ((imm8 >> 4) & 3);
    uint64_t frac = imm8 & 0xf;
    for (int i = 0; i < F - 4; i++) frac <<= 1;
    uint64_t r = (sign << (E + F)) | (exp << F) | frac;
    return (t == 0) ? (r & 0xffffffffULL) : (t == 1) ? r : (r & 0xffffULL);
}

/* float -> integer with rounding mode (0=N,1=P,2=M,3=Z,4=ties-away);
 * saturates; NaN -> 0.  is64 selects 64- vs 32-bit range. */
static uint64_t fp_to_int(double v, int rmode, int unsign, int is64)
{
    if (isnan(v)) return 0;
    double r;
    if (rmode == 0)      r = rint(v);          /* nearest, ties to even */
    else if (rmode == 1) r = ceil(v);
    else if (rmode == 2) r = floor(v);
    else if (rmode == 4) r = round(v);         /* ties away from zero */
    else                 r = trunc(v);
    if (unsign) {
        double hi = is64 ? 18446744073709551616.0 : 4294967296.0;
        if (r <= 0) return 0;
        if (r >= hi) return is64 ? ~0ULL : 0xffffffffULL;
        return (uint64_t)r;
    }
    double lo = is64 ? -9223372036854775808.0 : -2147483648.0;
    double hi = is64 ? 9223372036854775808.0 : 2147483648.0;
    if (r <= lo) return is64 ? 0x8000000000000000ULL : 0x80000000ULL;
    if (r >= hi) return is64 ? 0x7fffffffffffffffULL : 0x7fffffffULL;
    return (uint64_t)(int64_t)r;
}

static void fp_set_nzcv(cpu_t *c, int n, int z, int cc, int v)
{
    c->nzcv = (c->nzcv & 0x0fffffffULL) |
              ((uint64_t)((n << 3) | (z << 2) | (cc << 1) | v) << 28);
}

static void fp_compare(cpu_t *c, double a, double b)
{
    if (isnan(a) || isnan(b)) { fp_set_nzcv(c, 0, 0, 1, 1); return; }
    if (a < b)      fp_set_nzcv(c, 1, 0, 0, 0);
    else if (a > b) fp_set_nzcv(c, 0, 0, 1, 0);
    else            fp_set_nzcv(c, 0, 1, 1, 0);
}

/* ------------------------------------------------------------------ */
/* cpu_step                                                            */
/* ------------------------------------------------------------------ */

void cpu_step(cpu_t *c)
{
    uint64_t pc = c->pc;
    g_current_pc = pc;
    c->pc_ring[c->pc_ring_idx & 63] = pc;
    c->pc_ring_idx++;

    /* execution wandered to a near-null PC: dump the recent PC ring so we
     * can see whether it was a bad ERET/ret/branch or exception entry. */
    if (pc < 0x1000ULL) {
        static int null_pc_count = 0;
        if (null_pc_count++ < 4) {
            fprintf(stderr, "[nullpc] insn=%llu pc=%llx elr=%llx spsr=%llx "
                    "sp0=%llx sp1=%llx spsel=%d daif=%llx\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->elr_el1,
                    (unsigned long long)c->spsr_el1,
                    (unsigned long long)c->sp[0], (unsigned long long)c->sp[1],
                    c->sp_sel, (unsigned long long)c->daif);
            int start = (c->pc_ring_idx - 64) & 63;
            for (int k = 0; k < 64; k++)
                fprintf(stderr, " %llx",
                        (unsigned long long)c->pc_ring[(start + k) & 63]);
            fprintf(stderr, "\n");
        }
    }

    /* periodic progress sampler: pc, caller lr, sp, daif */
    if ((c->insns & 0x7ffffffULL) == 0) {
        fprintf(stderr, "[sample] insn=%llu pc=%llx x30=%llx sp=%llx daif=%llx\n",
                (unsigned long long)c->insns, (unsigned long long)pc,
                (unsigned long long)c->x[30], (unsigned long long)cpu_get_sp(c),
                (unsigned long long)c->daif);
    }

    int fault = 0, level = -1;
    uint32_t insn = cpu_fetch_va(c, pc, &fault, &level);
    if (fault) {
        uint32_t iss = (level >= 0 && level <= 3) ? 4 + level : 4;
        cpu_take_sync(c, 0x21, iss, pc, pc);        /* instr abort, ELR=pc */
        return;
    }
    if (g_mmu_trace)
        fprintf(stderr, "[cpu] fetch pc=0x%llx insn=0x%08x\n",
                (unsigned long long)pc, insn);
    if (pc >= 0xfffffff00746543cULL && pc <= 0xfffffff007465488ULL) {
        static int sha_schedule_trace_count = 0;
        if (sha_schedule_trace_count++ < 40)
            fprintf(stderr, "[sha-sched] insn=%llu pc=%llx x11=%llx x12=%llx x13=%llx x14=%llx x15=%llx nzcv=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[11], (unsigned long long)c->x[12],
                    (unsigned long long)c->x[13], (unsigned long long)c->x[14],
                    (unsigned long long)c->x[15], (unsigned long long)c->nzcv);
    }
    if (pc == 0xfffffff00746548cULL) {
        static int sha_w_dumped = 0;
        if (!sha_w_dumped) {
            sha_w_dumped = 1;
            uint64_t sp = cpu_get_sp(c);
            fprintf(stderr, "[sha-w] sp=%llx\\n", (unsigned long long)sp);
            for (int i = 0; i < 64; i++) {
                int wf = 0;
                uint32_t w = (uint32_t)cpu_ld_va(c, sp + i * 4, 4, &wf);
                fprintf(stderr, "%08x%s", w, (i & 7) == 7 ? "\\n" : " ");
            }
        }
    }
    {
        static uint64_t sha_dbg_state = 0;
        if (pc == 0xfffffff00746532cULL)
            sha_dbg_state = c->x[0];
        if (pc == 0xfffffff00746532cULL || pc == 0xfffffff0074657f0ULL) {
            static int sha_trace_count = 0;
            if (sha_trace_count++ < 16) {
                uint64_t statep = (pc == 0xfffffff00746532cULL) ? c->x[0] : sha_dbg_state;
                unsigned char state[32] = {0}, input[64] = {0};
                int sf = 0, inf = 0;
                for (int i = 0; i < 32; i++)
                    state[i] = (unsigned char)cpu_ld_va(c, statep + i, 1, &sf);
                if (pc == 0xfffffff00746532cULL)
                    for (int i = 0; i < 64; i++)
                        input[i] = (unsigned char)cpu_ld_va(c, c->x[2] + i, 1, &inf);
                fprintf(stderr, "[sha] insn=%llu pc=%llx statep=%llx blocks=%llu inp=%llx sf=%d inf=%d\\n",
                        (unsigned long long)c->insns, (unsigned long long)pc,
                        (unsigned long long)statep, (unsigned long long)c->x[1],
                        (unsigned long long)c->x[2], sf, inf);
                fprintf(stderr, "  state=");
                for (int i = 0; i < 32; i++) fprintf(stderr, "%02x", state[i]);
                if (pc == 0xfffffff00746532cULL) {
                    fprintf(stderr, "\\n  input=");
                    for (int i = 0; i < 64; i++) fprintf(stderr, "%02x", input[i]);
                }
                fprintf(stderr, "\\n");
            }
        }
    }
    if (c->insns > 349000000ULL && pc >= 0xfffffff007464d04ULL &&
        pc <= 0xfffffff007464de0ULL) {
        static int cmp_safe_insn_trace_count = 0;
        if (cmp_safe_insn_trace_count++ < 250)
            fprintf(stderr, "[cmp-insn] insn=%llu pc=%llx x0=%llx x8=%llx x9=%llx x10=%llx x11=%llx v0=%llx:%llx v2=%llx:%llx v3=%llx:%llx v4=%llx:%llx v5=%llx:%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[8],
                    (unsigned long long)c->x[9], (unsigned long long)c->x[10],
                    (unsigned long long)c->x[11],
                    (unsigned long long)c->v[0][1], (unsigned long long)c->v[0][0],
                    (unsigned long long)c->v[2][1], (unsigned long long)c->v[2][0],
                    (unsigned long long)c->v[3][1], (unsigned long long)c->v[3][0],
                    (unsigned long long)c->v[4][1], (unsigned long long)c->v[4][0],
                    (unsigned long long)c->v[5][1], (unsigned long long)c->v[5][0]);
    }
    /* trace cchmac + sha256 compress calls in the window before the
     * DRBG abort (~insn 345937317) */
    if (c->insns > 345900000ULL && c->insns < 345940000ULL &&
        (pc == 0xfffffff007b9f52cULL || pc == 0xfffffff00746532cULL)) {
        fprintf(stderr, "[crypto-call] insn=%llu pc=%llx x0=%llx x1=%llx x2=%llx x3=%llx x4=%llx x5=%llx x6=%llx\n",
                (unsigned long long)c->insns, (unsigned long long)pc,
                (unsigned long long)c->x[0], (unsigned long long)c->x[1],
                (unsigned long long)c->x[2], (unsigned long long)c->x[3],
                (unsigned long long)c->x[4], (unsigned long long)c->x[5],
                (unsigned long long)c->x[6]);
    }
    if (pc == 0xfffffff007465018ULL) {
        /* generate(): cc_cmp_safe just returned; w0==0 -> abort path. */
        static int gen_cmp_count = 0;
        static int gen_fail_count = 0;
        int is_fail = (c->x[0] == 0);
        int dump = is_fail || (gen_cmp_count < 8 && gen_fail_count < 200);
        if (dump) {
            gen_cmp_count++;
            if (is_fail) gen_fail_count++;
            uint64_t sp = cpu_get_sp(c);
            int f = 0;
            fprintf(stderr, "[gen-cmp] insn=%llu w0=%llx ctx=%llx sp=%llx\n",
                    (unsigned long long)c->insns, (unsigned long long)c->x[0],
                    (unsigned long long)c->x[20], (unsigned long long)sp);
            fprintf(stderr, "  vprev=");
            for (int i = 0; i < 32; i++)
                fprintf(stderr, "%02x",
                        (unsigned char)cpu_ld_va(c, sp + 16 + i, 1, &f));
            fprintf(stderr, "\n  v=");
            for (int i = 0; i < 32; i++)
                fprintf(stderr, "%02x",
                        (unsigned char)cpu_ld_va(c, c->x[26] + i, 1, &f));
            fprintf(stderr, "\n  key=");
            for (int i = 0; i < 32; i++)
                fprintf(stderr, "%02x",
                        (unsigned)cpu_ld_va(c, c->x[27] + i, 1, &f) & 0xff);
            fprintf(stderr, "\n");
        } else {
            gen_cmp_count++;
        }
    }
    if (pc == 0xfffffff007464d04ULL) {
        /* [cmp-safe] diagnostic disabled: DRBG verified healthy */
    }
    if (pc == 0xfffffff007464de8ULL) {
        static int cc_abort_trace_count = 0;
        if (cc_abort_trace_count++ < 4)
            fprintf(stderr, "[cc-abort] insn=%llu msg=%llx pc=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)c->x[0],
                    (unsigned long long)pc);
    }
    if (c->insns > 50000000ULL && pc >= 0xfffffff00746b87cULL &&
        pc <= 0xfffffff00746b920ULL) {
        static int pmap_next_trace_count = 0;
        if (pmap_next_trace_count++ < 200)
            fprintf(stderr, "[pmap-next] insn=%llu pc=%llx x0=%llx x8=%llx x9=%llx x10=%llx x11=%llx x12=%llx x19=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[8],
                    (unsigned long long)c->x[9], (unsigned long long)c->x[10],
                    (unsigned long long)c->x[11], (unsigned long long)c->x[12],
                    (unsigned long long)c->x[19]);
    }
    if (c->insns >= 1693150ULL && c->insns <= 1693190ULL &&
        (pc == 0xfffffff007486848ULL || pc == 0xfffffff007486a04ULL ||
         pc == 0xfffffff007486a08ULL || pc == 0xfffffff007486a0cULL ||
         pc == 0xfffffff007473520ULL || pc == 0xfffffff007473534ULL ||
         (pc >= 0xfffffff00748799cULL && pc <= 0xfffffff0074879b8ULL))) {
        static int addr_chain_count = 0;
        if (addr_chain_count++ < 100)
            fprintf(stderr, "[addr-chain] insn=%llu pc=%llx x0=%llx x8=%llx x9=%llx x10=%llx x19=%llx x20=%llx x25=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[8],
                    (unsigned long long)c->x[9], (unsigned long long)c->x[10],
                    (unsigned long long)c->x[19], (unsigned long long)c->x[20],
                    (unsigned long long)c->x[25]);
    }
    if (pc >= 0xfffffff0074879b8ULL && pc <= 0xfffffff0074879c0ULL) {
        static int init_pt_trace_count = 0;
        if (init_pt_trace_count++ < 30)
            fprintf(stderr, "[init-pt] insn=%llu pc=%llx x0=%llx x8=%llx x21=%llx x22=%llx x23=%llx x24=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[8],
                    (unsigned long long)c->x[21], (unsigned long long)c->x[22],
                    (unsigned long long)c->x[23], (unsigned long long)c->x[24]);
    }
    if (c->insns > 1712000ULL && pc >= 0xfffffff007488d60ULL &&
        pc <= 0xfffffff007488d78ULL) {
        static int granular_trace_count = 0;
        if (granular_trace_count++ < 60)
            fprintf(stderr, "[granular] insn=%llu pc=%llx x8=%llx x9=%llx x19=%llx x22=%llx x3=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[8], (unsigned long long)c->x[9],
                    (unsigned long long)c->x[19], (unsigned long long)c->x[22],
                    (unsigned long long)c->x[3]);
    }
    if (pc == 0xfffffff007486848ULL &&
        (c->x[0] < 0x10200000ULL || c->x[0] >= 0x9df00000ULL)) {
        static int bad_pa_count = 0;
        if (bad_pa_count++ < 20)
            fprintf(stderr, "[bad-pa] insn=%llu pa=%llx x1=%llx x30=%llx sp=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)c->x[0],
                    (unsigned long long)c->x[1], (unsigned long long)c->x[30],
                    (unsigned long long)cpu_get_sp(c));
    }
    if (pc == 0xfffffff007320060ULL) {
        static int panic_trap_count = 0;
        if (panic_trap_count++ < 20) {
            fprintf(stderr, "[panic-trap] insn=%llu x0=%llx x1=%llx x2=%llx x3=%llx x4=%llx x5=%llx x6=%llx sp=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)c->x[0],
                    (unsigned long long)c->x[1], (unsigned long long)c->x[2],
                    (unsigned long long)c->x[3], (unsigned long long)c->x[4],
                    (unsigned long long)c->x[5], (unsigned long long)c->x[6],
                    (unsigned long long)cpu_get_sp(c));
            if (panic_trap_count == 1) {
                uint64_t vl[4] = {0, 0, 0, 0};
                int vl_fault = 0;
                for (int k = 0; k < 4; k++)
                    vl[k] = cpu_ld_va(c, c->x[1] + k * 8, 8, &vl_fault);
                fprintf(stderr, "[panic-args] va0=%llx va1=%llx va2=%llx va3=%llx fault=%d\\n",
                        (unsigned long long)vl[0], (unsigned long long)vl[1],
                        (unsigned long long)vl[2], (unsigned long long)vl[3], vl_fault);
                int start = (c->pc_ring_idx - 64) & 63;
                for (int k = 0; k < 64; k++)
                    fprintf(stderr, "[panic-pc] %llx\\n",
                            (unsigned long long)c->pc_ring[(start + k) & 63]);
                {
                    uint64_t fp = c->x[29];
                    for (int f = 0; f < 32 && (fp & 0xfffffff000000000ULL) == 0xfffffff000000000ULL; f++) {
                        int bf = 0;
                        uint64_t prev = cpu_ld_va(c, fp, 8, &bf);
                        uint64_t lr = cpu_ld_va(c, fp + 8, 8, &bf);
                        fprintf(stderr, "[panic-fp] %d fp=%llx lr=%llx fault=%d\n",
                                f, (unsigned long long)fp,
                                (unsigned long long)lr, bf);
                        if (bf || prev <= fp) break;
                        fp = prev;
                    }
                }
            }
        }
    }
    if (pc == 0xfffffff007b13c94ULL || pc == 0xfffffff007b13c64ULL) {
        static int panic_entry_count = 0;
        if (panic_entry_count++ < 20)
            fprintf(stderr, "[panic-entry] insn=%llu pc=%llx x0=%llx x1=%llx x2=%llx x3=%llx x30=%llx sp=%llx\\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[1],
                    (unsigned long long)c->x[2], (unsigned long long)c->x[3],
                    (unsigned long long)c->x[30], (unsigned long long)cpu_get_sp(c));
    }
    /* in_cksum_mbuf_ref mbuf walk: keep a ring of recent (m, data)
     * pairs and dump it if a non-canonical data pointer appears. */
    if (pc == 0xfffffff0076ad2c8ULL) {
        struct ck_ent { uint64_t m, data, mlen, next; };
        static struct ck_ent ring[64];
        static int ring_pos;
        int fault = 0;
        uint64_t next = 0, mlen = 0;
        if ((c->x[20] >> 48) == 0xffffULL) {
            next = cpu_ld_va(c, c->x[20], 8, &fault);
            mlen = cpu_ld_va(c, c->x[20] + 24, 8, &fault) & 0xffffffffULL;
        }
        int64_t off = (int32_t)(c->x[21] & 0xffffffffU);
        uint64_t data = c->x[0] + off;
        ring[ring_pos].m = c->x[20];
        ring[ring_pos].data = data;
        ring[ring_pos].mlen = mlen;
        ring[ring_pos].next = next;
        ring_pos = (ring_pos + 1) & 63;
        if ((data >> 48) != 0xffffULL) {
            fprintf(stderr, "[ck-bad] insn=%llu m=%llx data=%llx mlen=%llx "
                    "next=%llx off=%llx\n",
                    (unsigned long long)c->insns, (unsigned long long)c->x[20],
                    (unsigned long long)data, (unsigned long long)mlen,
                    (unsigned long long)next, (unsigned long long)off);
            for (int k = 0; k < 64; k++) {
                int idx = (ring_pos + k) & 63;
                fprintf(stderr, "[ck-ring] m=%llx data=%llx mlen=%llx next=%llx\n",
                        (unsigned long long)ring[idx].m,
                        (unsigned long long)ring[idx].data,
                        (unsigned long long)ring[idx].mlen,
                        (unsigned long long)ring[idx].next);
            }
            ring_pos = 0;
        }
    }
    /* skmem pageable-buffer demand fault diagnosis:
     * vm_fault call site + result for the gIOKitPageableFixed0 page. */
    if (pc == 0xfffffff00748f148ULL &&
        (c->x[1] >> 12) == 0xfffffff1a8d0bULL) {
        fprintf(stderr, "[vmf-call] insn=%llu map=%llx addr=%llx type=%x wire=%llx\n",
                (unsigned long long)c->insns, (unsigned long long)c->x[0],
                (unsigned long long)c->x[1], (unsigned)c->x[2],
                (unsigned long long)c->x[4]);
    }
    if (pc == 0xfffffff00748f14cULL &&
        (c->x[27] >> 12) == 0xfffffff1a8d0bULL) {
        fprintf(stderr, "[vmf-ret] insn=%llu result=%x addr=%llx type=%x\n",
                (unsigned long long)c->insns, (unsigned)c->x[0],
                (unsigned long long)c->x[27], (unsigned)c->x[2]);
    }
    /* pmap_enter attempts for the faulting page */
    if (pc == 0xfffffff007469cccULL &&
        (c->x[1] >> 12) == 0xfffffff1a8d0bULL) {
        fprintf(stderr, "[pmap-enter] insn=%llu pmap=%llx va=%llx pn=%llx prot=%x ftype=%x flags=%x wired=%x\n",
                (unsigned long long)c->insns, (unsigned long long)c->x[0],
                (unsigned long long)c->x[1], (unsigned long long)c->x[2],
                (unsigned)c->x[3], (unsigned)c->x[4], (unsigned)c->x[5],
                (unsigned)c->x[6]);
    }
    /* boot-progress milestones */
    if (pc == 0xfffffff00780724cULL || pc == 0xfffffff007c4d2b0ULL ||
        pc == 0xfffffff00759a28cULL || pc == 0xfffffff0079f564cULL ||
        pc == 0xfffffff007a6f170ULL || pc == 0xfffffff007575d98ULL ||
        pc == 0xfffffff0079e1330ULL || pc == 0xfffffff007319258ULL ||
        pc == 0xfffffff007570810ULL || pc == 0xfffffff007807b24ULL ||
        pc == 0xfffffff00786efd8ULL || pc == 0xfffffff0075d0a18ULL ||
        pc == 0xfffffff0078a4670ULL) {
        static int milestone_count = 0;
        if (milestone_count++ < 40)
            fprintf(stderr, "[milestone] insn=%llu pc=%llx x0=%llx x1=%llx x30=%llx sp=%llx\n",
                    (unsigned long long)c->insns, (unsigned long long)pc,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[1],
                    (unsigned long long)c->x[30], (unsigned long long)cpu_get_sp(c));
    }
    /* who is blocking? frame-pointer backtrace at thread_block entry.
     * Dedupes on the return-address chain so periodic scheduler noise
     * does not exhaust the print budget. */
    if ((pc == 0xfffffff0073498e0ULL || pc == 0xfffffff00734adacULL) &&
        c->insns > 400000000ULL) {
        uint64_t rets[10];
        int nrets = 0;
        uint64_t fp = c->x[29];
        for (int i = 0; i < 10; i++) {
            uint64_t pa; int level;
            if (translate_or_identity(c, fp, &pa, &level) != 0) break;
            uint64_t nfp = mem_read(pa, 8);
            if (translate_or_identity(c, fp + 8, &pa, &level) != 0) break;
            uint64_t lr = mem_read(pa, 8);
            rets[nrets++] = lr;
            if (nfp <= fp || (nfp >> 48) != 0xffff) break;
            fp = nfp;
        }
        uint64_t sig = c->x[30];
        for (int i = 0; i < nrets; i++)
            sig = sig * 1099511628211ULL ^ rets[i];
        static uint64_t seen[512];
        static int nseen;
        int slot = (int)(sig & 511);
        int fresh = 1;
        for (int probe = 0; probe < 8; probe++) {
            int s = (slot + probe) & 511;
            if (seen[s] == sig) { fresh = 0; break; }
            if (seen[s] == 0) {
                if (nseen < 400) {
                    seen[s] = sig ? sig : 1;
                    nseen++;
                } else fresh = 0;
                break;
            }
        }
        if (fresh) {
            fprintf(stderr, "[blk] insn=%llu x0=%llx x1=%llx x2=%llx x30=%llx sp=%llx\n",
                    (unsigned long long)c->insns,
                    (unsigned long long)c->x[0], (unsigned long long)c->x[1],
                    (unsigned long long)c->x[2], (unsigned long long)c->x[30],
                    (unsigned long long)cpu_get_sp(c));
            for (int i = 0; i < nrets; i++)
                fprintf(stderr, "  #%d ret=%llx\n", i, (unsigned long long)rets[i]);
        }
    }
    c->pc += 4;
    c->insns++;
    timer_advance(g_ticks_per_insn);
    execute(c, insn, pc);
}
