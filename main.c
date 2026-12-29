/* main.c - CLI, run loop, self-test (M0), load-only (M1), exit summary. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "cpu.h"
#include "mem.h"
#include "mmu.h"
#include "gic.h"
#include "timer.h"
#include "loader.h"
#include "sdhci.h"

static cpu_t g_cpu;
static int   g_halted = 0;
static char  g_halt_why[256] = "";

void op2emu_halt(const char *why)
{
    g_halted = 1;
    snprintf(g_halt_why, sizeof(g_halt_why), "%s", why);
}

/* ------------------------------------------------------------------ */
/* self-test (M0)                                                      */
/* ------------------------------------------------------------------ */

static int g_tests = 0, g_failures = 0;

#define CHECK(cond, name) do { \
    g_tests++; \
    if (!(cond)) { g_failures++; \
        fprintf(stderr, "FAIL: %s (line %d)\n", name, __LINE__); } \
    else fprintf(stderr, "ok: %s\n", name); \
} while (0)

static void selftest(void)
{
    cpu_t c;
    memset(&c, 0, sizeof(c));

    /* 1. decodeBitMasks / logical immediates */
    {
        uint64_t imm; int carry;
        /* and x0, x1, #0xff : N=1 immr=0 imms=7 (from 0x92401c20) */
        CHECK(cpu_decode_bit_masks(64, 1, 7, 0, &imm, &carry) == 0 &&
              imm == 0xff, "bitmask and #0xff");
        /* orr x0, x1, #0xffffffffffff0000 : N=1 immr=48 imms=47 */
        CHECK(cpu_decode_bit_masks(64, 1, 47, 48, &imm, &carry) == 0 &&
              imm == 0xffffffffffff0000ULL, "bitmask orr #ffff...0000");
        /* 32-bit: and w0, w1, #0xff : N=0 immr=0 imms=7 */
        CHECK(cpu_decode_bit_masks(32, 0, 7, 0, &imm, &carry) == 0 &&
              imm == 0xff, "bitmask 32-bit #0xff");
        /* 64-bit #0xff00: orr x0,x1,#0xff00 = 0xb2781c20 -> N=1 immr=56 imms=7 */
        CHECK(cpu_decode_bit_masks(64, 1, 7, 56, &imm, &carry) == 0 &&
              imm == 0xff00, "bitmask #0xff00");
    }

    /* 1b. TST logical-immediate flags must retain N/Z while updating C/V. */
    {
        mem_init();
        cpu_init(&c, 0x1800, 0);
        mem_ram_write(0x1800, 4, 0xf240041fU); /* tst x0, #3 */
        c.x[0] = 0xfffffff007c03188ULL;
        cpu_step(&c);
        CHECK(((c.nzcv >> 30) & 1) && !((c.nzcv >> 31) & 1),
              "tst aligned value sets Z and clears N");
        c.pc = 0x1800;
        c.x[0] = 0xfffffff007c03189ULL;
        cpu_step(&c);
        CHECK(!((c.nzcv >> 30) & 1), "tst misaligned value clears Z");
    }

    /* 2. ADRP computation: adrp x0, .+4096 style: imm21 = 1 -> pc page + 4096 */
    {
        /* adrp encoding: immhi=0, immlo=1 -> imm21 = 1 */
        uint32_t insn = 0x90000000 | (1u << 29);   /* immlo=1 */
        uint64_t pc = 0xfffffff007491488ULL;
        uint64_t imm = (((uint64_t)((insn >> 5) & 0x7ffff)) << 2) |
                       ((insn >> 29) & 3);
        imm = (uint64_t)((int64_t)((imm ^ (1ULL << 20)) - (1ULL << 20)));
        uint64_t val = (pc & ~0xfffULL) + (imm << 12);
        CHECK(val == ((pc & ~0xfffULL) + 0x1000), "adrp imm computation");
    }

    /* 3. ADD/SUBS flags: run real instructions through the interpreter */
    {
        /* Build a tiny program in RAM and execute it.
         * Program (all at PA 0x1000, identity-mapped, MMU off):
         *   movz w0, #0xffff      ; w0 = 0x0000ffff
         *   movk w0, #0xffff, lsl #16 ; w0 = 0xffffffff
         *   adds w1, w0, #1       ; w1 = 0, C=1, Z=1
         *   subs w2, wzr, #1      ; w2 = 0xffffffff, C=0, N=1
         *   subs w3, w0, w0       ; w3 = 0, C=1, Z=1, V=0
         *   subs w4, wzr, w0      ; w4 = 1, C=0? (0 - 0xffffffff: borrow? 0 < 0xffffffff -> borrow -> C=0), N=0? result=1 -> N=0, V=1? (0 - (-1) = 1, overflow? a=0,b=-1: (a^b)&(a^r) sign: a^b = 0xffffffff (sign), a^r = 0xffffffff (sign) -> V=1)
         * We check NZCV after each by single-stepping.
         */
        mem_init();
        gic_init();
        timer_init();
        cpu_init(&c, 0x1000, 0);
        c.sp_sel = 1;
        /* hand-assembled words (verified encodings):
         * movz w0, #0xffff        = 0x5280ffff? movz w0,#0xffff: 0x52800000|imm16<<5|rd = 0x52800000 + (0xffff<<5) = 0x529fffe0? compute: imm16=0xffff -> <<5 = 0x1fffe0; 0x52800000+0x1fffe0 = 0x529fffe0
         * movk w0, #0xffff, lsl#16 = 0x72a00000 | (0xffff<<5) | hw=1<<21 = 0x72a00000+0x200000+0x1fffe0 = 0x72bfffe0? hw at [22:21]=01 -> 1<<21 = 0x200000. 0x72a00000 + 0x200000 = 0x72c00000? no: 0x72a00000 already has... let me just compute: base movk 32 = 0x72800000; hw=1 -> +0x200000 = 0x72a00000; imm16=0xffff -> +0x1fffe0 = 0x72bfffe0; rd=0.
         * adds w1, w0, #1         = 0x31000400 | rn=0<<5 | rd=1 = 0x31000420+... base adds 32 imm = 0x31000000; imm12=1 -> +0x400; rn=0; rd=1 -> 0x31000401
         * subs w2, wzr, #1        = 0x71000000 | imm12=1<<10 | rn=31<<5 | rd=2 = 0x71000400 + 0x3e0 + 2 = 0x710007e2
         * subs w3, w0, w0         = 0x6b000000 | rm=0<<16 | rn=0<<5 | rd=3 = 0x6b000003
         * subs w4, wzr, w0        = 0x6b000000 | rn=31<<5 | rd=4 = 0x6b0003e4
         */
        uint32_t prog[] = {
            0x529fffe0,   /* movz w0, #0xffff */
            0x72bfffe0,   /* movk w0, #0xffff, lsl #16 */
            0x31000401,   /* adds w1, w0, #1  */
            0x710004a2,   /* subs w2, w5, #1  (w5=0) */
            0x6b000003,   /* subs w3, w0, w0  */
            0x710004a4,   /* subs w4, w5, #1  (w5=0x80000000) */
        };
        for (unsigned i = 0; i < sizeof(prog)/sizeof(prog[0]); i++)
            mem_ram_write(0x1000 + i * 4, 4, prog[i]);
        c.x[5] = 0;

        cpu_step(&c);   /* movz */
        CHECK((uint32_t)c.x[0] == 0xffff, "movz w0");
        cpu_step(&c);   /* movk */
        CHECK((uint32_t)c.x[0] == 0xffffffff, "movk w0 lsl16");
        cpu_step(&c);   /* adds w1, w0, #1 */
        CHECK((uint32_t)c.x[1] == 0 && ((c.nzcv >> 30) & 1) && ((c.nzcv >> 29) & 1),
              "adds flags C=1 Z=1 on 0xffffffff+1");
        cpu_step(&c);   /* subs w2, w5, #1  (w5 = 0; reg31=SP in imm form!) */
        CHECK((uint32_t)c.x[2] == 0xffffffff && !((c.nzcv >> 29) & 1) &&
              ((c.nzcv >> 31) & 1), "subs flags borrow C=0 N=1 on 0-1");
        cpu_step(&c);   /* subs w3, w0, w0 */
        CHECK((uint32_t)c.x[3] == 0 && ((c.nzcv >> 30) & 1) && ((c.nzcv >> 29) & 1),
              "subs x-x => Z=1 C=1");
        c.x[5] = 0x80000000;
        cpu_step(&c);   /* subs w4, w5, #1 : 0x80000000 - 1 = 0x7fffffff (V=1) */
        CHECK((uint32_t)c.x[4] == 0x7fffffff && ((c.nzcv >> 28) & 1) &&
              ((c.nzcv >> 29) & 1) && !((c.nzcv >> 31) & 1),
              "subs overflow V=1 on 0x80000000-1");
    }

    /* 4. bitfield LSL/LSR/ASR via interpreter (UBFM/SBFM semantics) */
    {
        mem_init();
        cpu_init(&c, 0x2000, 0);
        /* lsl x0, x1, #3  = UBFM x0,x1,#61,#60 = 0xd37df020 (verified) */
        /* lsr x0, x1, #3  = UBFM x0,x1,#3,#63  = 0xd343fc20 (verified) */
        /* asr x0, x1, #3  = SBFM x0,x1,#3,#63  = 0x9343fc20 (verified) */
        uint32_t prog[] = { 0xd37df020, 0xd343fc20, 0x9343fc20 };
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x2000 + i * 4, 4, prog[i]);
        c.x[1] = 0x123456789abcdef0ULL;
        cpu_step(&c);
        CHECK(c.x[0] == (0x123456789abcdef0ULL << 3), "lsl #3 via UBFM wrap");
        cpu_step(&c);
        CHECK(c.x[0] == 0x123456789abcdef0ULL >> 3, "lsr #3 via UBFM");
        c.x[1] = 0x8000000000000000ULL;
        cpu_step(&c);
        CHECK(c.x[0] == 0xf000000000000000ULL, "asr #3 sign via SBFM");
    }

    /* 5. LDR literal */
    {
        mem_init();
        cpu_init(&c, 0x3000, 0);
        /* ldr x0, .+8 = 0x58000040 (verified); value at 0x3008 */
        mem_ram_write(0x3000, 4, 0x58000040);
        mem_ram_write(0x3008, 8, 0xdeadbeefcafebabeULL);
        cpu_step(&c);
        CHECK(c.x[0] == 0xdeadbeefcafebabeULL, "ldr literal x");
    }

    /* 6. LDP/STP pre/post-index */
    {
        mem_init();
        cpu_init(&c, 0x4000, 0);
        /* ldp x0, x1, [x2], #16 = 0xa8c10440 (verified) */
        /* stp x0, x1, [x2], #16 = 0xa8810440 (verified) */
        uint32_t prog[] = { 0xa8c10440, 0xa8810440 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x4000 + i * 4, 4, prog[i]);
        c.x[2] = 0x5000;
        mem_ram_write(0x5000, 8, 0x1111);
        mem_ram_write(0x5008, 8, 0x2222);
        cpu_step(&c);   /* ldp post */
        CHECK(c.x[0] == 0x1111 && c.x[1] == 0x2222 && c.x[2] == 0x5010,
              "ldp post-index");
        c.x[0] = 0xaaaa; c.x[1] = 0xbbbb;
        cpu_step(&c);   /* stp post: stores at 0x5010, then x2 = 0x5020 */
        CHECK(mem_ram_read(0x5010, 8) == 0xaaaa &&
              mem_ram_read(0x5018, 8) == 0xbbbb && c.x[2] == 0x5020,
              "stp post-index");
    }

    /* 7. LDXR/STXR monitor */
    {
        mem_init();
        cpu_init(&c, 0x6000, 0);
        /* ldxr x0, [x1] = 0xc85f7c20 ; stxr w0, x1, [x2] = 0xc8007c41 */
        uint32_t prog[] = { 0xc85f7c20, 0xc8007c41, 0xc8007c41 };
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x6000 + i * 4, 4, prog[i]);
        c.x[1] = 0x7000; c.x[2] = 0x7000;
        mem_ram_write(0x7000, 8, 0x55);
        cpu_step(&c);                       /* ldxr */
        CHECK(c.x[0] == 0x55 && c.ex_valid, "ldxr sets monitor");
        c.x[1] = 0x66;
        cpu_step(&c);                       /* stxr: match -> ok=0 */
        CHECK((uint32_t)c.x[0] == 0 && mem_ram_read(0x7000, 8) == 0x66,
              "stxr success");
        c.x[1] = 0x77; c.x[2] = 0x7000;
        cpu_step(&c);                       /* ldxr again? no: third insn is stxr with x1=0x77 stored value; addr still x2=0x7000 but monitor cleared by previous stxr -> fail */
        CHECK((uint32_t)c.x[0] == 1, "stxr fails after monitor cleared");
    }

    /* 7b. STLR/LDAR are unconditional acquire/release operations */
    {
        mem_init();
        cpu_init(&c, 0x6800, 0);
        /* stlr x1, [x2] = 0xc89ffc41; ldar x0, [x1] = 0xc8dffc20 */
        uint32_t prog[] = { 0xc89ffc41, 0xc8dffc20 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x6800 + i * 4, 4, prog[i]);
        mem_ram_write(0x7000, 8, 0x55);
        c.x[1] = 0x66;
        c.x[2] = 0x7000;
        cpu_step(&c);
        CHECK(mem_ram_read(0x7000, 8) == 0x66 && !c.ex_valid,
              "stlr stores without an exclusive monitor");
        c.x[1] = 0x7000;
        cpu_step(&c);
        CHECK(c.x[0] == 0x66 && !c.ex_valid,
              "ldar loads without setting an exclusive monitor");
    }

    /* 7c. Byte acquire/release exclusive operations retain the monitor */
    {
        mem_init();
        cpu_init(&c, 0x6900, 0);
        /* ldaxrb w21, [x9] = 0x085ffd35
         * stlxrb w11, w10, [x9] = 0x080bfd2a */
        uint32_t prog[] = { 0x085ffd35, 0x080bfd2a };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x6900 + i * 4, 4, prog[i]);
        mem_ram_write(0x7000, 1, 1);
        c.x[9] = 0x7000;
        c.x[10] = 3;
        cpu_step(&c);
        CHECK(c.x[21] == 1 && c.ex_valid && c.ex_addr == 0x7000,
              "ldaxrb sets byte exclusive monitor");
        cpu_step(&c);
        CHECK((c.x[11] & 0xff) == 0 && mem_ram_read(0x7000, 1) == 3 &&
              !c.ex_valid, "stlxrb succeeds with matching monitor");
    }

    /* 8. page-table translation: hand-built 3-level table */
    {
        mem_init();
        /* Build: VA 0x0000004056789000 -> PA 0x0000000000abcdef000
         * Use T0SZ=16 (48-bit VA) -> root at shift 39 (L0).
         * L0[0] -> L1 table at 0x10000; L1[0] -> L2 table at 0x11000;
         * L2[index] -> L3 table at 0x12000; L3[index] -> page.
         * VA = 0x4056789000: bits: [47:39]=0, [38:30]=0x81?? compute:
         * va = 0x4056789000
         *   L0 index = va>>39 = 0
         *   L1 index = (va>>30)&0x1ff = 0x4056789000>>30 = 0x101 & 0x1ff = 1? 0x4056789000 / 2^30 = 0x101.9.. -> 0x101 & 0x1ff = 0x101? hmm compute in code.
         */
        uint64_t va = 0x4056789000ULL;
        uint64_t target_pa = 0xabcdef000ULL;
        int i0 = (va >> 39) & 0x1ff;
        int i1 = (va >> 30) & 0x1ff;
        int i2 = (va >> 21) & 0x1ff;
        int i3 = (va >> 12) & 0x1ff;
        /* L0 table at 0x10000 -> L1 table at 0x11000 -> L2 table at 0x12000
         * -> L3 table at 0x13000 -> page */
        mem_ram_write(0x10000 + i0 * 8, 8, 0x11000 | 3);
        mem_ram_write(0x11000 + i1 * 8, 8, 0x12000 | 3);
        mem_ram_write(0x12000 + i2 * 8, 8, 0x13000 | 3);
        mem_ram_write(0x13000 + i3 * 8, 8, target_pa | 3);     /* page desc */

        uint64_t pa; int level;
        int rc = mmu_translate(va, 0x10000, 0, (16ULL) /* T0SZ=16 */, &pa, &level);
        CHECK(rc == 0 && pa == (target_pa | (va & 0xfff)),
              "3-level page walk VA->PA");
        /* fault case: unmapped VA */
        rc = mmu_translate(0x9000000000ULL, 0x10000, 0, 16ULL, &pa, &level);
        CHECK(rc != 0, "page walk translation fault");
    }

    /* 9. SVC exception entry + ERET */
    {
        mem_init();
        cpu_init(&c, 0x8000, 0);
        c.vbar_el1 = 0x9000;
        /* svc #0x100 = 0xd4002001 (verified); eret = 0xd69f03e0 */
        uint32_t prog[] = { 0xd4002001, 0xd69f03e0, 0xd503201f }; /* nop */
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x8000 + i * 4, 4, prog[i]);
        /* vector at 0x9200 (SPx sync) contains: movz x0, #7 = 0xd2e000e0? movz x0,#7 = 0xd2800000 + (7<<5) = 0xd20000e0? compute: imm16=7 -> 7<<5 = 0xe0; 0xd2800000+0xe0 = 0xd28000e0 */
        mem_ram_write(0x9200, 4, 0xd28000e0);   /* movz x0, #7 */
        mem_ram_write(0x9204, 4, 0xd69f03e0);   /* eret */
        cpu_step(&c);   /* svc */
        CHECK(c.pc == 0x9200 && c.esr_el1 == ((0x15ULL << 26) | 0x100 | (1ULL << 25)) &&
              c.elr_el1 == 0x8004, "svc exception entry");
        cpu_step(&c);   /* movz x0,#7 in vector */
        CHECK(c.x[0] == 7, "vector handler runs");
        cpu_step(&c);   /* eret */
        CHECK(c.pc == 0x8004 && c.x[0] == 7, "eret returns to pc+4");
    }

    /* 10. MOVN inverts the complete 32- or 64-bit result */
    {
        mem_init();
        cpu_init(&c, 0x8900, 0);
        /* movn x8, #0 = 0x92800008; movn w8, #0 = 0x12800008 */
        uint32_t prog[] = { 0x92800008, 0x12800008 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x8900 + i * 4, 4, prog[i]);
        c.x[8] = 0x0123456789abcdefULL;
        cpu_step(&c);
        CHECK(c.x[8] == ~0ULL, "movn x8 inverts all 64 bits");
        c.x[8] = 0x0123456789abcdefULL;
        cpu_step(&c);
        CHECK(c.x[8] == 0x00000000ffffffffULL, "movn w8 inverts all 32 bits");
    }

    /* 11. Signed and unsigned 32x32->64 multiply-long */
    {
        mem_init();
        cpu_init(&c, 0x8a00, 0);
        /* smull x24, w26, w10 = 0x9b2a7f58
         * umull x24, w26, w10 = 0x9baa7f58
         * umaddl x8, w0, w8, x19 = 0x9ba84c08 */
        uint32_t prog[] = { 0x9b2a7f58, 0x9baa7f58, 0x9ba84c08 };
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x8a00 + i * 4, 4, prog[i]);
        c.x[26] = 0xfffffffeULL;
        c.x[10] = 3;
        cpu_step(&c);
        CHECK(c.x[24] == (uint64_t)-6, "smull signed negative product");
        cpu_step(&c);
        CHECK(c.x[24] == 0x2fffffffaULL, "umull unsigned product");
        c.x[0] = 3;
        c.x[8] = 4;
        c.x[19] = 5;
        cpu_step(&c);
        CHECK(c.x[8] == 17, "umaddl accumulates product");
    }

    /* 12. Signed and unsigned 64x64->128 multiply-high */
    {
        mem_init();
        cpu_init(&c, 0x8b00, 0);
        /* smulh x8, x20, x8 = 0x9b487e88
         * umulh x8, x20, x8 = 0x9bc87e88 */
        uint32_t prog[] = { 0x9b487e88, 0x9bc87e88 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x8b00 + i * 4, 4, prog[i]);
        c.x[20] = ~0ULL;
        c.x[8] = 2;
        cpu_step(&c);
        CHECK(c.x[8] == ~0ULL, "smulh signed high half");
        c.x[20] = ~0ULL;
        c.x[8] = 2;
        cpu_step(&c);
        CHECK(c.x[8] == 1, "umulh unsigned high half");
    }

    /* 13. ASIMD modified-immediate lane replication */
    {
        mem_init();
        cpu_init(&c, 0x8c00, 0);
        /* movi.2s v0, #1 = 0x0f000420
         * movi.8h v0, #1 = 0x4f008420 */
        uint32_t prog[] = { 0x0f000420, 0x4f008420 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x8c00 + i * 4, 4, prog[i]);
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x0000000100000001ULL && c.v[0][1] == 0,
              "movi.2s replicates 32-bit lanes");
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x0001000100010001ULL &&
              c.v[0][1] == 0x0001000100010001ULL,
              "movi.8h replicates halfword lanes");
    }

    /* 14. ASIMD DUP general-register replication */
    {
        mem_init();
        cpu_init(&c, 0x8d00, 0);
        /* dup.2d v0, x8 = 0x4e080d00 */
        mem_ram_write(0x8d00, 4, 0x4e080d00);
        c.x[8] = 0x1122334455667788ULL;
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x1122334455667788ULL &&
              c.v[0][1] == 0x1122334455667788ULL,
              "dup.2d replicates both 64-bit lanes");
    }

    /* 15. ASIMD variable unsigned shift-left */
    {
        mem_init();
        cpu_init(&c, 0x8e00, 0);
        /* ush l.2d v0, v0, v1 = 0x6ee14400 */
        mem_ram_write(0x8e00, 4, 0x6ee14400);
        c.v[0][0] = 1;
        c.v[0][1] = 2;
        c.v[1][0] = 3;
        c.v[1][1] = 1;
        cpu_step(&c);
        CHECK(c.v[0][0] == 8 && c.v[0][1] == 4,
              "ushl.2d shifts each 64-bit lane");
    }

    /* 16. ASIMD vector narrowing */
    {
        mem_init();
        cpu_init(&c, 0x8f00, 0);
        /* xtn.2s v0, v0 = 0x0ea12800 */
        mem_ram_write(0x8f00, 4, 0x0ea12800);
        c.v[0][0] = 0x1122334455667788ULL;
        c.v[0][1] = 0x99aabbccddeeff00ULL;
        cpu_step(&c);
        CHECK(c.v[0][0] == 0xddeeff0055667788ULL && c.v[0][1] == 0,
              "xtn.2s keeps low word of each source lane");
    }

    /* 17. ASIMD per-element addition */
    {
        mem_init();
        cpu_init(&c, 0x9000, 0);
        /* add.2s v0, v0, v1 = 0x0ea18400 */
        mem_ram_write(0x9000, 4, 0x0ea18400);
        c.v[0][0] = 0x00000002ffffffffULL;
        c.v[1][0] = 0x0000000300000001ULL;
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x0000000500000000ULL && c.v[0][1] == 0,
              "add.2s wraps and adds each 32-bit lane");
    }

    /* 18. ASIMD unsigned compare-higher, including the high bit */
    {
        mem_init();
        cpu_init(&c, 0x8800, 0);
        /* cmhi.16b v0, v0, v1 = 0x6e213400
         * cmhi.8b  v2, v2, v3 = 0x2e233442 */
        uint32_t prog[] = { 0x6e213400, 0x2e233442 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x8800 + i * 4, 4, prog[i]);
        c.v[0][0] = 0x0007067f80ff0080ULL;
        c.v[0][1] = 0x0102030405060708ULL;
        c.v[1][0] = 0x007f0080ff00017fULL;
        c.v[1][1] = 0x0102030405060708ULL;
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x00ff0000ff00ffULL && c.v[0][1] == 0,
              "cmhi.16b unsigned byte lanes");
        c.v[2][0] = 0x8080808080808080ULL;
        c.v[3][0] = 0x7f7f7f7f7f7f7f7fULL;
        cpu_step(&c);
        CHECK(c.v[2][0] == ~0ULL && c.v[2][1] == 0,
              "cmhi.8b treats 0x80 as unsigned");
    }

    /* 19. ASIMD CNT/UADDLV and scalar FMOV used by load accounting */
    {
        mem_init();
        cpu_init(&c, 0x9100, 0);
        uint32_t prog[] = { 0x0e205800, 0x2e303800, 0x1e260009 };
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x9100 + i * 4, 4, prog[i]);
        /* Bytes 80 20 10 08 04 02 01 03 have popcounts 1 1 1 1 1 1 1 2. */
        c.v[0][0] = 0x0301020408102080ULL;
        c.v[0][1] = 0;
        cpu_step(&c);
        CHECK(c.v[0][0] == 0x0201010101010101ULL && c.v[0][1] == 0,
              "cnt.8b counts each byte");
        cpu_step(&c);
        CHECK(c.v[0][0] == 9 && c.v[0][1] == 0,
              "uaddlv.8b sums all byte lanes");
        cpu_step(&c);
        CHECK(c.x[9] == 9, "fmov w9, s0 reads the sum");
    }

    /* 20. ASIMD LD4/ST4 byte structure load/store and writeback */
    {
        mem_init();
        cpu_init(&c, 0x9200, 0);
        uint32_t prog[] = { 0x4c400040, 0x4cdf0040, 0x4c000040 };
        for (unsigned i = 0; i < 3; i++)
            mem_ram_write(0x9200 + i * 4, 4, prog[i]);
        for (int i = 0; i < 64; i++)
            mem_ram_write(0x9300 + i, 1, (uint64_t)i);
        c.x[2] = 0x9300;
        cpu_step(&c); /* ld4.16b {v0-v3}, [x2] */
        int ld4_ok = 1;
        for (int lane = 0; lane < 16; lane++)
            for (int j = 0; j < 4; j++)
                if (((c.v[j][lane >> 3] >> ((lane & 7) * 8)) & 0xff) !=
                    (uint64_t)(lane * 4 + j)) ld4_ok = 0;
        CHECK(ld4_ok, "ld4.16b deinterleaves four vectors");
        cpu_step(&c); /* ld4.16b {v0-v3}, [x2], #64 */
        CHECK(c.x[2] == 0x9340, "ld4 immediate post-index writes back 64");
        cpu_step(&c); /* st4.16b {v0-v3}, [x2] */
        int st4_ok = 1;
        for (int lane = 0; lane < 16; lane++)
            for (int j = 0; j < 4; j++)
                if (mem_ram_read(0x9340 + lane * 4 + j, 1) !=
                    (uint64_t)(lane * 4 + j)) st4_ok = 0;
        CHECK(st4_ok, "st4.16b interleaves four vectors");
    }

    /* 21. ASIMD USHLL/USHLL2 and SHL immediate */
    {
        mem_init();
        cpu_init(&c, 0x9400, 0);
        uint32_t prog[] = { 0x2f08a404, 0x6f08a406, 0x2f10a4c7, 0x4f385484 };
        for (unsigned i = 0; i < 4; i++)
            mem_ram_write(0x9400 + i * 4, 4, prog[i]);
        for (int i = 0; i < 8; i++) {
            c.v[0][0] |= (uint64_t)(i + 1) << (i * 8);
            c.v[0][1] |= (uint64_t)(i + 9) << (i * 8);
        }
        cpu_step(&c); /* ushll.8h v4, v0, #0 */
        int ushll_ok = 1;
        for (int i = 0; i < 8; i++) {
            int bit = i * 16;
            if (((c.v[4][bit >> 6] >> (bit & 63)) & 0xffff) !=
                (uint64_t)(i + 1)) ushll_ok = 0;
        }
        CHECK(ushll_ok, "ushll.8b to halfwords uses low source half");
        cpu_step(&c); /* ushll2.8h v6, v0, #0 */
        int ushll2_ok = 1;
        for (int i = 0; i < 8; i++) {
            int bit = i * 16;
            if (((c.v[6][bit >> 6] >> (bit & 63)) & 0xffff) !=
                (uint64_t)(i + 9)) ushll2_ok = 0;
        }
        CHECK(ushll2_ok, "ushll2.8h uses high source half");
        cpu_step(&c); /* ushll.4s v7, v6, #0 */
        int ushll_word_ok = 1;
        for (int i = 0; i < 4; i++)
            if (((c.v[7][0] >> (i * 32)) & 0xffffffffULL) !=
                (uint64_t)(i + 9)) ushll_word_ok = 0;
        CHECK(ushll_word_ok, "ushll.4s widens halfwords to words");
        c.v[4][0] = 0x0000000200000001ULL;
        c.v[4][1] = 0x0000000400000003ULL;
        cpu_step(&c); /* shl.4s v4, v4, #24 */
        CHECK(c.v[4][0] == 0x0200000001000000ULL &&
              c.v[4][1] == 0x0400000003000000ULL,
              "shl.4s shifts each 32-bit lane");
    }

    /* 22. ASIMD SHLL/SHLL2 sign extension and source-half selection */
    {
        mem_init();
        cpu_init(&c, 0x9500, 0);
        uint32_t prog[] = { 0x2e613808, 0x6e613809 };
        for (unsigned i = 0; i < 2; i++)
            mem_ram_write(0x9500 + i * 4, 4, prog[i]);
        uint16_t lo[4] = { 1, 0xffff, 0x8000, 0x7fff };
        uint16_t hi[4] = { 2, 0xfffe, 0x8001, 0x7ffe };
        for (int i = 0; i < 4; i++) {
            c.v[0][0] |= (uint64_t)lo[i] << (i * 16);
            c.v[0][1] |= (uint64_t)hi[i] << (i * 16);
        }
        cpu_step(&c); /* shll.4s v8, v0, #16 */
        uint32_t expected_lo[4] = { 0x00010000, 0xffff0000, 0x80000000, 0x7fff0000 };
        int shll_ok = 1;
        for (int i = 0; i < 4; i++)
            if ((uint32_t)(c.v[8][0] >> (i * 32)) != expected_lo[i]) shll_ok = 0;
        CHECK(shll_ok, "shll.4s sign-extends low halfwords");
        cpu_step(&c); /* shll2.4s v9, v0, #16 */
        uint32_t expected_hi[4] = { 0x00020000, 0xfffe0000, 0x80010000, 0x7ffe0000 };
        int shll2_ok = 1;
        for (int i = 0; i < 4; i++)
            if ((uint32_t)(c.v[9][0] >> (i * 32)) != expected_hi[i]) shll2_ok = 0;
        CHECK(shll2_ok, "shll2.4s sign-extends high halfwords");
    }

    /* 23. ASIMD EXT and UMOV byte lanes used by constant-time compare */
    {
        mem_init();
        cpu_init(&c, 0x9600, 0);
        uint32_t prog[] = { 0x6e004001, 0x0e033c09, 0x0e013c0a, 0x0e053c0b };
        for (unsigned i = 0; i < 4; i++)
            mem_ram_write(0x9600 + i * 4, 4, prog[i]);
        for (int i = 0; i < 16; i++)
            c.v[0][i >> 3] |= (uint64_t)i << ((i & 7) * 8);
        cpu_step(&c); /* ext.16b v1, v0, v0, #8 */
        int ext_ok = 1;
        for (int i = 0; i < 16; i++) {
            int expected = (i + 8) & 15;
            if (((c.v[1][i >> 3] >> ((i & 7) * 8)) & 0xff) !=
                (uint64_t)expected) ext_ok = 0;
        }
        CHECK(ext_ok, "ext.16b rotates the two vector halves");
        cpu_step(&c); /* umov.b w9, v0[1] */
        cpu_step(&c); /* umov.b w10, v0[0] */
        cpu_step(&c); /* umov.b w11, v0[2] */
        CHECK(c.x[9] == 1 && c.x[10] == 0 && c.x[11] == 2,
              "umov.b extracts the requested byte lanes");
    }

    /* 24. Immediate MSR SPSel/DAIF forms used by the reset path */
    {
        mem_init();
        cpu_init(&c, 0x9700, 0);
        uint32_t prog[] = { 0xd50040bf, 0x9100001f, 0xd50041bf,
                            0x9100003f, 0xd5034fdf, 0xd5034fff };
        for (unsigned i = 0; i < 6; i++)
            mem_ram_write(0x9700 + i * 4, 4, prog[i]);
        c.sp[0] = 0x1000;
        c.sp[1] = 0x2000;
        c.x[0] = 0x1111;
        c.x[1] = 0x2222;
        cpu_step(&c); /* msr SPSel, #0 */
        cpu_step(&c); /* mov sp, x0 */
        cpu_step(&c); /* msr SPSel, #1 */
        cpu_step(&c); /* mov sp, x1 */
        CHECK(c.sp[0] == 0x1111 && c.sp[1] == 0x2222 && c.sp_sel == 1,
              "immediate SPSel selects SP0 and SP_EL1 correctly");
        cpu_step(&c); /* msr DAIFSet, #0xf */
        CHECK(c.daif == 0x3c0, "immediate DAIFSet masks all interrupt bits");
        cpu_step(&c); /* msr DAIFClr, #0xf */
        CHECK(c.daif == 0, "immediate DAIFClr clears interrupt bits");
    }

    /* 25. XNU GDB trap uses an uncategorized synchronous exception */
    {
        mem_init();
        cpu_init(&c, 0x9800, 0);
        c.sp_sel = 1;
        c.vbar_el1 = 0x9900;
        mem_ram_write(0x9800, 4, 0xe7ffdeffU);
        cpu_step(&c);
        CHECK(c.pc == 0x9b00 && c.elr_el1 == 0x9800 &&
              (c.esr_el1 >> 26) == 0,
              "GDB trap enters sync vector with ELR at trap PC");
    }

    fprintf(stderr, "self-test: %d tests, %d failures\n", g_tests, g_failures);
    if (g_failures) {
        fprintf(stderr, "SELF-TEST FAILED\n");
        exit(1);
    }
    fprintf(stderr, "SELF-TEST PASSED\n");
}

/* ------------------------------------------------------------------ */
/* run loop                                                            */
/* ------------------------------------------------------------------ */

static void print_summary(const char *dir)
{
    cpu_t *c = &g_cpu;
    fprintf(stderr, "\n=========== EMULATOR SUMMARY ===========\n");
    fprintf(stderr, "instructions retired: %llu\n", (unsigned long long)c->insns);
    fprintf(stderr, "final PC: 0x%llx\n", (unsigned long long)c->pc);
    fprintf(stderr, "SCTLR_EL1=0x%llx (M=%d) VBAR_EL1=0x%llx\n",
            (unsigned long long)c->sctlr_el1, (int)(c->sctlr_el1 & 1),
            (unsigned long long)c->vbar_el1);
    fprintf(stderr, "ESR=0x%llx ELR=0x%llx FAR=0x%llx\n",
            (unsigned long long)c->esr_el1, (unsigned long long)c->elr_el1,
            (unsigned long long)c->far_el1);
    fprintf(stderr, "TPIDR_EL1=0x%llx timer_ticks=0x%llx DAIF=0x%llx\n",
            (unsigned long long)c->tpidr_el1,
            (unsigned long long)timer_count(),
            (unsigned long long)c->daif);
    uint64_t cpu_datap = 0, base_timebase = 0, pa = 0;
    int level = -1;
    if (mmu_translate(c->tpidr_el1 + 0x218, c->ttbr0_el1, c->ttbr1_el1,
                      c->tcr_el1, &pa, &level) == 0) {
        cpu_datap = mem_ram_read(pa, 8);
        if (mmu_translate(cpu_datap + 0x58, c->ttbr0_el1, c->ttbr1_el1,
                          c->tcr_el1, &pa, &level) == 0)
            base_timebase = mem_ram_read(pa, 8);
    }
    fprintf(stderr, "thread.CpuDatap=0x%llx thread.cpu_base_timebase=0x%llx\n",
            (unsigned long long)cpu_datap, (unsigned long long)base_timebase);
    fprintf(stderr, "gc_initialized=%llu gc_enabled=%llu serialmode=%llu serial_console_enabled=%llu ramoops={%08x,%u,%u}\n",
            (unsigned long long)mem_ram_read(0x10f40130ULL, 1),
            (unsigned long long)mem_ram_read(0x10f40134ULL, 4),
            (unsigned long long)mem_ram_read(0x10454c10ULL, 4),
            (unsigned long long)mem_ram_read(0x10454fe0ULL, 4),
            (unsigned int)mem_ram_read(0xac0be000ULL, 4),
            (unsigned int)mem_ram_read(0xac0be004ULL, 4),
            (unsigned int)mem_ram_read(0xac0be008ULL, 4));
    fprintf(stderr, "halt reason: %s\n", g_halt_why[0] ? g_halt_why : "(budget/other)");
    fprintf(stderr, "top recent PCs:");
    for (int i = 0; i < 16; i++) {
        int idx = (c->pc_ring_idx - 16 + i) & 63;
        fprintf(stderr, " %llx", (unsigned long long)c->pc_ring[idx]);
    }
    if (g_mmu_trace) {
        static const uint64_t tables[] = { 0x10457000, 0x10458000, 0x10459000, 0x1045c000 };
        for (unsigned t = 0; t < sizeof(tables) / sizeof(tables[0]); t++) {
            fprintf(stderr, "[pages] table 0x%llx\n", (unsigned long long)tables[t]);
            for (int i = 0; i < 512; i++) {
                uint64_t d = mem_ram_read(tables[t] + (uint64_t)i * 8, 8);
                if (d) fprintf(stderr, "  [%03x] = 0x%llx\n", i,
                               (unsigned long long)d);
            }
        }
    }
    fprintf(stderr, "\nmost frequent unmapped MMIO pages:\n");
    mem_mmio_freq_report(stderr);
    sdhc_stats(stderr);
    mem_dump_debug_files(dir);
    fprintf(stderr, "=======================================\n");
}

static void run_loop(uint64_t max_insns)
{
    uint64_t start = g_cpu.insns;
    while (!g_halted && (g_cpu.insns - start) < max_insns) {
        cpu_step(&g_cpu);
        /* interrupt delivery check (every instruction; cheap) */
        if (!g_halted && !(g_cpu.daif & 0x80)) {
            int id = gic_pending_deliverable();
            if (id >= 0) {
                fprintf(stderr, "[irq] delivering intid %d at pc=0x%llx tick=%llu\n",
                        id, (unsigned long long)g_cpu.pc,
                        (unsigned long long)timer_count());
                cpu_take_irq(&g_cpu);
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */

int main(int argc, char **argv)
{
    const char *boot_img = NULL;
    const char *cmdline = NULL;
    const char *log_path = NULL;
    const char *dir = ".";
    const char *emmc_img = "emmc.img";
    uint64_t max_insns = 500000000ULL;
    int selftest_mode = 0, load_only = 0, trace_mmu = 0;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--boot-img") && i + 1 < argc)
            boot_img = argv[++i];
        else if (!strcmp(argv[i], "--cmdline") && i + 1 < argc)
            cmdline = argv[++i];
        else if (!strcmp(argv[i], "--max-insns") && i + 1 < argc)
            max_insns = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--ticks-per-insn") && i + 1 < argc)
            g_ticks_per_insn = strtoull(argv[++i], NULL, 0);
        else if (!strcmp(argv[i], "--ptimer-intid") && i + 1 < argc)
            timer_set_ptimer_intid(atoi(argv[++i]));
        else if (!strcmp(argv[i], "--trace-mmu"))
            trace_mmu = 1;
        else if (!strcmp(argv[i], "--log") && i + 1 < argc)
            log_path = argv[++i];
        else if (!strcmp(argv[i], "--dir") && i + 1 < argc)
            dir = argv[++i];
        else if (!strcmp(argv[i], "--emmc-img") && i + 1 < argc)
            emmc_img = argv[++i];
        else if (!strcmp(argv[i], "--selftest"))
            selftest_mode = 1;
        else if (!strcmp(argv[i], "--load-only"))
            load_only = 1;
        else {
            fprintf(stderr, "unknown argument: %s\n", argv[i]);
            return 2;
        }
    }
    g_mmu_trace = trace_mmu;

    if (selftest_mode) {
        selftest();
        return 0;
    }

    if (!boot_img) {
        fprintf(stderr, "usage: %s --boot-img PATH [--cmdline STR] "
                "[--max-insns N] [--ticks-per-insn N] [--selftest] "
                "[--load-only] [--log FILE] [--emmc-img PATH]\n", argv[0]);
        return 2;
    }

    mem_init();
    gic_init();
    timer_init();
    if (sdhc_init(emmc_img) != 0) {
        fprintf(stderr, "sdhc_init failed\n");
        return 1;
    }

    if (log_path) {
        g_logfile = fopen(log_path, "wb");
        if (!g_logfile) {
            fprintf(stderr, "cannot open log file %s\n", log_path);
            return 1;
        }
    }

    struct load_result res;
    if (loader_load(boot_img, cmdline, &res) != 0)
        return 1;

    if (load_only) {
        fprintf(stderr, "\n[M1] load-only verification:\n");
        fprintf(stderr, "  seg0 dst PA=0x%llx size=0x%llx (expect 0x10204000/0x240000): %s\n",
                (unsigned long long)res.seg0_pa,
                (unsigned long long)res.seg0_size,
                (res.seg0_pa == 0x10204000ULL && res.seg0_size == 0x240000ULL)
                ? "OK" : "MISMATCH");
        fprintf(stderr, "  entry_pa=0x%llx (expect 0x10691488): %s\n",
                (unsigned long long)res.entry_pa,
                res.entry_pa == 0x10691488ULL ? "OK" : "MISMATCH");
        fprintf(stderr, "  adt_pa=0x%llx (expect 0x114c4000): %s\n",
                (unsigned long long)res.adt_pa,
                res.adt_pa == 0x114c4000ULL ? "OK" : "MISMATCH");
        fprintf(stderr, "  ba_pa=0x%llx (expect 0x114c9000): %s\n",
                (unsigned long long)res.ba_pa,
                res.ba_pa == 0x114c9000ULL ? "OK" : "MISMATCH");
        fprintf(stderr, "  deviceTreeP(VA)=0x%llx (expect 0xfffffff0082c4000): %s\n",
                (unsigned long long)res.deviceTreeP_va,
                res.deviceTreeP_va == 0xfffffff0082c4000ULL ? "OK" : "MISMATCH");
        /* boot_args hex dump summary */
        uint8_t ba[736];
        mem_ram_copy_out(res.ba_pa, ba, sizeof(ba));
        fprintf(stderr, "  boot_args dump (first 128 bytes):\n");
        for (int i = 0; i < 128; i += 16) {
            fprintf(stderr, "    %04x: ", i);
            for (int j = 0; j < 16; j++)
                fprintf(stderr, "%02x ", ba[i + j]);
            fprintf(stderr, "\n");
        }
        return 0;
    }

    cpu_init(&g_cpu, res.entry_pa, res.ba_pa);
    fprintf(stderr, "[main] starting execution at entry_pa=0x%llx with "
            "boot_args at 0x%llx\n",
            (unsigned long long)res.entry_pa, (unsigned long long)res.ba_pa);

    run_loop(max_insns);

    print_summary(dir);
    if (g_logfile)
        fclose((FILE *)g_logfile);
    return g_halted ? 1 : 0;
}
