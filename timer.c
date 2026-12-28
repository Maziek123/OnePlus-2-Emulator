/* timer.c - ARM architectural timer.
 *
 * Deterministic virtual counter: advanced by a fixed amount per
 * instruction (--ticks-per-insn, default 1). CNTFRQ_EL0 = 19200000.
 * Virtual timer PPI = INTID 20 (MSM8994). Level-triggered GIC pending
 * state follows ENABLE && !IMASK && (count >= CVAL).
 */
#include <stdio.h>
#include <stdint.h>
#include "timer.h"
#include "gic.h"

static uint64_t g_ticks;
static int      g_ptimer_intid = PTIMER_INTID;

/* timer control state */
static uint64_t g_v_cval, g_p_cval;
static uint32_t g_v_ctl, g_p_ctl;       /* bit0 ENABLE, bit1 IMASK */
static uint32_t g_v_tval, g_p_tval;     /* last written TVAL (for reads) */
static int      g_v_istat, g_p_istat;   /* latched ISTATUS for CTL reads */

/* sysreg keys in MRS encoding form with Rt masked out (matches cpu.c's
 * M_* constants; cpu.c passes key|0x200000). */
#define KEY_CNTFRQ      0xd53be000u
#define KEY_CNTPCT      0xd53be020u
#define KEY_CNTVCT      0xd53be040u
#define KEY_CNTP_CTL    0xd53be220u
#define KEY_CNTP_CVAL   0xd53be240u
#define KEY_CNTV_CTL    0xd53be320u
#define KEY_CNTV_CVAL   0xd53be340u

void timer_init(void)
{
    g_ticks = 0;
    g_v_cval = g_p_cval = 0;
    g_v_ctl = g_p_ctl = 0;
    g_v_tval = g_p_tval = 0;
    g_v_istat = g_p_istat = 0;
}

void timer_set_ptimer_intid(int id)
{
    g_ptimer_intid = id;
}

uint64_t timer_count(void)
{
    return g_ticks;
}

static void update_levels(void)
{
    int v_on = (g_v_ctl & 1) && !(g_v_ctl & 2) && (g_ticks >= g_v_cval);
    int p_on = (g_p_ctl & 1) && !(g_p_ctl & 2) && (g_ticks >= g_p_cval);

    if (v_on && !g_v_istat) {
        gic_set_pending(VTIMER_INTID);
        fprintf(stderr, "[timer] virtual timer fired (intid %d) at tick %llu\n",
                VTIMER_INTID, (unsigned long long)g_ticks);
    } else if (!v_on && g_v_istat) {
        gic_clear_pending(VTIMER_INTID);
    }
    g_v_istat = v_on;

    if (p_on && !g_p_istat) {
        gic_set_pending(g_ptimer_intid);
        fprintf(stderr, "[timer] physical timer fired (intid %d) at tick %llu\n",
                g_ptimer_intid, (unsigned long long)g_ticks);
    } else if (!p_on && g_p_istat) {
        gic_clear_pending(g_ptimer_intid);
    }
    g_p_istat = p_on;
}

void timer_advance(uint64_t n)
{
    g_ticks += n;
    update_levels();
}

int timer_vtimer_pending(void)
{
    return g_v_istat;
}

int timer_ptimer_pending(void)
{
    return g_p_istat;
}

static uint32_t ctl_read_status(uint32_t ctl, uint64_t cval)
{
    uint32_t v = ctl & 3;               /* ENABLE | IMASK */
    if ((ctl & 1) && (g_ticks >= cval))
        v |= 4;                         /* ISTATUS (read-only) */
    return v;
}

uint64_t timer_sysreg_read(uint32_t key)
{
    switch (key) {
    case KEY_CNTFRQ: return TIMER_FREQ;
    case KEY_CNTPCT:
    case KEY_CNTVCT: return g_ticks;
    case KEY_CNTP_CTL:
        return ctl_read_status(g_p_ctl, g_p_cval);
    case KEY_CNTV_CTL:
        return ctl_read_status(g_v_ctl, g_v_cval);
    case KEY_CNTP_CVAL: return g_p_cval;
    case KEY_CNTV_CVAL: return g_v_cval;
    default: return 0xffffffffffffffffULL;  /* not handled */
    }
}

int timer_sysreg_write(uint32_t key, uint64_t val)
{
    switch (key) {
    case KEY_CNTP_CTL:
        g_p_ctl = (uint32_t)val & 3;
        update_levels();
        return 1;
    case KEY_CNTV_CTL:
        g_v_ctl = (uint32_t)val & 3;
        update_levels();
        fprintf(stderr, "[timer] virtual timer ctl write: 0x%x (en=%u mask=%u)\n",
                g_v_ctl, g_v_ctl & 1, (g_v_ctl >> 1) & 1);
        return 1;
    case KEY_CNTP_CVAL:
        g_p_cval = val;
        update_levels();
        return 1;
    case KEY_CNTV_CVAL:
        g_v_cval = val;
        update_levels();
        fprintf(stderr, "[timer] virtual timer cval write: 0x%llx (now %llu)\n",
                (unsigned long long)val, (unsigned long long)g_ticks);
        return 1;
    default:
        return 0;
    }
}
