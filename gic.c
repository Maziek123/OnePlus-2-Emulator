/* gic.c - minimal GICv2 model for one CPU.
 *
 * GICD is backed by a byte array (0x10000) so IPRIORITYR/ITARGETSR/ICFGR
 * byte accesses work. GICC keeps a small set of registers. Interrupt
 * delivery model (v1): an interrupt is deliverable if
 *   - GICD_CTLR bit0 set, GICC_CTLR bit0 set
 *   - GICD_ISENABLER[intid/32] bit (intid%32) set
 *   - GICD_ISPENDR[intid/32] bit set (pending)
 *   - GICC_PMR == 0xff (reset default; priority filtering ignored)
 * GICC_IAR returns the lowest deliverable intid, marks it active and
 * clears its pending bit; GICC_EOIR clears the active state.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "gic.h"

#define GICD_BYTES      0x10000
#define MAX_INTID       128             /* ITLinesNumber = 3 -> 128 IRQs */

static uint8_t  g_gicd[GICD_BYTES];
static uint32_t g_gicc_ctlr;
static uint32_t g_gicc_pmr = 0xff;
static uint32_t g_gicc_bpr;
static int      g_active_intid = -1;    /* intid currently active, or -1 */

/* GICD register offsets */
#define GICD_CTLR       0x000
#define GICD_TYPER      0x004
#define GICD_ISENABLER  0x100
#define GICD_ICENABLER  0x180
#define GICD_ISPENDR    0x200
#define GICD_ICPENDR    0x280

#define GICC_CTLR       0x00
#define GICC_PMR        0x04
#define GICC_BPR        0x08
#define GICC_IAR        0x0c
#define GICC_EOIR       0x10
#define GICC_RPR        0x14

void gic_init(void)
{
    memset(g_gicd, 0, sizeof(g_gicd));
    g_gicc_ctlr = 0;
    g_gicc_pmr = 0xff;
    g_gicc_bpr = 0;
    g_active_intid = -1;
    /* GICD_TYPER: ITLinesNumber = 3 (128 IRQs) */
    uint32_t typer = 3;
    memcpy(g_gicd + GICD_TYPER, &typer, 4);
}

static uint32_t rd32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

static void wr32(uint8_t *p, uint32_t v)
{
    memcpy(p, &v, 4);
}

uint64_t gicd_read(uint64_t off, int size)
{
    if (off >= GICD_BYTES)
        return 0;
    uint64_t v = 0;
    for (int i = 0; i < size; i++)
        v |= (uint64_t)g_gicd[off + i] << (8 * i);
    return v;
}

void gicd_write(uint64_t off, int size, uint64_t val)
{
    if (off >= GICD_BYTES)
        return;
    if (size == 4 && (off & 3) == 0) {
        uint32_t v = (uint32_t)val;
        if (off == GICD_CTLR) {
            wr32(g_gicd + off, v & 1);
            return;
        }
        if (off >= GICD_ISENABLER && off < GICD_ISENABLER + 0x20) {
            /* set-enable: OR bits */
            uint32_t old = rd32(g_gicd + off);
            wr32(g_gicd + off, old | v);
            return;
        }
        if (off >= GICD_ICENABLER && off < GICD_ICENABLER + 0x20) {
            uint32_t old = rd32(g_gicd + off);
            wr32(g_gicd + off, old & ~v);
            return;
        }
        if (off >= GICD_ISPENDR && off < GICD_ISPENDR + 0x20) {
            uint32_t old = rd32(g_gicd + off);
            wr32(g_gicd + off, old | v);
            return;
        }
        if (off >= GICD_ICPENDR && off < GICD_ICPENDR + 0x20) {
            uint32_t old = rd32(g_gicd + off);
            wr32(g_gicd + off, old & ~v);
            return;
        }
        wr32(g_gicd + off, v);
        return;
    }
    /* byte/halfword writes: plain storage (IPRIORITYR etc.) */
    for (int i = 0; i < size; i++)
        g_gicd[off + i] = (uint8_t)(val >> (8 * i));
}

/* GICv2 priority filtering: an enabled+pending interrupt is deliverable
 * iff its IPRIORITYR value is numerically below the PMR (lower = more
 * urgent). The guest runs with PMR=0xf0 and timer priority 0x80, so a
 * "pmr==0xff only" check would mask every interrupt forever. */
static int intid_deliverable(int i)
{
    uint32_t en = rd32(g_gicd + GICD_ISENABLER + (i / 32) * 4);
    uint32_t pd = rd32(g_gicd + GICD_ISPENDR + (i / 32) * 4);
    if (!(en & (1u << (i % 32))) || !(pd & (1u << (i % 32))))
        return 0;
    int prio = g_gicd[0x400 + i];        /* IPRIORITYR */
    return prio < (int)g_gicc_pmr;
}

/* Highest-urgency deliverable intid, or -1. */
static int gic_first_deliverable(void)
{
    uint32_t ctlr = rd32(g_gicd + GICD_CTLR);
    if (!(ctlr & 1) || !(g_gicc_ctlr & 1))
        return -1;
    int best = -1, best_prio = 0x100;
    for (int i = 0; i < MAX_INTID; i++) {
        if (intid_deliverable(i)) {
            int prio = g_gicd[0x400 + i];
            if (prio < best_prio) {
                best_prio = prio;
                best = i;
            }
        }
    }
    return best;
}

uint64_t gicc_read(uint64_t off, int size)
{
    uint32_t v = 0;
    switch (off) {
    case GICC_CTLR: v = g_gicc_ctlr; break;
    case GICC_PMR:  v = g_gicc_pmr; break;
    case GICC_BPR:  v = g_gicc_bpr; break;
    case GICC_IAR: {
        int id = gic_first_deliverable();
        if (id < 0)
            v = 1023;                   /* spurious */
        else {
            v = (uint32_t)id;
            g_active_intid = id;
            /* clear pending */
            uint32_t pd = rd32(g_gicd + GICD_ISPENDR + (id / 32) * 4);
            pd &= ~(1u << (id % 32));
            wr32(g_gicd + GICD_ISPENDR + (id / 32) * 4, pd);
        }
        break;
    }
    case GICC_RPR:
        v = 0xff;
        break;
    default:
        if (off < 0x100) {
            for (int i = 0; i < size; i++)
                v |= (uint64_t)0 << (8 * i);
        }
        v = 0;
        break;
    }
    (void)size;
    return v;
}

void gicc_write(uint64_t off, int size, uint64_t val)
{
    uint32_t v = (uint32_t)val;
    switch (off) {
    case GICC_CTLR: g_gicc_ctlr = v & 1; break;
    case GICC_PMR:  g_gicc_pmr = v; break;
    case GICC_BPR:  g_gicc_bpr = v; break;
    case GICC_EOIR:
        /* clear active state */
        g_active_intid = -1;
        break;
    default:
        break;
    }
    (void)size;
}

void gic_set_pending(int intid)
{
    if (intid < 0 || intid >= MAX_INTID)
        return;
    uint32_t off = GICD_ISPENDR + (intid / 32) * 4;
    uint32_t pd = rd32(g_gicd + off);
    pd |= (1u << (intid % 32));
    wr32(g_gicd + off, pd);
}

void gic_clear_pending(int intid)
{
    if (intid < 0 || intid >= MAX_INTID)
        return;
    uint32_t off = GICD_ISPENDR + (intid / 32) * 4;
    uint32_t pd = rd32(g_gicd + off);
    pd &= ~(1u << (intid % 32));
    wr32(g_gicd + off, pd);
}

int gic_pending_deliverable(void)
{
    return gic_first_deliverable();
}

int gic_cpu_if_enabled(void)
{
    return (g_gicc_ctlr & 1) != 0;
}

int gic_distributor_enabled(void)
{
    return (rd32(g_gicd + GICD_CTLR) & 1) != 0;
}
