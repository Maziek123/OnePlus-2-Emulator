/* gic.h - minimal GICv2 model for one CPU (MSM8994 GICD/GICC) */
#ifndef OP2_GIC_H
#define OP2_GIC_H

#include <stdint.h>

void gic_init(void);

/* MMIO accessors (offset from GICD_BASE / GICC_BASE) */
uint64_t gicd_read(uint64_t off, int size);
void     gicd_write(uint64_t off, int size, uint64_t val);
uint64_t gicc_read(uint64_t off, int size);
void     gicc_write(uint64_t off, int size, uint64_t val);

/* Set/clear a pending interrupt (level-triggered state lives in GICD). */
void gic_set_pending(int intid);
void gic_clear_pending(int intid);

/* Is there a deliverable interrupt for this CPU? Returns intid or -1.
 * Marks nothing; the caller performs the exception entry and then
 * reads GICC_IAR itself (like the guest does). */
int gic_pending_deliverable(void);

/* Called by the CPU on exception return / EOIR handling is guest-driven;
 * this just exposes state for the timer. */
int gic_cpu_if_enabled(void);
int gic_distributor_enabled(void);

#endif
