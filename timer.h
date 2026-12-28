/* timer.h - ARM architectural timer (virtual + physical), single CPU */
#ifndef OP2_TIMER_H
#define OP2_TIMER_H

#include <stdint.h>

#define TIMER_FREQ      19200000ULL     /* CNTFRQ_EL0 */
#define VTIMER_INTID    20              /* MSM8994_VTIMER_INTID */
#define PTIMER_INTID    30              /* configurable via CLI */

void timer_init(void);
void timer_set_ptimer_intid(int id);

/* Advance the virtual counter by n ticks. Fires pending state changes. */
void timer_advance(uint64_t n);

uint64_t timer_count(void);             /* CNTPCT_EL0 / CNTVCT_EL0 */

/* System register access (called from cpu.c MRS/MSR handlers) */
uint64_t timer_sysreg_read(uint32_t key);   /* key = encoding without Rt */
int      timer_sysreg_write(uint32_t key, uint64_t val);

/* Is the virtual timer interrupt currently asserted (level)? */
int timer_vtimer_pending(void);
/* Physical timer */
int timer_ptimer_pending(void);

#endif
