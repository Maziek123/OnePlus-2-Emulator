/* sdhci.h - SDHCI 3.0 + eMMC device model for the OP2 op2_emmc driver.
 *
 * Emulates the MSM8994 SDHCI register file at PA 0xf9824900 well enough
 * for bsd/dev/op2_emmc.c: command/response, PIO buffer FIFO, present
 * state, interrupts. ADMA2 is NOT advertised (CAPABILITIES bit19 = 0),
 * so the driver stays on the PIO path it uses for single/multi-block
 * reads and writes.
 *
 * Backing store: a raw sector image file (default emmc.img), created
 * with a protective MBR + GPT on first use. Sector = 512 bytes.
 */
#ifndef OP2_SDHCI_H
#define OP2_SDHCI_H

#include <stdint.h>
#include <stdio.h>

#define SDHC_BASE    0xf9824900ULL
#define SDHC_SIZE    0x00000200ULL

/* Open (or create) the disk image and initialise the device.
 * path == NULL uses "emmc.img" in the current directory. */
int  sdhc_init(const char *path);

/* MMIO read/write dispatch for PA inside [SDHC_BASE, SDHC_BASE+SDHC_SIZE). */
uint64_t sdhc_read(uint64_t off, int size);
void     sdhc_write(uint64_t off, int size, uint64_t val);

/* Print device statistics to f (exit summary). */
void     sdhc_stats(FILE *f);

#endif
