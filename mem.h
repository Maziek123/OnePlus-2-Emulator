/* mem.h - guest physical memory + MMIO dispatch for the OP2 XNU emulator */
#ifndef OP2_MEM_H
#define OP2_MEM_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

/* Guest physical address space: 4 GB, lazily allocated 4 KB host pages.
 * Pointer table: 1<<20 entries x 8 bytes = 8 MB. */
#define MEM_PAGE_BITS   12
#define MEM_PAGE_SIZE   (1ULL << MEM_PAGE_BITS)
#define MEM_NPAGES      (1ULL << (32 - MEM_PAGE_BITS))

/* RAM ceiling: everything below this is plain DRAM (lazy pages).
 * All real MMIO on MSM8994 lives at 0xf9.... and above. */
#define MEM_RAM_LIMIT   0xC0000000ULL

/* MMIO windows */
#define GICD_BASE       0xf9000000ULL
#define GICD_SIZE       0x00002000ULL   /* distributor + its aliases */
#define GICC_BASE       0xf9002000ULL
#define GICC_SIZE       0x00001000ULL
#define PS_HOLD_BASE    0xfc4ab000ULL
#define PS_HOLD_SIZE    0x00001000ULL
#define WATCHDOG_BASE   0xf9017000ULL
#define SPMI_BASE       0xfc4cf800ULL
#define IMEM_COOKIE     0xfe87f65cULL

/* Ramoops persistent console (plain RAM, hooked for stdout) */
#define RAMOOPS_BASE    0xac0be000ULL
#define RAMOOPS_SIZE    0x40000ULL
#define RAMOOPS_DATA    (RAMOOPS_BASE + 12)
#define RAMOOPS_CAPACITY 260000ULL
#define RAMOOPS_DATA_END (RAMOOPS_DATA + RAMOOPS_CAPACITY)

/* Panic log (plain RAM) */
#define PANIC_BASE      0xabf00000ULL
#define PANIC_SIZE      0x100000ULL

/* Initialise memory (allocates pointer table). */
void mem_init(void);

/* Physical memory access, 1/2/4/8 bytes. Handles MMIO first, then RAM.
 * Unaligned accesses are assembled byte by byte. */
uint64_t mem_read(uint64_t pa, int size);
void     mem_write(uint64_t pa, int size, uint64_t val);

/* Direct RAM peek/poke (no MMIO dispatch, no ramoops hook) - used by the
 * loader and the self-test. Allocates pages on write. */
uint64_t mem_ram_read(uint64_t pa, int size);
void     mem_ram_write(uint64_t pa, int size, uint64_t val);
void     mem_ram_zero(uint64_t pa, uint64_t n);

/* Copy to/from guest physical memory (loader use). */
void mem_ram_copy_out(uint64_t pa, void *dst, uint64_t n);
void mem_ram_copy_in(uint64_t pa, const void *src, uint64_t n);

/* Ramoops ring reconstruction at exit: returns malloc'd buffer with the
 * ring contents in linear order (oldest first), length in *out_len.
 * Also dumps the panic log region to a file. */
void mem_dump_debug_files(const char *dir);

/* Set by main: log file handle for ramoops mirroring (may be NULL). */
extern void *g_logfile;

/* Print the most-frequent unmapped MMIO pages (exit summary). */
void mem_mmio_freq_report(FILE *f);

#endif
