/* mem.c - guest physical memory + MMIO dispatch + ramoops console hook */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "mem.h"
#include "gic.h"
#include "sdhci.h"

static uint8_t **g_pages;       /* [MEM_NPAGES] -> host 4KB page or NULL */

void *g_logfile = NULL;         /* optional run log file */

/* ---- MMIO logging state (rate limited) ---- */
#define MMIO_LOG_MAX_PER_PAGE 20
#define MMIO_LOG_TOTAL_MAX    2000

struct mmio_page {
    uint64_t base;      /* page base (pa & ~0xfff) */
    int      count;
    uint64_t last_val;  /* last written value (sparse register backing) */
    int      has_val;
    struct mmio_page *next;
};
static struct mmio_page *g_mmio_list = NULL;
static int g_mmio_total = 0;

/* Most frequent unmapped MMIO addresses (for the exit summary) */
#define MMIO_FREQ_MAX 32
struct mmio_freq { uint64_t addr; uint64_t count; };
static struct mmio_freq g_mmio_freq[MMIO_FREQ_MAX];
static int g_mmio_freq_n = 0;

static void mmio_freq_hit(uint64_t addr)
{
    for (int i = 0; i < g_mmio_freq_n; i++) {
        if (g_mmio_freq[i].addr == (addr & ~0xfffULL)) {
            g_mmio_freq[i].count++;
            return;
        }
    }
    if (g_mmio_freq_n < MMIO_FREQ_MAX) {
        g_mmio_freq[g_mmio_freq_n].addr = addr & ~0xfffULL;
        g_mmio_freq[g_mmio_freq_n].count = 1;
        g_mmio_freq_n++;
    }
}

void mem_mmio_freq_report(FILE *f)
{
    /* sort by count desc (simple insertion into output order) */
    for (int i = 0; i < g_mmio_freq_n; i++) {
        int best = i;
        for (int j = i + 1; j < g_mmio_freq_n; j++)
            if (g_mmio_freq[j].count > g_mmio_freq[best].count)
                best = j;
        if (best != i) {
            struct mmio_freq t = g_mmio_freq[i];
            g_mmio_freq[i] = g_mmio_freq[best];
            g_mmio_freq[best] = t;
        }
        fprintf(f, "  0x%08llx : %llu accesses\n",
                (unsigned long long)g_mmio_freq[i].addr,
                (unsigned long long)g_mmio_freq[i].count);
    }
}

static struct mmio_page *mmio_page_find(uint64_t base, int create)
{
    for (struct mmio_page *p = g_mmio_list; p; p = p->next)
        if (p->base == base)
            return p;
    if (!create)
        return NULL;
    struct mmio_page *p = calloc(1, sizeof(*p));
    p->base = base;
    p->next = g_mmio_list;
    g_mmio_list = p;
    return p;
}

/* Unmapped MMIO: rate-limited log + sparse register backing. */
static uint64_t mmio_unmapped_read(uint64_t pa, int size, uint64_t pc)
{
    uint64_t base = pa & ~0xfffULL;
    struct mmio_page *p = mmio_page_find(base, 1);
    mmio_freq_hit(pa);
    if (p->count < MMIO_LOG_MAX_PER_PAGE && g_mmio_total < MMIO_LOG_TOTAL_MAX) {
        fprintf(stderr, "[mmio] unmapped read  pc=0x%llx pa=0x%llx size=%d\n",
                (unsigned long long)pc, (unsigned long long)pa, size);
        p->count++;
        g_mmio_total++;
    }
    if (p->has_val)
        return p->last_val;
    return 0;
}

static void mmio_unmapped_write(uint64_t pa, int size, uint64_t val, uint64_t pc)
{
    uint64_t base = pa & ~0xfffULL;
    struct mmio_page *p = mmio_page_find(base, 1);
    mmio_freq_hit(pa);
    p->last_val = val;
    p->has_val = 1;
    if (p->count < MMIO_LOG_MAX_PER_PAGE && g_mmio_total < MMIO_LOG_TOTAL_MAX) {
        fprintf(stderr, "[mmio] unmapped write pc=0x%llx pa=0x%llx size=%d val=0x%llx\n",
                (unsigned long long)pc, (unsigned long long)pa, size,
                (unsigned long long)val);
        p->count++;
        g_mmio_total++;
    }
}

void mem_init(void)
{
    if (g_pages)
        return;                     /* idempotent */
    g_pages = calloc(MEM_NPAGES, sizeof(uint8_t *));
    if (!g_pages) {
        fprintf(stderr, "mem_init: out of memory\n");
        exit(1);
    }
}

static inline uint8_t *ram_page(uint64_t pa, int create)
{
    uint64_t idx = pa >> MEM_PAGE_BITS;
    if (idx >= MEM_NPAGES)
        return NULL;
    uint8_t *p = g_pages[idx];
    if (!p && create) {
        p = calloc(1, MEM_PAGE_SIZE);
        if (!p) {
            fprintf(stderr, "mem: out of memory allocating guest page 0x%llx\n",
                    (unsigned long long)pa);
            exit(1);
        }
        g_pages[idx] = p;
    }
    return p;
}

/* ---- ramoops console hook ---- */
static void ramoops_hook_write(uint64_t pa, int size, uint64_t val)
{
    /* Extract the bytes of this write that fall inside the ring data
     * range and emit them to stdout + log file, in address order. */
    uint8_t buf[8];
    for (int i = 0; i < size; i++)
        buf[i] = (uint8_t)(val >> (8 * i));
    for (int i = 0; i < size; i++) {
        uint64_t a = pa + i;
        if (a >= RAMOOPS_DATA && a < RAMOOPS_DATA_END) {
            fputc(buf[i], stdout);
            fflush(stdout);
            if (g_logfile) {
                fputc(buf[i], (FILE *)g_logfile);
                fflush((FILE *)g_logfile);
            }
        }
    }
}

/* ---- MMIO dispatch ---- */
static int is_mmio(uint64_t pa)
{
    if (pa >= GICD_BASE && pa < GICD_BASE + GICD_SIZE)
        return 1;
    if (pa >= GICC_BASE && pa < GICC_BASE + GICC_SIZE)
        return 1;
    if (pa >= PS_HOLD_BASE && pa < PS_HOLD_BASE + PS_HOLD_SIZE)
        return 1;
    if (pa >= MEM_RAM_LIMIT)
        return 1;
    return 0;
}

uint64_t mem_read(uint64_t pa, int size)
{
    extern uint64_t g_current_pc;   /* set by cpu.c for logging */

    if (pa >= GICD_BASE && pa < GICD_BASE + GICD_SIZE)
        return gicd_read(pa - GICD_BASE, size);
    if (pa >= GICC_BASE && pa < GICC_BASE + GICC_SIZE)
        return gicc_read(pa - GICC_BASE, size);
    if (pa >= PS_HOLD_BASE && pa < PS_HOLD_BASE + PS_HOLD_SIZE) {
        /* PS_HOLD: reads return 0; writes are handled in mem_write */
        return 0;
    }
    if (pa >= SDHC_BASE && pa < SDHC_BASE + SDHC_SIZE)
        return sdhc_read(pa - SDHC_BASE, size);
    if (is_mmio(pa))
        return mmio_unmapped_read(pa, size, g_current_pc);

    /* RAM */
    uint8_t *page = ram_page(pa, 0);
    if (!page)
        return 0;
    uint64_t off = pa & (MEM_PAGE_SIZE - 1);
    uint64_t v = 0;
    for (int i = 0; i < size; i++)
        v |= (uint64_t)page[off + i] << (8 * i);
    return v;
}

void mem_write(uint64_t pa, int size, uint64_t val)
{
    extern uint64_t g_current_pc;

    if (pa >= GICD_BASE && pa < GICD_BASE + GICD_SIZE) {
        gicd_write(pa - GICD_BASE, size, val);
        return;
    }
    if (pa >= GICC_BASE && pa < GICC_BASE + GICC_SIZE) {
        gicc_write(pa - GICC_BASE, size, val);
        return;
    }
    if (pa >= PS_HOLD_BASE && pa < PS_HOLD_BASE + PS_HOLD_SIZE) {
        fprintf(stderr, "\n[ps_hold] PS_HOLD write pc=0x%llx val=0x%llx -> "
                "power/reset requested, halting emulator cleanly\n",
                (unsigned long long)g_current_pc, (unsigned long long)val);
        extern void op2emu_halt(const char *why);
        op2emu_halt("PS_HOLD power/reset write");
        return;
    }
    if (pa >= SDHC_BASE && pa < SDHC_BASE + SDHC_SIZE) {
        sdhc_write(pa - SDHC_BASE, size, val);
        return;
    }
    if (is_mmio(pa)) {
        mmio_unmapped_write(pa, size, val, g_current_pc);
        return;
    }

    /* RAM write + ramoops console hook */
    if (pa <= 0x114cb600ULL && pa + size > 0x114cb600ULL) {
        static int pte_write_count = 0;
        if (pte_write_count++ < 30)
            fprintf(stderr, "[pte-write] pc=%llx size=%d val=%llx\n",
                    (unsigned long long)g_current_pc, size,
                    (unsigned long long)val);
    }
    if (pa <= 0x110c58f0ULL && pa + size > 0x110c58f0ULL) {
        static int thread_watch_count = 0;
        if (thread_watch_count++ < 50)
            fprintf(stderr, "[thread-watch] pc=%llx size=%d val=%llx\n",
                    (unsigned long long)g_current_pc, size,
                    (unsigned long long)val);
    }
    if (pa + size > RAMOOPS_DATA && pa < RAMOOPS_DATA_END)
        ramoops_hook_write(pa, size, val);

    uint8_t *page = ram_page(pa, 1);
    uint64_t off = pa & (MEM_PAGE_SIZE - 1);
    for (int i = 0; i < size; i++)
        page[off + i] = (uint8_t)(val >> (8 * i));
}

/* ---- raw RAM access (loader / self-test) ---- */
uint64_t mem_ram_read(uint64_t pa, int size)
{
    uint8_t *page = ram_page(pa, 0);
    if (!page)
        return 0;
    uint64_t off = pa & (MEM_PAGE_SIZE - 1);
    uint64_t v = 0;
    for (int i = 0; i < size; i++)
        v |= (uint64_t)page[off + i] << (8 * i);
    return v;
}

void mem_ram_write(uint64_t pa, int size, uint64_t val)
{
    uint8_t *page = ram_page(pa, 1);
    uint64_t off = pa & (MEM_PAGE_SIZE - 1);
    for (int i = 0; i < size; i++)
        page[off + i] = (uint8_t)(val >> (8 * i));
}

void mem_ram_zero(uint64_t pa, uint64_t n)
{
    while (n) {
        uint8_t *page = ram_page(pa, 1);
        uint64_t off = pa & (MEM_PAGE_SIZE - 1);
        uint64_t chunk = MEM_PAGE_SIZE - off;
        if (chunk > n)
            chunk = n;
        memset(page + off, 0, chunk);
        pa += chunk;
        n -= chunk;
    }
}

void mem_ram_copy_out(uint64_t pa, void *dst, uint64_t n)
{
    uint8_t *d = dst;
    while (n) {
        uint8_t *page = ram_page(pa, 0);
        uint64_t off = pa & (MEM_PAGE_SIZE - 1);
        uint64_t chunk = MEM_PAGE_SIZE - off;
        if (chunk > n)
            chunk = n;
        if (page)
            memcpy(d, page + off, chunk);
        else
            memset(d, 0, chunk);
        d += chunk;
        pa += chunk;
        n -= chunk;
    }
}

void mem_ram_copy_in(uint64_t pa, const void *src, uint64_t n)
{
    const uint8_t *s = src;
    while (n) {
        uint8_t *page = ram_page(pa, 1);
        uint64_t off = pa & (MEM_PAGE_SIZE - 1);
        uint64_t chunk = MEM_PAGE_SIZE - off;
        if (chunk > n)
            chunk = n;
        memcpy(page + off, s, chunk);
        s += chunk;
        pa += chunk;
        n -= chunk;
    }
}

/* ---- debug dumps at exit ---- */
void mem_dump_debug_files(const char *dir)
{
    char path[1024];

    /* Ramoops ring, reconstructed oldest-first from {start,size} */
    uint32_t start = (uint32_t)mem_ram_read(RAMOOPS_BASE + 4, 4);
    uint32_t size  = (uint32_t)mem_ram_read(RAMOOPS_BASE + 8, 4);
    if (start >= RAMOOPS_CAPACITY)
        start = 0;
    if (size > RAMOOPS_CAPACITY)
        size = RAMOOPS_CAPACITY;
    uint8_t *ring = malloc(RAMOOPS_CAPACITY + 1);
    if (ring) {
        for (uint32_t i = 0; i < size; i++) {
            uint32_t idx = (start + i) % RAMOOPS_CAPACITY;
            ring[i] = (uint8_t)mem_ram_read(RAMOOPS_DATA + idx, 1);
        }
        ring[size] = 0;
        snprintf(path, sizeof(path), "%s/ramoops-ring.txt", dir);
        FILE *f = fopen(path, "wb");
        if (f) {
            fwrite(ring, 1, size, f);
            fclose(f);
            fprintf(stderr, "[dump] ramoops ring (%u bytes) -> %s\n", size, path);
        }
        free(ring);
    }

    /* Panic log: dump any printable text found in the region */
    snprintf(path, sizeof(path), "%s/panic-log.txt", dir);
    FILE *f = fopen(path, "wb");
    if (f) {
        int printed = 0;
        uint8_t line[256];
        int ln = 0;
        for (uint64_t a = PANIC_BASE; a < PANIC_BASE + PANIC_SIZE; a++) {
            uint8_t c = (uint8_t)mem_ram_read(a, 1);
            if (c == '\n' || c == '\r' || (c >= 32 && c < 127) || c == '\t') {
                if (ln < (int)sizeof(line) - 1)
                    line[ln++] = c;
            } else {
                if (ln > 8) {
                    line[ln] = 0;
                    fwrite(line, 1, ln, f);
                    printed++;
                }
                ln = 0;
            }
        }
        if (ln > 8) {
            line[ln] = 0;
            fwrite(line, 1, ln, f);
            printed++;
        }
        fclose(f);
        fprintf(stderr, "[dump] panic log printable text (%d segments) -> %s\n",
                printed, path);
    }
}
