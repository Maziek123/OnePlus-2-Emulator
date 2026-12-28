/* sdhci.c - SDHCI/eMMC device model for the OnePlus 2 XNU emulator.
 *
 * See sdhci.h for scope. Register map follows the offsets used by
 * xnu/bsd/dev/op2_emmc.c (SDHC_REG_BASE = 0xf9824900).
 *
 * Interrupt status bits (driver's definitions):
 *   RESPONSE   = bit0   command complete
 *   DATA_END   = bit1   transfer complete
 *   SPACE_AVAIL= bit4   write FIFO has room
 *   DATA_AVAIL = bit5   read FIFO has data
 *   ERROR      = bit15
 *   ADMA_ERROR = bit25
 * DATA_AVAIL / SPACE_AVAIL are level-qualified on read: they are
 * reported while a PIO read/write transfer is active, which is what
 * the driver's per-sector polling expects.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include "sdhci.h"

/* ---- disk image geometry ---- */
#define SECTOR       512u
/* GPT: LBA0 MBR, LBA1 header, LBA2..33 entries (128 x 128B),
 * first usable 34.  userdata @2048 (512 MiB), modem @1050624 (64 MiB). */
#define IMG_SECTORS  0x110000ULL          /* ~2.1 GiB sparse */
#define ENTRY_LBA    2ULL
#define N_ENTRIES    128u
#define UD_FIRST     2048ULL
#define UD_COUNT     0x100000ULL          /* 512 MiB */
#define MD_FIRST     (UD_FIRST + UD_COUNT)
#define MD_COUNT     0x20000ULL           /* 64 MiB */

/* ---- SDHCI register offsets ---- */
#define R_DMA_ADDR    0x00
#define R_BLOCK_SIZE  0x04
#define R_BLOCK_COUNT 0x06
#define R_ARGUMENT    0x08
#define R_XFER_MODE   0x0C
#define R_COMMAND     0x0E
#define R_RESPONSE    0x10
#define R_BUFFER      0x20
#define R_PSTATE      0x24
#define R_HOST_CTRL   0x28
#define R_POWER       0x29
#define R_CLK_CTRL    0x2C
#define R_TIMEOUT     0x2E
#define R_SW_RESET    0x2F
#define R_INT_STATUS  0x30
#define R_INT_ENABLE  0x34
#define R_SIG_ENABLE  0x38
#define R_CAPS        0x40
#define R_ADMA_ERR    0x54
#define R_ADMA_ADDR   0x58
#define R_HOST_CTRL2  0x3E
#define R_HOST_VER    0xFE

/* transfer mode bits */
#define TM_DMA        (1u << 0)
#define TM_BLK_CNT_EN (1u << 1)
#define TM_AUTO_CMD12 (1u << 2)
#define TM_READ       (1u << 4)
#define TM_MULTI      (1u << 5)

/* command flags (low byte of COMMAND write) */
#define CMD_RESP_MASK 0x03

/* int status bits */
#define INT_RESPONSE    0x00000001u
#define INT_DATA_END    0x00000002u
#define INT_SPACE_AVAIL 0x00000010u
#define INT_DATA_AVAIL  0x00000020u

/* card status (R1): TRAN state + ready for data */
#define CARD_STAT      0x00000900u
#define CARD_STAT_BUSY 0x00000100u

static FILE     *g_disk;
static uint8_t   g_regs[SDHC_SIZE];     /* backing store for plain regs */
static uint32_t  g_resp[4];
static uint32_t  g_int_status;          /* stored (W1C) bits only */

/* PIO transfer state: 0 none, 1 read, 2 write */
static int       g_xfer;
static uint32_t  g_cur_lba;
static uint32_t  g_sec_left;
static uint32_t  g_blk_size = 512;
static uint32_t  g_byte_off;            /* read: offset within sector */
static uint8_t   g_sec_cache[SECTOR];   /* read sector cache */
static int       g_sec_valid;
static uint32_t  g_sec_lba;
static uint8_t   g_wsec[SECTOR];        /* write accumulation */
static uint32_t  g_woff;

static uint64_t cmd_count, data_cmds, pio_reads, pio_writes;

/* ------------------------------------------------------------------ */
/* disk image                                                          */
/* ------------------------------------------------------------------ */

static void wr16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, v); wr16(p + 2, v >> 16); }
static void wr64(uint8_t *p, uint64_t v) { wr32(p, v); wr32(p + 4, v >> 32); }

static void disk_pwrite(uint64_t lba, const void *buf)
{
    if (pwrite(fileno(g_disk), buf, SECTOR, (off_t)(lba * SECTOR)) != SECTOR)
        fprintf(stderr, "[sdhci] disk write failed lba=%llu\n",
                (unsigned long long)lba);
}

static void disk_pread(uint64_t lba, void *buf)
{
    if (pread(fileno(g_disk), buf, SECTOR, (off_t)(lba * SECTOR)) != SECTOR)
        memset(buf, 0, SECTOR);
}

/* GPT helpers: build a protective MBR + header + entries for a fresh
 * image. The driver only checks the header signature and entry sizes,
 * but we write a well-formed table anyway. */
static void gpt_guid(uint8_t *p, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    /* little-endian fields, then big-endian tail (GUID wire format) */
    wr32(p, a); wr32(p + 4, b); wr32(p + 8, c);
    p[12] = (d >> 8) & 0xff; p[13] = d & 0xff;
    p[14] = 0x01; p[15] = 0x00;
}

static void gpt_entry(uint8_t *e, const uint8_t type[16], uint64_t first,
                      uint64_t last, const char *name)
{
    memset(e, 0, 128);
    memcpy(e, type, 16);
    /* unique guid: derive from first lba */
    wr32(e + 16, 0x11111111); wr32(e + 20, 0x2222); wr16(e + 24, 0x3333);
    e[26] = 0x44; e[27] = 0x55; e[28] = 0x66; e[29] = 0x77;
    wr64(e + 32, first);
    wr64(e + 40, last);
    wr64(e + 48, 0);                     /* attributes */
    for (int i = 0; name[i] && i < 36; i++) {
        e[56 + i * 2] = (uint8_t)name[i];
        e[57 + i * 2] = 0;
    }
}

static void image_write_gpt(void)
{
    static uint8_t sec[SECTOR];
    uint8_t entries[N_ENTRIES][128];
    memset(entries, 0, sizeof(entries));

    /* Microsoft basic data partition type GUID */
    static const uint8_t basic[16] = {
        0xa2, 0xa0, 0xd0, 0xeb, 0xe5, 0xb9, 0x33, 0x44,
        0x87, 0xc0, 0x68, 0xb6, 0xb7, 0x26, 0x99, 0xc7 };
    gpt_entry(entries[0], basic, UD_FIRST, UD_FIRST + UD_COUNT - 1, "userdata");
    gpt_entry(entries[1], basic, MD_FIRST, MD_FIRST + MD_COUNT - 1, "modem");

    /* LBA0: protective MBR */
    memset(sec, 0, SECTOR);
    sec[0x1be] = 0x00; sec[0x1bf] = 0x00; sec[0x1c0] = 0x02; sec[0x1c1] = 0x00;
    sec[0x1c2] = 0xee; sec[0x1c3] = 0xfe; sec[0x1c6] = 0xff; sec[0x1c7] = 0xff;
    sec[0x1c8] = 0xff; sec[0x1c9] = 0xff; sec[0x1ca] = 0xff; sec[0x1cb] = 0x00;
    wr32(sec + 0x1c6, 1); wr32(sec + 0x1ca, 0xffffffffu);
    sec[0x1fe] = 0x55; sec[0x1ff] = 0xaa;
    disk_pwrite(0, sec);

    /* LBA1: GPT header (driver's struct layout, little-endian) */
    memset(sec, 0, SECTOR);
    wr64(sec + 0,   0x5452415020494645ULL);  /* "EFI PART" */
    wr32(sec + 8,   0x00010000);             /* revision 1.0 */
    wr32(sec + 12,  92);                     /* header size */
    wr32(sec + 16,  0);                      /* crc (unchecked) */
    wr64(sec + 24,  1);                      /* my_lba */
    wr64(sec + 32,  IMG_SECTORS - 1);        /* alternate_lba */
    wr64(sec + 40,  34);                     /* first_usable_lba */
    wr64(sec + 48,  IMG_SECTORS - 34);       /* last_usable_lba */
    /* disk_guid left zero */
    wr64(sec + 72,  ENTRY_LBA);              /* partition_entry_lba */
    wr32(sec + 80,  N_ENTRIES);
    wr32(sec + 84,  128);                    /* sizeof_partition_entry */
    wr32(sec + 88,  0);                      /* entries crc */
    disk_pwrite(1, sec);

    /* LBA2..33: partition entries, 4 per sector */
    for (uint32_t s = 0; s < (N_ENTRIES * 128 + SECTOR - 1) / SECTOR; s++) {
        memset(sec, 0, SECTOR);
        for (uint32_t i = 0; i < 4; i++) {
            uint32_t e = s * 4 + i;
            if (e < N_ENTRIES)
                memcpy(sec + i * 128, entries[e], 128);
        }
        disk_pwrite(ENTRY_LBA + s, sec);
    }
    fprintf(stderr, "[sdhci] created disk image: userdata LBA %llu+%llu, modem LBA %llu+%llu\n",
            (unsigned long long)UD_FIRST, (unsigned long long)UD_COUNT,
            (unsigned long long)MD_FIRST, (unsigned long long)MD_COUNT);
}

int sdhc_init(const char *path)
{
    if (!path) path = "emmc.img";
    g_disk = fopen(path, "r+b");
    if (!g_disk) {
        g_disk = fopen(path, "w+b");
        if (!g_disk) {
            fprintf(stderr, "[sdhci] cannot open %s\n", path);
            return -1;
        }
        if (ftruncate(fileno(g_disk), (off_t)(IMG_SECTORS * SECTOR)) != 0) {
            fprintf(stderr, "[sdhci] ftruncate failed\n");
            fclose(g_disk); g_disk = NULL;
            return -1;
        }
        image_write_gpt();
    } else {
        /* existing image: verify it is at least header-sized */
        if (ftruncate(fileno(g_disk), (off_t)(IMG_SECTORS * SECTOR)) != 0) {
            /* grew or already big enough; ignore */
        }
    }
    memset(g_regs, 0, sizeof(g_regs));
    memset(g_resp, 0, sizeof(g_resp));
    g_int_status = 0;
    g_xfer = 0;
    fprintf(stderr, "[sdhci] eMMC image %s ready (%llu sectors)\n",
            path, (unsigned long long)IMG_SECTORS);
    return 0;
}

/* ------------------------------------------------------------------ */
/* command engine                                                      */
/* ------------------------------------------------------------------ */

static void xfer_start_read(uint32_t lba, uint32_t nblk, uint32_t bsize)
{
    g_xfer = 1;
    g_cur_lba = lba;
    g_sec_left = nblk;
    g_blk_size = bsize ? bsize : SECTOR;
    g_byte_off = 0;
    g_sec_valid = 0;
    g_int_status |= INT_RESPONSE | INT_DATA_AVAIL;
}

static void xfer_start_write(uint32_t lba, uint32_t nblk, uint32_t bsize)
{
    g_xfer = 2;
    g_cur_lba = lba;
    g_sec_left = nblk;
    g_blk_size = bsize ? bsize : SECTOR;
    g_woff = 0;
    memset(g_wsec, 0, sizeof(g_wsec));
    g_int_status |= INT_RESPONSE | INT_SPACE_AVAIL;
}

static void xfer_abort(void)
{
    if (g_xfer) {
        g_xfer = 0;
        g_int_status |= INT_DATA_END;
    }
}

static void cmd_exec(uint32_t cmdval)
{
    uint32_t opcode = (cmdval >> 8) & 0x3F;
    uint32_t flags  = cmdval & 0xFF;
    uint32_t arg    = 0;
    memcpy(&arg, g_regs + R_ARGUMENT, 4);
    uint32_t xmode  = 0;
    memcpy(&xmode, g_regs + R_XFER_MODE, 2);
    uint32_t bcount = 0;
    memcpy(&bcount, g_regs + R_BLOCK_COUNT, 2);
    uint32_t bsize  = 0;
    memcpy(&bsize, g_regs + R_BLOCK_SIZE, 2);
    bsize &= 0xFFF;

    cmd_count++;

    /* response: R1-style status for everything except CID/OCR */
    memset(g_resp, 0, sizeof(g_resp));
    if (opcode == 1) {
        g_resp[0] = 0x80FF8080u;             /* OCR: ready, 3.3-3.6V, sector */
    } else if (opcode == 2) {
        /* CMD2 ALL_SEND_CID: plausible eMMC CID (128 bits in resp[0..3],
         * SDHCI splits MSB-first; driver never reads it). */
        g_resp[0] = 0x0254434du;             /* MID=0x25? kept simple */
        g_resp[1] = 0x53303030u;             /* "S000"-ish serial */
        g_resp[2] = 0x01234567u;
        g_resp[3] = 0x76543210u;
    } else {
        g_resp[0] = CARD_STAT;
        g_resp[3] = CARD_STAT;               /* auto-CMD12 stop status slot */
    }

    /* data commands */
    int has_data = (flags & 0x20) != 0;
    uint32_t nblk = (xmode & TM_BLK_CNT_EN) ? bcount : 1;
    if (nblk == 0) nblk = 1;
    if (has_data && (xmode & TM_DMA)) {
        /* ADMA2 is not advertised; the driver never gets here, but if a
         * stray CMD arrives with DMA mode set, complete it as an error. */
        g_int_status |= INT_RESPONSE | 0x8000u;   /* ERROR */
        return;
    }
    if (has_data && (opcode == 17 || opcode == 18)) {
        xfer_start_read(arg, nblk, bsize);
        data_cmds++;
        return;
    }
    if (has_data && (opcode == 24 || opcode == 25)) {
        xfer_start_write(arg, nblk, bsize);
        data_cmds++;
        return;
    }
    if (opcode == 12) {
        xfer_abort();
        g_int_status |= INT_RESPONSE;
        return;
    }
    g_int_status |= INT_RESPONSE;
}

/* ------------------------------------------------------------------ */
/* PIO data phase                                                       */
/* ------------------------------------------------------------------ */

static uint32_t buf_read32(void)
{
    if (!g_xfer || g_xfer != 1)
        return 0;
    if (!g_sec_valid || g_sec_lba != g_cur_lba) {
        disk_pread(g_cur_lba, g_sec_cache);
        g_sec_lba = g_cur_lba;
        g_sec_valid = 1;
    }
    uint32_t v;
    memcpy(&v, g_sec_cache + g_byte_off, 4);
    g_byte_off += 4;
    pio_reads++;
    if (g_byte_off >= SECTOR) {
        g_byte_off = 0;
        if (--g_sec_left == 0) {
            g_xfer = 0;
            g_int_status |= INT_DATA_END;
        } else {
            g_cur_lba++;
            g_sec_valid = 0;
        }
    }
    return v;
}

static void buf_write32(uint32_t v)
{
    if (!g_xfer || g_xfer != 2)
        return;
    memcpy(g_wsec + g_woff, &v, 4);
    g_woff += 4;
    pio_writes++;
    if (g_woff >= SECTOR) {
        disk_pwrite(g_cur_lba, g_wsec);
        g_woff = 0;
        memset(g_wsec, 0, sizeof(g_wsec));
        if (--g_sec_left == 0) {
            g_xfer = 0;
            g_int_status |= INT_DATA_END;
        } else {
            g_cur_lba++;
        }
    }
}

/* ------------------------------------------------------------------ */
/* register file                                                        */
/* ------------------------------------------------------------------ */

static uint32_t get32(uint64_t off)
{
    uint32_t v;
    memcpy(&v, g_regs + off, 4);
    return v;
}

uint64_t sdhc_read(uint64_t off, int size)
{
    uint32_t v = 0;
    switch (off) {
    case R_PSTATE: {
        v = (1u << 2)                          /* CARD_INSERTED */
          | (g_xfer ? (1u << 1) : 0)           /* DATA_INHIBIT */
          | (g_xfer == 2 ? (1u << 10) : 0)     /* BUFFER_WRITE_EN */
          | (g_xfer == 1 ? (1u << 11) : 0)     /* BUFFER_READ_EN */
          | (1u << 20);                        /* DAT0_LEVEL */
        break;
    }
    case R_INT_STATUS:
        /* level-qualified: DATA_AVAIL while reading, SPACE_AVAIL while
         * writing, plus stored W1C bits (RESPONSE, DATA_END, ...). */
        v = g_int_status
          | (g_xfer == 1 ? INT_DATA_AVAIL : 0)
          | (g_xfer == 2 ? INT_SPACE_AVAIL : 0);
        break;
    case R_RESPONSE + 0x00: v = g_resp[0]; break;
    case R_RESPONSE + 0x04: v = g_resp[1]; break;
    case R_RESPONSE + 0x08: v = g_resp[2]; break;
    case R_RESPONSE + 0x0C: v = g_resp[3]; break;
    case R_BUFFER:
        v = buf_read32();
        break;
    case R_CLK_CTRL:
        v = get32(off) | 0x2;                  /* internal clock stable */
        break;
    case R_SW_RESET:
        v = 0;                                 /* self-clearing */
        break;
    case R_CAPS:
    case R_CAPS + 4:
        v = 0;                                 /* no ADMA2 -> PIO only */
        break;
    case R_ADMA_ERR:
        v = 0;
        break;
    case R_HOST_VER:
        v = 0x0001;
        break;
    default:
        if (off + 4 <= SDHC_SIZE)
            memcpy(&v, g_regs + off, 4);
        break;
    }
    /* narrow the result to the access size at this offset */
    int sh = (int)((off & 3) * 8);
    uint64_t mask = size >= 8 ? ~0ULL : ((1ULL << (size * 8)) - 1);
    return (v >> sh) & mask;
}

void sdhc_write(uint64_t off, int size, uint64_t val)
{
    if (off == R_COMMAND && size == 2) {
        cmd_exec((uint32_t)val);
        return;
    }
    if (off == R_BUFFER && size == 4) {
        buf_write32((uint32_t)val);
        return;
    }
    if (off == R_INT_STATUS) {
        /* W1C: clear the bits the driver wrote back */
        g_int_status &= ~(uint32_t)val;
        return;
    }
    if (off == R_SW_RESET) {
        return;                                /* pretend instant reset */
    }
    /* plain store into the backing file (respect access size) */
    for (int i = 0; i < size && off + i < SDHC_SIZE; i++)
        g_regs[off + i] = (uint8_t)(val >> (8 * i));
}

/* stats for the exit summary */
void sdhc_stats(FILE *f)
{
    fprintf(f, "[sdhci] cmds=%llu data_cmds=%llu pio_reads=%llu pio_writes=%llu xfer=%d\n",
            (unsigned long long)cmd_count, (unsigned long long)data_cmds,
            (unsigned long long)pio_reads, (unsigned long long)pio_writes, g_xfer);
}
