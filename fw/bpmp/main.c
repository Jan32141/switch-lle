/*
 * Demo BPMP firmware ("mini bootloader"), runs as an RCM payload at
 * 0x40010000 on the ARM7TDMI boot processor. It exercises the hardware the
 * way real boot code does and then hands over to the Cortex-A57 cluster:
 *
 *   chip id (APB_MISC) -> fuses -> PMIC over I2C -> Security Engine
 *   (SHA-256, AES) -> eMMC BOOT0 over SDMMC4 -> start CCPLEX core 0
 *
 * Everything here is written from the public register documentation.
 */
#include "../common/regs.h"

extern const uint8_t a57_blob[], a57_blob_end[];

/* ---------------------------------------------------------------- I2C */

static int i2c_xfer(uint32_t base, uint8_t addr, uint32_t data, int len, int read)
{
    REG32(base + 0x04) = (addr << 1) | (read ? 1 : 0); /* CMD_ADDR0 */
    if (!read)
        REG32(base + 0x0c) = data;                     /* CMD_DATA1 */
    REG32(base + 0x00) = ((len - 1) << 1) | (read ? 0x40 : 0) | 0x2800; /* CNFG */
    REG32(base + 0x8c) = 0x25;                         /* CONFIG_LOAD */
    while (REG32(base + 0x8c) & 1)
        ;
    REG32(base + 0x00) |= 0x200;                       /* SEND */
    while (REG32(base + 0x1c) & 0x100)                 /* STATUS.BUSY */
        ;
    return (REG32(base + 0x1c) & 0xf) ? -1 : 0;
}

static int i2c_read_reg(uint32_t base, uint8_t addr, uint8_t reg)
{
    if (i2c_xfer(base, addr, reg, 1, 0))
        return -1;
    if (i2c_xfer(base, addr, 0, 1, 1))
        return -1;
    return REG32(base + 0x0c) & 0xff;
}

/* ------------------------------------------------------ Security Engine */

struct se_ll {
    uint32_t num;  /* entries - 1 */
    uint32_t addr;
    uint32_t size;
};

static struct se_ll in_ll, out_ll;

static void se_run(const void *src, uint32_t src_len, void *dst, uint32_t dst_len)
{
    in_ll.num = 0;
    in_ll.addr = (uint32_t)src;
    in_ll.size = src_len;
    out_ll.num = 0;
    out_ll.addr = (uint32_t)dst;
    out_ll.size = dst_len;
    REG32(SE + 0x018) = (uint32_t)&in_ll;
    REG32(SE + 0x024) = (uint32_t)&out_ll;
    REG32(SE + 0x010) = REG32(SE + 0x010);   /* clear INT_STATUS */
    REG32(SE + 0x008) = 1;                   /* OPERATION = START */
    while (!(REG32(SE + 0x010) & 0x10))      /* OP_DONE */
        ;
}

static void se_sha256(const void *buf, uint32_t len, uint8_t out[32])
{
    REG32(SE + 0x014) = (5u << 24) | (3u << 12) | (1u << 2); /* SHA256 -> HASH_REG */
    REG32(SE + 0x200) = 1;                                   /* HW_INIT_HASH */
    REG32(SE + 0x204) = len * 8;
    REG32(SE + 0x208) = 0;
    REG32(SE + 0x214) = len * 8;
    REG32(SE + 0x218) = 0;
    se_run(buf, len, 0, 0);
    for (int i = 0; i < 8; i++) {
        uint32_t w = REG32(SE + 0x030 + 4 * i);
        out[4 * i + 0] = w >> 24;
        out[4 * i + 1] = w >> 16;
        out[4 * i + 2] = w >> 8;
        out[4 * i + 3] = w;
    }
}

static void se_set_key(int slot, const uint8_t *key, int len)
{
    for (int i = 0; i < len / 4; i++) {
        uint32_t w;
        memcpy(&w, key + 4 * i, 4);
        REG32(SE + 0x31c) = (slot << 4) | i;
        REG32(SE + 0x320) = w;
    }
}

static void se_aes128_ecb_encrypt(int slot, const void *in, void *out)
{
    REG32(SE + 0x014) = (1u << 12);            /* AES_ENC, KEY128, DST memory */
    REG32(SE + 0x304) = (slot << 24) | 0x100;  /* CORE_SEL encrypt */
    REG32(SE + 0x318) = 0;                     /* one block */
    se_run(in, 16, out, 16);
}

/* ------------------------------------------------------------- SDMMC */

static uint32_t mmc_cmd(uint32_t idx, uint32_t arg, uint32_t flags, uint32_t tm)
{
    REG32(SDMMC4 + 0x30) = 0xffffffff;
    REG32(SDMMC4 + 0x08) = arg;
    REG32(SDMMC4 + 0x0c) = tm | (((idx << 8) | flags) << 16);
    uint32_t start = get_tmr_us();
    while (!(REG32(SDMMC4 + 0x30) & 1)) {
        if (get_tmr_us() - start > 100000)
            return 0xffffffff;
    }
    return REG32(SDMMC4 + 0x10);
}

static int emmc_read_boot0(uint32_t lba, void *buf)
{
    REG16(SDMMC4 + 0x2c) = 0x0001;                 /* internal clock on */
    while (!(REG16(SDMMC4 + 0x2c) & 2))
        ;
    REG16(SDMMC4 + 0x2c) |= 0x0004;                /* SD clock on */
    mmc_cmd(0, 0, 0x00, 0);
    for (int tries = 0; tries < 100; tries++)
        if (mmc_cmd(1, 0x40ff8080, 0x02, 0) & 0x80000000)
            break;
    mmc_cmd(2, 0, 0x09, 0);
    mmc_cmd(3, 1 << 16, 0x1a, 0);
    mmc_cmd(7, 1 << 16, 0x1b, 0);
    mmc_cmd(6, (3 << 24) | (179 << 16) | (1 << 8), 0x1b, 0); /* PARTITION_CONFIG = BOOT0 */
    REG16(SDMMC4 + 0x04) = 512;
    REG32(SDMMC4 + 0x00) = (uint32_t)buf;           /* SDMA address */
    mmc_cmd(17, lba, 0x3a, 0x11);                   /* read, DMA */
    while (!(REG32(SDMMC4 + 0x30) & 2))             /* transfer complete */
        ;
    return 0;
}

/* -------------------------------------------------------------- main */

static void hexdump(const uint8_t *p, int n)
{
    for (int i = 0; i < n; i++)
        printf("%02x", p[i]);
    printf("\n");
}

void main(void)
{
    uart_init();
    printf("\n[bpmp] switch-lle demo payload\n");

    uint32_t hidrev = REG32(APB_MISC + 0x804);
    printf("[bpmp] chip id %x rev %d (%s)\n", (hidrev >> 8) & 0xff, (hidrev >> 4) & 0xf,
           ((hidrev >> 4) & 0xf) >= 2 ? "T210B01/Mariko" : "T210/Erista");
    printf("[bpmp] fuse SKU %x, security mode %d\n", REG32(FUSE + 0x110), REG32(FUSE + 0x1a0));

    int cid = i2c_read_reg(I2C5, 0x3c, 0x5d);
    printf("[bpmp] MAX77620 PMIC CID1 = %x\n", cid);

    static const char msg[] = "abc";
    uint8_t digest[32];
    se_sha256(msg, 3, digest);
    printf("[bpmp] SE SHA-256(\"abc\") = ");
    hexdump(digest, 32);

    static const uint8_t key[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    static const uint8_t pt[16] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                                   0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff};
    static uint8_t ct[16];
    se_set_key(5, key, 16);
    se_aes128_ecb_encrypt(5, pt, ct);
    printf("[bpmp] SE AES-128(FIPS-197) = ");
    hexdump(ct, 16);

    static uint8_t sector[512] __attribute__((aligned(16)));
    emmc_read_boot0(0, sector);
    printf("[bpmp] eMMC BOOT0 LBA0: ");
    hexdump(sector, 16);

    uint32_t t0 = get_tmr_us();
    usleep(1000);
    printf("[bpmp] slept %u us\n", get_tmr_us() - t0);

    /* Hand over to the Cortex-A57: copy the image, program the AArch64
     * reset vector, release core 0 from reset and stop ourselves. */
    uint32_t size = a57_blob_end - a57_blob;
    memcpy((void *)0x80000000, a57_blob, size);
    printf("[bpmp] starting CCPLEX (%u byte image)\n", size);
    REG32(SB + 0x30) = 0x80000000 | 1;   /* SB_AA64_RESET_LOW */
    REG32(SB + 0x34) = 0;                /* SB_AA64_RESET_HIGH */
    REG32(CAR + 0x454) = 0x20010001;     /* RST_CPUG_CMPLX_CLR: core 0 */
    REG32(FLOW + 0x004) = 0x40000000;    /* HALT_COP_EVENTS: stop */
    for (;;)
        ;
}
