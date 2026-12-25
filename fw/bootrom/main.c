/*
 * switch-lle's own BootROM for the BPMP (ARM7TDMI), in place of the
 * Tegra X1's mask ROM: a cold boot from eMMC, as a console that is
 * switched on. Written from public documentation only (switchbrew's BCT,
 * Memory layout and Fuses pages, NVIDIA's cbootimage nvboot_bct_t210.h);
 * it contains nothing of the real ROM.
 *
 *   1. eMMC (SDMMC4): card up, boot partition 0 selected.
 *   2. BCT: a copy (0x2800 bytes, BOOT0 + 0x4000 * n) read to IRAM
 *      0x40000100. Its RSA key's SHA-256 must match FUSE_PUBLIC_KEY, and
 *      its RSA-PSS signature (at 0x320) must verify over 0x510..0x2800.
 *   3. Bootloader: an entry of the BCT (0x2330 + 0x12C * n) read from
 *      start block/page to its load address, its own RSA-PSS signature
 *      verified with the same key.
 *   4. SE key slot 14 = the SBK from the fuses, the Boot Information Table
 *      at 0x40000000, then the bootloader's entry point in ARM state.
 *
 * Nothing is skipped: a BCT or bootloader that does not verify is not
 * run (the real ROM would fall back to RCM; this one stops and says why).
 *
 * Open points checked on the first runs: the byte order of the key,
 * signatures and fuse hash in the BCT (both are tried and the one that
 * verifies is reported) and the PSS salt length (taken from the padding).
 */
#include "../common/regs.h"

void rom_jump(uint32_t entry) __attribute__((noreturn));

#define IRAM_BIT 0x40000000u
#define IRAM_BCT 0x40000100u
#define BCT_SIZE 0x2800u
#define BCT_SIGNED 0x510u

/* -------------------------------------------------------------- SDMMC */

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

static void emmc_init_boot0(void)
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
}

/* Read `count` 512-byte sectors from `lba` to `buf` (SDMA, one at a time). */
static int emmc_read(uint32_t lba, uint32_t count, void *buf)
{
    uint8_t *p = buf;
    for (uint32_t i = 0; i < count; i++) {
        REG16(SDMMC4 + 0x04) = 512;
        REG32(SDMMC4 + 0x00) = (uint32_t)(p + 512 * i);
        if (mmc_cmd(17, lba + i, 0x3a, 0x11) == 0xffffffff)
            return -1;
        uint32_t start = get_tmr_us();
        while (!(REG32(SDMMC4 + 0x30) & 2))        /* transfer complete */
            if (get_tmr_us() - start > 100000)
                return -1;
    }
    return 0;
}

/* ---------------------------------------------------- Security Engine */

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

static void sha256(const void *buf, uint32_t len, uint8_t out[32])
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

static void se_set_aes_key(int slot, const uint32_t *words, int n)
{
    for (int i = 0; i < n; i++) {
        REG32(SE + 0x31c) = (slot << 4) | i;   /* CRYPTO_KEYTABLE_ADDR */
        REG32(SE + 0x320) = words[i];          /* CRYPTO_KEYTABLE_DATA */
    }
}

static uint8_t rsa_in[256] __attribute__((aligned(4)));

/* out = in^65537 mod modulus; all three little-endian, 2048 bits. */
static void rsa2048(const uint8_t mod_le[256], const uint8_t in_le[256], uint8_t out_le[256])
{
    REG32(SE + 0x420) = (1u << 6);             /* slot 0, modulus, word 0 */
    for (int i = 0; i < 64; i++) {
        uint32_t w;
        memcpy(&w, mod_le + 4 * i, 4);
        REG32(SE + 0x424) = w;
    }
    REG32(SE + 0x420) = 0;                     /* slot 0, exponent, word 0 */
    REG32(SE + 0x424) = 65537;
    REG32(SE + 0x400) = 0;                     /* RSA_CONFIG: slot 0 */
    REG32(SE + 0x404) = 3;                     /* 2048-bit key */
    REG32(SE + 0x408) = 1;                     /* one exponent word */
    REG32(SE + 0x014) = (4u << 12) | (4u << 2); /* RSA -> RSA registers */
    memcpy(rsa_in, in_le, 256);
    se_run(rsa_in, 256, 0, 0);
    for (int i = 0; i < 64; i++) {
        uint32_t w = REG32(SE + 0x428 + 4 * i);
        memcpy(out_le + 4 * i, &w, 4);
    }
}

/* ------------------------------------------------------------ RSA-PSS */

static void reverse(uint8_t *dst, const uint8_t *src, int n)
{
    for (int i = 0; i < n; i++)
        dst[i] = src[n - 1 - i];
}

static uint8_t mod_le[256] __attribute__((aligned(4))), sig_le[256] __attribute__((aligned(4))), em_le[256] __attribute__((aligned(4))), em[256], db[224], mbuf[40 + 223] __attribute__((aligned(4)));

/*
 * RSASSA-PSS (RFC 8017 9.1.2) with SHA-256, MGF1-SHA-256, a 2048-bit key
 * and e = 65537, over `mhash`; the salt length is whatever the padding
 * holds. `swap`: key and signature are stored big-endian (else
 * little-endian, the SE's order).
 */
static int pss_verify(const uint8_t *key, const uint8_t *sig, const uint8_t mhash[32], int swap)
{
    if (swap) {
        reverse(mod_le, key, 256);
        reverse(sig_le, sig, 256);
    } else {
        memcpy(mod_le, key, 256);
        memcpy(sig_le, sig, 256);
    }
    rsa2048(mod_le, sig_le, em_le);
    reverse(em, em_le, 256);                    /* EM, big-endian */
    if (em[255] != 0xbc || (em[0] & 0x80))
        return 0;
    const uint8_t *h = em + 223;                /* emLen - hLen - 1 */
    /* dbMask = MGF1(H, 223): SHA-256(H || counter) blocks. */
    for (int c = 0; c * 32 < 223; c++) {
        uint8_t in[36], blk[32];
        memcpy(in, h, 32);
        in[32] = 0;
        in[33] = 0;
        in[34] = 0;
        in[35] = c;
        sha256(in, 36, blk);
        for (int i = 0; i < 32 && c * 32 + i < 223; i++)
            db[c * 32 + i] = em[c * 32 + i] ^ blk[i];
    }
    db[0] &= 0x7f;                              /* emBits = 2047 */
    int i = 0;
    while (i < 223 && db[i] == 0)
        i++;
    if (i >= 223 || db[i] != 0x01)
        return 0;
    int salt_len = 223 - i - 1;
    memset(mbuf, 0, 8);
    memcpy(mbuf + 8, mhash, 32);
    memcpy(mbuf + 40, db + i + 1, salt_len);
    uint8_t h2[32];
    sha256(mbuf, 40 + salt_len, h2);
    return memcmp(h, h2, 32) == 0 ? 1 + salt_len : 0;
}

/* 1 + salt length when either byte order verifies (and which, in *swap). */
static int pss_verify_any(const uint8_t *key, const uint8_t *sig, const uint8_t mhash[32], int *swap)
{
    for (int s = 1; s >= 0; s--) {
        int r = pss_verify(key, sig, mhash, s);
        if (r) {
            *swap = s;
            return r;
        }
    }
    return 0;
}

/* -------------------------------------------------------------- fuses */

/* The BCT key's SHA-256 against FUSE_PUBLIC_KEY0..7: 1 = matches, 0 =
 * does not, -1 = nothing fused (all zero). Hashes of the key as stored
 * and reversed, fuse words read as bytes either way, are accepted. */
static int key_matches_fuses(const uint8_t *key)
{
    uint8_t fuse_le[32], fuse_be[32], digest[32], rev[256];
    int zero = 1;
    for (int i = 0; i < 8; i++) {
        uint32_t w = REG32(FUSE + 0x164 + 4 * i);
        if (w)
            zero = 0;
        memcpy(fuse_le + 4 * i, &w, 4);
        fuse_be[4 * i + 0] = w >> 24;
        fuse_be[4 * i + 1] = w >> 16;
        fuse_be[4 * i + 2] = w >> 8;
        fuse_be[4 * i + 3] = w;
    }
    if (zero)
        return -1;
    for (int r = 0; r < 2; r++) {
        if (r) {
            reverse(rev, key, 256);
            sha256(rev, 256, digest);
        } else {
            sha256(key, 256, digest);
        }
        if (!memcmp(digest, fuse_le, 32) || !memcmp(digest, fuse_be, 32))
            return 1;
    }
    return 0;
}

/* --------------------------------------------------------------- main */

static uint32_t rd32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

/* Implemented in rcm.c: enter USB Recovery Mode. */
void rcm_enter(const char *why) __attribute__((noreturn));

static void halt(const char *why) __attribute__((noreturn));
static void halt(const char *why)
{
    rcm_enter(why);
}

static int bct_valid(const uint8_t *bct)
{
    if (rd32(bct + 0x530) != 0x00210001) {
        printf("[rom] BCT: boot data version %x, not 210001\n", rd32(bct + 0x530));
        return 0;
    }
    int fused = key_matches_fuses(bct + 0x210);
    if (fused == 0) {
        printf("[rom] BCT: its RSA key does not match FUSE_PUBLIC_KEY\n");
        return 0;
    }
    uint8_t mhash[32];
    sha256(bct + BCT_SIGNED, BCT_SIZE - BCT_SIGNED, mhash);
    int swap = 0;
    int r = pss_verify_any(bct + 0x210, bct + 0x320, mhash, &swap);
    if (!r) {
        printf("[rom] BCT: RSA-PSS signature does not verify\n");
        return 0;
    }
    printf("[rom] BCT verified (key %s, %s, PSS salt %d bytes)\n", fused > 0 ? "matches the fuses" : "not fused",
           swap ? "big-endian" : "little-endian", r - 1);
    return 1;
}

void main(void)
{
    uart_init();
    printf("[rom] switch-lle BootROM: cold boot from eMMC\n");
    uint32_t t0 = get_tmr_us();
    emmc_init_boot0();

    /* The normal BCT and its backup (BOOT0 blocks 0 and 1). */
    uint8_t *bct = (uint8_t *)IRAM_BCT;
    int copy = -1;
    for (int n = 0; n < 2 && copy < 0; n++) {
        if (emmc_read(n * (0x4000 / 512), BCT_SIZE / 512, bct)) {
            printf("[rom] BCT copy %d: eMMC read failed\n", n);
            continue;
        }
        if (bct_valid(bct))
            copy = n;
    }
    if (copy < 0)
        halt("no valid BCT");

    uint32_t blk_log2 = rd32(bct + 0x534), page_log2 = rd32(bct + 0x538);
    uint32_t used = rd32(bct + 0x232c);
    int chosen = -1;
    uint32_t load = 0, entry = 0;
    for (uint32_t n = 0; n < used && n < 4 && chosen < 0; n++) {
        const uint8_t *bl = bct + 0x2330 + 0x12c * n;
        uint32_t start_blk = rd32(bl + 0x4), start_page = rd32(bl + 0x8), len = rd32(bl + 0xc);
        load = rd32(bl + 0x10);
        entry = rd32(bl + 0x14);
        /* Into IRAM below the end of the bootloader's space, after the BCT. */
        if (len == 0 || len > 0x30000 || load < 0x40010000 || load + len > 0x40040000) {
            printf("[rom] bootloader %d: length %x at %x is not loadable\n", n, len, load);
            continue;
        }
        uint32_t off = (start_blk << blk_log2) + (start_page << page_log2);
        if (emmc_read(off / 512, (len + 511) / 512, (void *)load)) {
            printf("[rom] bootloader %d: eMMC read failed\n", n);
            continue;
        }
        uint8_t mhash[32];
        sha256((void *)load, len, mhash);
        int swap = 0;
        int r = pss_verify_any(bct + 0x210, bl + 0x2c, mhash, &swap);
        if (!r) {
            printf("[rom] bootloader %d: RSA-PSS signature does not verify\n", n);
            continue;
        }
        printf("[rom] bootloader %d verified: %x bytes from BOOT0 %x to %x, entry %x\n", n, len, off, load, entry);
        chosen = n;
    }
    if (chosen < 0)
        halt("no valid bootloader");

    /* SE slot 14: the Secure Boot Key from the fuses (FUSE_PRIVATE_KEY0..3). */
    uint32_t sbk[4];
    for (int i = 0; i < 4; i++)
        sbk[i] = REG32(FUSE + 0x1a4 + 4 * i);
    se_set_aes_key(14, sbk, 4);

    /* The Boot Information Table (switchbrew: Memory layout). */
    uint8_t *bit = (uint8_t *)IRAM_BIT;
    memset(bit, 0, 0x100);
    REG32(IRAM_BIT + 0x00) = 0x00210001;        /* BootRomVersion */
    REG32(IRAM_BIT + 0x04) = 0x00210001;        /* DataVersion */
    REG32(IRAM_BIT + 0x08) = 0x00210001;        /* RcmVersion */
    REG32(IRAM_BIT + 0x0c) = 1;                 /* BootType: cold */
    REG32(IRAM_BIT + 0x10) = 5;                 /* PrimaryDevice: IROM */
    REG32(IRAM_BIT + 0x14) = 4;                 /* SecondaryDevice: SDMMC */
    REG32(IRAM_BIT + 0x18) = t0;                /* BootTimeLogInit */
    REG32(IRAM_BIT + 0x1c) = get_tmr_us();      /* BootTimeLogExit */
    REG32(IRAM_BIT + 0x28) = REG32(CAR + 0x50) >> 28; /* OscFrequency (OSC_CTRL) */
    bit[0x2c] = 1;                              /* DevInitialized */
    bit[0x32] = 1;                              /* BctValid */
    bit[0x33] = 1 << copy;                      /* BctStatus */
    REG32(IRAM_BIT + 0x3c) = 1;                 /* BctLastJournalRead: success */
    REG32(IRAM_BIT + 0x40) = copy;              /* BctBlock */
    REG32(IRAM_BIT + 0x44) = 0;                 /* BctPage */
    REG32(IRAM_BIT + 0x48) = BCT_SIZE;          /* BctSize */
    REG32(IRAM_BIT + 0x4c) = IRAM_BCT;          /* BctPtr */
    REG32(IRAM_BIT + 0x50 + 0x18 * chosen) = 1; /* BlState: loaded */
    bit[0xb0 + 0x25] = 1;                       /* SDMMC: booted from a boot partition */
    REG32(IRAM_BIT + 0xf0) = IRAM_BCT + BCT_SIZE; /* SafeStartAddr */

    printf("[rom] starting the bootloader at %x\n", entry);
    rom_jump(entry);
}
