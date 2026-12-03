/* lleix BPMP stage: copy the kernel to DRAM and start Cortex-A57 core 0.
 * (On a real console, start it from hekate's payload menu: hekate has
 * already trained DRAM and powered the CPU cluster.) */
#include "../../fw/common/regs.h"

extern const char a57_blob[], a57_blob_end[];

/* The kernel is packed in LZ4's block format (tools/lzpack.py). */
static uint32_t unpack(uint8_t *dst, const uint8_t *src, const uint8_t *end)
{
    uint8_t *d = dst;
    while (src < end) {
        uint32_t t = *src++, n = t >> 4;
        if (n == 15) {
            uint32_t b;
            do n += b = *src++;
            while (b == 255);
        }
        while (n--)
            *d++ = *src++;
        if (src >= end)
            break;
        uint32_t off = src[0] | src[1] << 8;
        src += 2;
        n = t & 15;
        if (n == 15) {
            uint32_t b;
            do n += b = *src++;
            while (b == 255);
        }
        const uint8_t *m = d - off;
        for (n += 4; n--;)
            *d++ = *m++;
    }
    return d - dst;
}

void main(void)
{
    uart_init();
    uint32_t size = unpack((uint8_t *)0x80000000, (const uint8_t *)a57_blob, (const uint8_t *)a57_blob_end);
    printf("\n[lleix boot] kernel %u bytes -> 0x80000000\n", size);
    REG32(SB + 0x30) = 0x80000000 | 1; /* SB_AA64_RESET_LOW */
    REG32(SB + 0x34) = 0;              /* SB_AA64_RESET_HIGH */
    REG32(CAR + 0x454) = 0x20010001;   /* RST_CPUG_CMPLX_CLR: core 0 */
    REG32(FLOW + 0x004) = 0x40000000;  /* HALT_COP_EVENTS: stop */
    for (;;)
        ;
}
