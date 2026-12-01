/* lleix BPMP stage: copy the kernel to DRAM and start Cortex-A57 core 0.
 * (On a real console, start it from hekate's payload menu: hekate has
 * already trained DRAM and powered the CPU cluster.) */
#include "../../fw/common/regs.h"

extern const char a57_blob[], a57_blob_end[];

void main(void)
{
    uart_init();
    uint32_t size = a57_blob_end - a57_blob;
    printf("\n[lleix boot] kernel %u bytes -> 0x80000000\n", size);
    memcpy((void *)0x80000000, a57_blob, size);
    REG32(SB + 0x30) = 0x80000000 | 1; /* SB_AA64_RESET_LOW */
    REG32(SB + 0x34) = 0;              /* SB_AA64_RESET_HIGH */
    REG32(CAR + 0x454) = 0x20010001;   /* RST_CPUG_CMPLX_CLR: core 0 */
    REG32(FLOW + 0x004) = 0x40000000;  /* HALT_COP_EVENTS: stop */
    for (;;)
        ;
}
