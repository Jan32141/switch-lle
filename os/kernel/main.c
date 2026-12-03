/* lleix kernel start. */
#include "kernel.h"

void kmain(void)
{
    printf("\nlleix 0.1 (Tegra X1, AArch64)\n");
    mmu_init();
    fb_init();
    kinit();
    fs_init();
    procinit();
    trap_init();
    timer_init();
    console_init();
    userinit();
    scheduler();
}
