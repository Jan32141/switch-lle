/* Physical pages (a free list of 4 KiB pages) and the kernel's mapping. */
#include "kernel.h"

#define POOL_SIZE (256ul << 20)

extern char __kernel_end[];

struct run {
    struct run *next;
};
static struct run *freelist;
static u64 nfree;

void kfree(void *p)
{
    struct run *r = p;
    r->next = freelist;
    freelist = r;
    nfree++;
}

void *kalloc(void)
{
    struct run *r = freelist;
    if (!r)
        return 0;
    freelist = r->next;
    nfree--;
    memset(r, 0, PAGE);
    return r;
}

u64 free_pages(void)
{
    return nfree;
}

void kinit(void)
{
    u64 start = (u64)__kernel_end;
    /* Hand out low addresses first (kfree pushes on the front). */
    for (u64 a = start + POOL_SIZE - PAGE; a >= start; a -= PAGE)
        kfree((void *)a);
    printf("lleix: %lu MiB of memory for pages at %lx\n", POOL_SIZE >> 20, start);
}

/* Descriptor bits */
#define AF (1ul << 10)
#define SH (3ul << 8)
#define NORMAL (1ul << 2) /* MAIR index 1 */
#define PXN (1ul << 53)
#define UXN (1ul << 54)

static u64 kl1[512] __attribute__((aligned(4096)));

/* Level 1 entries 0..3: the first 4 GiB identity mapped, kernel only:
 * registers (device memory) below 2 GiB, DRAM above. */
u64 *kernel_l1_template(void)
{
    return kl1;
}

void mmu_init(void)
{
    kl1[0] = 0x00000000ul | 1 | AF | PXN | UXN;
    kl1[1] = 0x40000000ul | 1 | AF | PXN | UXN;
    kl1[2] = 0x80000000ul | 1 | AF | SH | NORMAL | UXN;
    kl1[3] = 0xc0000000ul | 1 | AF | SH | NORMAL | PXN | UXN;
    u64 mair = 0x00 | (0xfful << 8); /* 0: Device-nGnRnE, 1: Normal WB */
    /* T0SZ=25 (39-bit VA), WBWA, inner shareable, 4 KiB granule, TTBR1
     * walks off (EPD1), 16-bit ASIDs (AS), 36-bit PA. */
    u64 tcr = 25 | (1 << 8) | (1 << 10) | (3 << 12) | (1ul << 23) | (1ul << 32) | (1ul << 36);
    __asm__ volatile("msr mair_el1, %0\n"
                     "msr tcr_el1, %1\n"
                     "msr ttbr0_el1, %2\n"
                     "dsb sy\n"
                     "tlbi vmalle1\n"
                     "dsb sy\n"
                     "isb\n"
                     "mrs x9, sctlr_el1\n"
                     "orr x9, x9, #(1 << 0)\n"  /* M */
                     "orr x9, x9, #(1 << 2)\n"  /* C */
                     "orr x9, x9, #(1 << 12)\n" /* I */
                     "msr sctlr_el1, x9\n"
                     "isb\n" ::"r"(mair),
                     "r"(tcr), "r"((u64)kl1)
                     : "x9", "memory");
}
