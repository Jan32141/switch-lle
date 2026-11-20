/*
 * Benchmark kernel (EL1). Builds 4 KiB-granule page tables like an OS
 * would, starts the EL0 workload on every core, serves its SVCs and a
 * 1 kHz timer interrupt, prints when each phase ends and powers off.
 */
#include "../common/regs.h"

#define GICD 0x50041000u
#define GICC 0x50042000u

#define USER_BASE 0x80400000ul
#define USER_SIZE 0x01000000ul /* 16 MiB of 4 KiB pages */

extern char __user_start[], __user_end[];
extern void enter_user(void (*entry)(uint64_t), uint64_t sp, uint64_t arg) __attribute__((noreturn));
extern void user_main(uint64_t core);

static uint64_t l1[512] __attribute__((aligned(4096)));
static uint64_t l2[512] __attribute__((aligned(4096)));
static uint64_t l3_image[512] __attribute__((aligned(4096)));
static uint64_t l3_user[USER_SIZE >> 21][512] __attribute__((aligned(4096)));

static volatile uint32_t tables_ready;
static volatile uint32_t cores_done;
static volatile uint32_t print_lock;
static volatile uint64_t ticks[4];
static volatile uint64_t svcs[4];

#define AF (1ul << 10)
#define SH (3ul << 8)
#define NORMAL (1ul << 2)
#define AP_EL0_RW (1ul << 6)
#define AP_RO (3ul << 6)
#define PXN (1ul << 53)
#define UXN (1ul << 54)
#define NG (1ul << 11)

static void lock(void)
{
    while (__atomic_exchange_n(&print_lock, 1, __ATOMIC_ACQUIRE))
        ;
}

static void unlock(void)
{
    __atomic_store_n(&print_lock, 0, __ATOMIC_RELEASE);
}

static inline uint64_t cntpct(void)
{
    uint64_t v;
    __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(v));
    return v;
}

static void build_tables(void)
{
    /* [0, 2 GiB): devices, EL1 only. */
    l1[0] = 0x00000000ul | 1 | AF | PXN | UXN;
    l1[1] = 0x40000000ul | 1 | AF | PXN | UXN;
    l1[2] = (uint64_t)l2 | 3;
    l1[3] = 0xc0000000ul | 1 | AF | SH | NORMAL | UXN;
    /* The image: 4 KiB pages, EL0 code read-only and EL0-executable. */
    for (uint64_t i = 0; i < 512; i++) {
        uint64_t pa = 0x80000000ul + (i << 12);
        int user = pa >= (uint64_t)__user_start && pa < (uint64_t)__user_end;
        l3_image[i] = pa | 3 | AF | SH | NORMAL | (user ? AP_RO | PXN | NG : UXN);
    }
    l2[0] = (uint64_t)l3_image | 3;
    for (uint64_t i = 1; i < 512; i++)
        l2[i] = (0x80000000ul + (i << 21)) | 1 | AF | SH | NORMAL | UXN;
    /* EL0 data: 4 KiB pages, read-write at EL0, never executable. */
    for (uint64_t t = 0; t < (USER_SIZE >> 21); t++) {
        for (uint64_t i = 0; i < 512; i++) {
            uint64_t pa = USER_BASE + (t << 21) + (i << 12);
            l3_user[t][i] = pa | 3 | AF | SH | NORMAL | AP_EL0_RW | PXN | UXN | NG;
        }
        l2[(USER_BASE - 0x80000000ul) / 0x200000 + t] = (uint64_t)l3_user[t] | 3;
    }
}

static void mmu_on(void)
{
    uint64_t mair = 0x00 | (0xfful << 8); /* 0: Device-nGnRnE, 1: Normal WB */
    /* T0SZ=25 (39-bit), WBWA, inner shareable, 4 KiB, no TTBR1 walks, 36-bit PA. */
    uint64_t tcr = 25 | (1 << 8) | (1 << 10) | (3 << 12) | (1ul << 23) | (1ul << 32);
    __asm__ volatile("msr mair_el1, %0\n"
                     "msr tcr_el1, %1\n"
                     "msr ttbr0_el1, %2\n"
                     "dsb sy\n"
                     "tlbi vmalle1\n"
                     "dsb sy\n"
                     "isb\n"
                     "mrs x9, sctlr_el1\n"
                     "orr x9, x9, #(1 << 0)\n"
                     "orr x9, x9, #(1 << 2)\n"
                     "orr x9, x9, #(1 << 12)\n"
                     "msr sctlr_el1, x9\n"
                     "isb\n" ::"r"(mair),
                     "r"(tcr), "r"((uint64_t)l1 | (1ul << 48))
                     : "x9", "memory");
}

static void timer_on(void)
{
    REG32(GICD + 0x100) = 1u << 30; /* PPI 30: EL1 physical timer */
    REG32(GICC + 0x04) = 0xff;
    REG32(GICC + 0x00) = 1;
    __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(19200ul));
    __asm__ volatile("msr cntp_ctl_el0, %0" ::"r"(1ul));
    __asm__ volatile("msr cntkctl_el1, %0" ::"r"(3ul)); /* EL0 counter access */
}

static uint64_t core_id(void)
{
    uint64_t v;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(v));
    return v & 3;
}

void irq_handler(uint64_t *frame)
{
    (void)frame;
    uint32_t iar = REG32(GICC + 0x0c);
    if ((iar & 0x3ff) == 30) {
        ticks[core_id()]++;
        __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(19200ul));
    }
    REG32(GICC + 0x10) = iar;
}

void kernel_fault(uint64_t *frame)
{
    uint64_t esr, far;
    __asm__ volatile("mrs %0, esr_el1; mrs %1, far_el1" : "=r"(esr), "=r"(far));
    lock();
    printf("[bench] core %lu: kernel fault ESR=%lx FAR=%lx ELR=%lx\n", core_id(), esr, far, frame[31]);
    unlock();
    for (;;)
        __asm__ volatile("wfi");
}

static uint64_t t_start;

static void pmic_power_off(void)
{
    const uint32_t i2c = I2C5;
    REG32(i2c + 0x04) = 0x3c << 1;
    REG32(i2c + 0x0c) = 0x41 | (1 << 1) << 8;
    REG32(i2c + 0x00) = (1 << 1) | 0x2800;
    REG32(i2c + 0x8c) = 0x25;
    while (REG32(i2c + 0x8c) & 1)
        ;
    REG32(i2c + 0x00) |= 0x200;
    while (REG32(i2c + 0x1c) & 0x100)
        ;
}

static void user_exit(uint64_t core, uint64_t result)
{
    lock();
    printf("[bench] core %lu done: result %lx, %lu svcs, %lu timer ticks\n", core, result, svcs[core], ticks[core]);
    unlock();
    __atomic_fetch_add(&cores_done, 1, __ATOMIC_SEQ_CST);
    if (core != 0) {
        __asm__ volatile("msr daifset, #2; msr cntp_ctl_el0, xzr");
        for (;;)
            __asm__ volatile("wfi");
    }
    while (__atomic_load_n(&cores_done, __ATOMIC_SEQ_CST) < 4)
        __asm__ volatile("msr daifclr, #2; wfi; msr daifset, #2");
    printf("[bench] all cores done in %lu counter ticks; powering off\n", cntpct() - t_start);
    pmic_power_off();
    for (;;)
        __asm__ volatile("wfi");
}

/* SVCs: 0 exit(result), 1 x0+1, 2 phase(n) printed by core 0. */
void sync_lower(uint64_t *frame)
{
    uint64_t esr;
    __asm__ volatile("mrs %0, esr_el1" : "=r"(esr));
    uint64_t core = core_id();
    if ((esr >> 26) != 0x15) {
        uint64_t far;
        __asm__ volatile("mrs %0, far_el1" : "=r"(far));
        lock();
        printf("[bench] core %lu: user fault ESR=%lx FAR=%lx ELR=%lx\n", core, esr, far, frame[31]);
        unlock();
        user_exit(core, ~0ul);
    }
    svcs[core]++;
    switch (esr & 0xffff) {
    case 0:
        __asm__ volatile("msr daifset, #2");
        user_exit(core, frame[0]);
        break;
    case 1:
        frame[0] += 1;
        break;
    case 2:
        if (core == 0)
            printf("[bench] phase %lu done at %lu\n", frame[0], cntpct() - t_start);
        break;
    }
}

void bench_kernel(uint64_t core)
{
    if (core == 0) {
        printf("[bench] building page tables\n");
        build_tables();
        __atomic_store_n(&tables_ready, 1, __ATOMIC_RELEASE);
        REG32(GICD + 0x000) = 1;
        /* Release cores 1-3 (they enter at the same reset vector). */
        REG32(CAR + 0x454) = (7u << 1) | (7u << 17);
    } else {
        while (!__atomic_load_n(&tables_ready, __ATOMIC_ACQUIRE))
            ;
    }
    mmu_on();
    timer_on();
    if (core == 0)
        t_start = cntpct();
    /* Each core: a 3 MiB slice after the shared first MiB, stack on top. */
    uint64_t slice = USER_BASE + 0x100000 + core * 0x300000;
    enter_user(user_main, slice + 0x300000, core);
}
