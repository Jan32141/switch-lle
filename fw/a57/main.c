/*
 * Demo Cortex-A57 firmware, entered at EL3 on core 0 after the BPMP
 * releases it from reset. Exercises the CCPLEX side of the SoC: GIC-400,
 * the generic timer, multi-core bring-up through CAR, exclusive-monitor
 * spinlocks, the MMU and finally powers the console off through the PMIC.
 */
#include "../common/regs.h"

#define GICD 0x50041000u
#define GICC 0x50042000u

static volatile uint32_t print_lock;
static volatile uint32_t cores_online;
static volatile uint32_t timer_ticks;

static void lock(void)
{
    while (__atomic_exchange_n(&print_lock, 1, __ATOMIC_ACQUIRE))
        ;
}

static void unlock(void)
{
    __atomic_store_n(&print_lock, 0, __ATOMIC_RELEASE);
}

static inline uint64_t read_cntpct(void)
{
    uint64_t v;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(v));
    return v;
}

static inline unsigned current_el(void)
{
    uint64_t v;
    __asm__ volatile("mrs %0, CurrentEL" : "=r"(v));
    return (v >> 2) & 3;
}

void sync_handler(void)
{
    uint64_t esr, elr;
    __asm__ volatile("mrs %0, esr_el3; mrs %1, elr_el3" : "=r"(esr), "=r"(elr));
    printf("[a57] unexpected exception ESR=%lx ELR=%lx\n", esr, elr);
    for (;;)
        ;
}

void irq_handler(void)
{
    uint32_t iar = REG32(GICC + 0x0c);
    if ((iar & 0x3ff) == 30) {
        timer_ticks++;
        /* re-arm for 1 ms (19200 ticks of the 19.2 MHz counter) */
        __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(19200ul));
    }
    REG32(GICC + 0x10) = iar;
}

static void gic_init_cpu(void)
{
    REG32(GICD + 0x100) = 1u << 30;  /* enable PPI 30 (banked) */
    REG32(GICC + 0x04) = 0xff;       /* priority mask */
    REG32(GICC + 0x00) = 1;          /* CPU interface on */
}

/* Identity map with 1 GiB blocks: [0,2G) device, [2G,4G) normal memory. */
static uint64_t l1_table[4] __attribute__((aligned(4096)));

static void mmu_enable(void)
{
    for (uint64_t i = 0; i < 4; i++) {
        uint64_t attr = i < 2 ? (0 << 2) : (1 << 2); /* MAIR index */
        l1_table[i] = (i << 30) | attr | (1 << 10) | (3 << 8) | 1; /* block, AF, ISH */
    }
    uint64_t mair = 0x00 | (0xffull << 8);  /* 0: Device-nGnRnE, 1: Normal WB */
    uint64_t tcr = 32 | (1 << 8) | (1 << 10) | (3 << 12); /* T0SZ=32, WBWA, ISH */
    __asm__ volatile(
        "msr mair_el3, %0\n"
        "msr tcr_el3, %1\n"
        "msr ttbr0_el3, %2\n"
        "isb\n"
        "mrs x9, sctlr_el3\n"
        "orr x9, x9, #(1 << 0)\n"   /* M */
        "orr x9, x9, #(1 << 2)\n"   /* C */
        "orr x9, x9, #(1 << 12)\n"  /* I */
        "msr sctlr_el3, x9\n"
        "isb\n" ::"r"(mair),
        "r"(tcr), "r"((uint64_t)l1_table)
        : "x9", "memory");
}

void a57_secondary(uint64_t id)
{
    lock();
    printf("[a57] core %lu online at EL%u\n", id, current_el());
    unlock();
    __atomic_fetch_add(&cores_online, 1, __ATOMIC_SEQ_CST);
    for (;;)
        __asm__ volatile("wfi");
}

static void pmic_power_off(void)
{
    const uint32_t i2c = I2C5;
    REG32(i2c + 0x04) = 0x3c << 1;               /* MAX77620 */
    REG32(i2c + 0x0c) = 0x41 | (1 << 1) << 8;    /* ONOFFCNFG1 = PWR_OFF */
    REG32(i2c + 0x00) = (1 << 1) | 0x2800;
    REG32(i2c + 0x8c) = 0x25;
    while (REG32(i2c + 0x8c) & 1)
        ;
    REG32(i2c + 0x00) |= 0x200;
    while (REG32(i2c + 0x1c) & 0x100)
        ;
}

void a57_main(void)
{
    uint64_t midr;
    __asm__ volatile("mrs %0, midr_el1" : "=r"(midr));
    printf("[a57] core 0 at EL%u, MIDR %lx\n", current_el(), midr);

    /* Generic timer interrupt through the GIC, routed to EL3. */
    REG32(GICD + 0x000) = 1;
    gic_init_cpu();
    __asm__ volatile("msr scr_el3, %0" ::"r"((uint64_t)(1 << 1))); /* IRQ -> EL3 */
    __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(19200ul));
    __asm__ volatile("msr cntp_ctl_el0, %0" ::"r"(1ul));
    __asm__ volatile("msr daifclr, #2");
    uint64_t t0 = read_cntpct();
    while (timer_ticks < 3)
        __asm__ volatile("wfi");
    __asm__ volatile("msr daifset, #2");
    __asm__ volatile("msr cntp_ctl_el0, %0" ::"r"(0ul));
    printf("[a57] 3 timer interrupts in %lu counter ticks\n", read_cntpct() - t0);

    /* Bring up cores 1-3: they share the reset vector programmed by the BPMP. */
    REG32(CAR + 0x454) = (7u << 1) | (7u << 17);
    while (__atomic_load_n(&cores_online, __ATOMIC_SEQ_CST) < 3)
        ;
    lock();
    printf("[a57] all 4 cores online\n");
    unlock();

    mmu_enable();
    static uint8_t a[256], b[256];
    for (int i = 0; i < 256; i++)
        a[i] = (uint8_t)(i * 7);
    memcpy(b, a, sizeof(b));
    printf("[a57] MMU on, memcpy %s\n", memcmp(a, b, sizeof(a)) == 0 ? "ok" : "FAILED");

    printf("[a57] powering off via PMIC\n");
    pmic_power_off();
    for (;;)
        __asm__ volatile("wfi");
}
