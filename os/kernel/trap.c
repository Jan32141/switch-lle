/* Exceptions and interrupts. */
#include "kernel.h"

volatile u64 ticks;

#define CNT_HZ 19200000ul

void gic_enable(int irq)
{
    if (irq >= 32)
        REG8(GICD + 0x800 + irq) = 1; /* ITARGETSR: core 0 */
    REG32(GICD + 0x100 + (irq / 32) * 4) = 1u << (irq % 32);
}

void trap_init(void)
{
    REG32(GICD + 0x000) = 1;
    REG32(GICC + 0x04) = 0xff; /* PMR: everything */
    REG32(GICC + 0x00) = 1;
}

void timer_init(void)
{
    gic_enable(IRQ_TIMER);
    __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(CNT_HZ / TICK_HZ));
    __asm__ volatile("msr cntp_ctl_el0, %0" ::"r"(1ul));
}

/* Handle one interrupt; 1 if it was the timer. */
static int irq_dispatch(void)
{
    u32 iar = REG32(GICC + 0x0c);
    u32 id = iar & 0x3ff;
    int timer = 0;
    if (id == IRQ_TIMER) {
        ticks++;
        __asm__ volatile("msr cntp_tval_el0, %0" ::"r"(CNT_HZ / TICK_HZ));
        wakeup((void *)&ticks);
        timer = 1;
    } else if (id == IRQ_UART_A) {
        console_intr();
    } else if (id == 1023) {
        return 0;
    }
    REG32(GICC + 0x10) = iar;
    return timer;
}

static const char *ec_name(u64 ec)
{
    switch (ec) {
    case 0x00: return "unknown instruction";
    case 0x15: return "svc";
    case 0x20: return "instruction abort (lower EL)";
    case 0x21: return "instruction abort";
    case 0x22: return "pc alignment";
    case 0x24: return "data abort (lower EL)";
    case 0x25: return "data abort";
    case 0x26: return "sp alignment";
    default: return "exception";
    }
}

void kernel_trap(struct trapframe *tf)
{
    u64 esr, far;
    __asm__ volatile("mrs %0, esr_el1; mrs %1, far_el1" : "=r"(esr), "=r"(far));
    printf("\nlleix: kernel %s: esr %lx far %lx pc %lx lr %lx\n", ec_name(esr >> 26), esr, far, tf->elr, tf->x[30]);
    panic("kernel trap");
}

void kernel_irq(struct trapframe *tf)
{
    (void)tf;
    irq_dispatch();
}

void user_trap(struct trapframe *tf)
{
    u64 esr, far;
    __asm__ volatile("mrs %0, esr_el1; mrs %1, far_el1" : "=r"(esr), "=r"(far));
    struct proc *p = myproc();
    u64 ec = esr >> 26;
    if (ec == 0x15) {
        syscall(tf);
    } else {
        int sig = ec == 0x00 ? 4 /* SIGILL */ : (ec == 0x22 || ec == 0x26) ? 7 /* SIGBUS */ : SIGSEGV;
        if (p->sigact[sig].handler <= SIG_IGN)
            printf("%s[%d]: %s at pc %lx (address %lx)\n", p->name, p->pid, ec_name(ec), tf->elr, far);
        p->sigpending |= SIGBIT(sig);
        p->sigmask &= ~SIGBIT(sig); /* a fault cannot be blocked */
    }
    deliver_signals(tf);
}

void user_irq(struct trapframe *tf)
{
    if (irq_dispatch())
        yield();
    deliver_signals(tf);
}
