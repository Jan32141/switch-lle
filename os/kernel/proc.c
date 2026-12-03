/* Processes: address spaces, scheduling, fork / exit / wait, signals. */
#include "kernel.h"

struct proc proc[NPROC];
static char kstacks[NPROC][KSTACK] __attribute__((aligned(16)));
static struct context sched_ctx;
static struct proc *cur;
static struct proc *initproc;
static int nextpid = 1;

extern void swtch(struct context *old, struct context *new);
extern void trapret(void);

struct proc *myproc(void)
{
    return cur;
}

/* ------------------------------------------------------------ memory */

#define AF (1ul << 10)
#define SH (3ul << 8)
#define NORMAL (1ul << 2)
#define AP_EL0_RW (1ul << 6)
#define NG (1ul << 11)
#define PXN (1ul << 53)
#define PTE_USER (3 | AF | SH | NORMAL | AP_EL0_RW | NG | PXN)
#define ADDR(e) ((u64 *)((e) & 0x0000fffffffff000ul))
#define PTE_SHARED (1ul << 55) /* software bit: not ours to free (the framebuffer) */
#define UNCACHED (2ul << 2)    /* MAIR index 2: normal, non-cacheable */

static int user_l1_index(int i)
{
    return i == 0 || i >= 4;
}

u64 *uvm_new(void)
{
    u64 *l1 = kalloc();
    if (l1)
        for (int i = 1; i < 4; i++)
            l1[i] = kernel_l1_template()[i];
    return l1;
}

static u64 *next_level(u64 *table, int i, int alloc)
{
    if (!(table[i] & 1)) {
        if (!alloc)
            return 0;
        u64 *t = kalloc();
        if (!t)
            return 0;
        table[i] = (u64)t | 3;
    }
    return ADDR(table[i]);
}

u64 *uvm_pte(u64 *l1, u64 va, int alloc)
{
    if (!user_va(va))
        return 0;
    u64 *l2 = next_level(l1, (va >> 30) & 511, alloc);
    if (!l2)
        return 0;
    u64 *l3 = next_level(l2, (va >> 21) & 511, alloc);
    if (!l3)
        return 0;
    return &l3[(va >> 12) & 511];
}

/* Map fresh zeroed pages over [va, va + n) where nothing is mapped yet. */
int uvm_map(u64 *l1, u64 va, u64 n)
{
    for (u64 a = va & ~(PAGE - 1); a < va + n; a += PAGE) {
        u64 *pte = uvm_pte(l1, a, 1);
        if (!pte)
            return -1;
        if (*pte & 1)
            continue;
        void *pg = kalloc();
        if (!pg)
            return -1;
        *pte = (u64)pg | PTE_USER;
    }
    return 0;
}

/* Map physical memory (a device's) over [va, va + n), shared, uncached. */
int uvm_map_phys(u64 *l1, u64 va, u64 pa, u64 n)
{
    for (u64 o = 0; o < n; o += PAGE) {
        u64 *pte = uvm_pte(l1, va + o, 1);
        if (!pte)
            return -1;
        if ((*pte & 1) && !(*pte & PTE_SHARED))
            kfree(ADDR(*pte));
        *pte = (pa + o) | (PTE_USER & ~NORMAL) | UNCACHED | PTE_SHARED;
    }
    return 0;
}

/* Call f on every mapped user page. */
static void walk(u64 *l1, void (*f)(u64 va, u64 *pte, void *arg), void *arg)
{
    for (int i1 = 0; i1 < 512; i1++) {
        if (!user_l1_index(i1) || !(l1[i1] & 1))
            continue;
        u64 *l2 = ADDR(l1[i1]);
        for (int i2 = 0; i2 < 512; i2++) {
            if (!(l2[i2] & 1))
                continue;
            u64 *l3 = ADDR(l2[i2]);
            for (int i3 = 0; i3 < 512; i3++)
                if (l3[i3] & 1)
                    f(((u64)i1 << 30) | ((u64)i2 << 21) | ((u64)i3 << 12), &l3[i3], arg);
        }
    }
}

struct range {
    u64 from, to;
};

static void unmap_one(u64 va, u64 *pte, void *arg)
{
    struct range *r = arg;
    if (va >= r->from && va < r->to) {
        if (!(*pte & PTE_SHARED))
            kfree(ADDR(*pte));
        *pte = 0;
    }
}

void uvm_unmap(u64 *l1, u64 from, u64 to)
{
    struct range r = {from, to};
    walk(l1, unmap_one, &r);
}

struct copyarg {
    u64 *to;
    int err;
};

static void copy_one(u64 va, u64 *pte, void *arg)
{
    struct copyarg *c = arg;
    if (*pte & PTE_SHARED) {
        u64 *to = uvm_pte(c->to, va, 1);
        if (!to)
            c->err = 1;
        else
            *to = *pte;
        return;
    }
    if (c->err || uvm_map(c->to, va, PAGE) < 0) {
        c->err = 1;
        return;
    }
    memcpy(ADDR(*uvm_pte(c->to, va, 0)), ADDR(*pte), PAGE);
}

int uvm_copy(u64 *from, u64 *to)
{
    struct copyarg c = {to, 0};
    walk(from, copy_one, &c);
    return c.err ? -1 : 0;
}

void uvm_free(u64 *l1)
{
    if (!l1)
        return;
    uvm_unmap(l1, 0, USER_END);
    for (int i1 = 0; i1 < 512; i1++) {
        if (!user_l1_index(i1) || !(l1[i1] & 1))
            continue;
        u64 *l2 = ADDR(l1[i1]);
        for (int i2 = 0; i2 < 512; i2++)
            if (l2[i2] & 1)
                kfree(ADDR(l2[i2]));
        kfree(l2);
    }
    kfree(l1);
}

static u8 *uaddr(u64 *l1, u64 va)
{
    u64 *pte = uvm_pte(l1, va, 0);
    if (!pte || !(*pte & 1))
        return 0;
    return (u8 *)ADDR(*pte) + (va & (PAGE - 1));
}

int copyin(u64 *l1, void *dst, u64 va, u64 n)
{
    while (n) {
        u8 *k = uaddr(l1, va);
        if (!k)
            return -1;
        u64 m = PAGE - (va & (PAGE - 1));
        if (m > n)
            m = n;
        memcpy(dst, k, m);
        dst = (u8 *)dst + m, va += m, n -= m;
    }
    return 0;
}

int copyout(u64 *l1, u64 va, const void *src, u64 n)
{
    while (n) {
        u8 *k = uaddr(l1, va);
        if (!k)
            return -1;
        u64 m = PAGE - (va & (PAGE - 1));
        if (m > n)
            m = n;
        memcpy(k, src, m);
        src = (const u8 *)src + m, va += m, n -= m;
    }
    return 0;
}

int copyinstr(u64 *l1, char *dst, u64 va, u64 max)
{
    for (u64 i = 0; i < max; i++) {
        u8 *k = uaddr(l1, va + i);
        if (!k)
            return -1;
        dst[i] = *k;
        if (!*k)
            return 0;
    }
    return -1;
}

void switch_uvm(struct proc *p)
{
    u64 ttbr = (u64)p->l1 | ((u64)(p->pid & 0xffff) << 48);
    __asm__ volatile("dsb ish; msr ttbr0_el1, %0; isb; tlbi vmalle1; dsb ish; isb" ::"r"(ttbr) : "memory");
}

/* ----------------------------------------------------------- process */

void procinit(void)
{
    for (int i = 0; i < NPROC; i++)
        proc[i].kstack = kstacks[i];
}

static struct proc *allocproc(void)
{
    struct proc *p = 0;
    for (int i = 0; i < NPROC; i++)
        if (proc[i].state == UNUSED) {
            p = &proc[i];
            break;
        }
    if (!p)
        return 0;
    char *ks = p->kstack;
    memset(p, 0, sizeof(*p));
    p->kstack = ks;
    if (!(p->l1 = uvm_new()))
        return 0;
    p->pid = nextpid++;
    p->state = EMBRYO;
    p->tf = (struct trapframe *)(p->kstack + KSTACK - sizeof(struct trapframe));
    memset(p->tf, 0, sizeof(*p->tf));
    p->ctx.sp = (u64)p->tf;
    p->ctx.lr = (u64)trapret;
    p->start_ticks = ticks;
    p->umask = 022;
    strncpy0(p->cwd, "/", sizeof(p->cwd));
    return p;
}

void userinit(void)
{
    struct proc *p = allocproc();
    if (!p)
        panic("userinit");
    initproc = p;
    p->pgid = p->sid = p->pid;
    console_pgrp = p->pid;
    strncpy0(p->name, "init", sizeof(p->name));
    struct file *f = filealloc();
    f->type = FD_CONSOLE;
    f->readable = f->writable = 1;
    p->ofile[0] = f;
    p->ofile[1] = filedup(f);
    p->ofile[2] = filedup(f);
    cur = p;
    switch_uvm(p);
    char *argv[] = {"init", 0};
    char *envp[] = {"PATH=/bin:/sbin:/usr/bin:/usr/sbin", "HOME=/root", "TERM=vt100", "SHELL=/bin/sh", 0};
    if (exec("/sbin/init", argv, 1, envp, 4) < 0 && exec("/bin/init", argv, 1, envp, 4) < 0)
        panic("cannot run init");
    cur = 0;
    p->state = RUNNABLE;
}

#define CLONE_VM 0x100
#define CLONE_VFORK 0x4000
#define CLONE_THREAD 0x10000
#define CLONE_SETTLS 0x80000
#define CLONE_PARENT_SETTID 0x100000
#define CLONE_CHILD_CLEARTID 0x200000
#define CLONE_CHILD_SETTID 0x1000000

/* clone() as fork: the child gets a copy of the memory (also for vfork). */
int fork(u64 flags, u64 stack, u64 ptid, u64 tls, u64 ctid)
{
    if ((flags & CLONE_THREAD) || ((flags & CLONE_VM) && !(flags & CLONE_VFORK)))
        return -ENOSYS;
    struct proc *p = cur, *np = allocproc();
    if (!np)
        return -EAGAIN;
    if (uvm_copy(p->l1, np->l1) < 0) {
        uvm_free(np->l1);
        np->state = UNUSED;
        return -ENOMEM;
    }
    np->brk = p->brk;
    np->brk_base = p->brk_base;
    np->mmap_next = p->mmap_next;
    *np->tf = *p->tf;
    np->tf->x[0] = 0;
    np->abi = p->abi;
    if (p->abi == ABI_FREEBSD) {
        np->tf->x[1] = 1;               /* "this is the child" */
        np->tf->spsr &= ~(1ul << 29); /* no error (carry clear) */
    }
    if (stack)
        np->tf->sp_el0 = stack;
    if (flags & CLONE_SETTLS)
        np->tf->tpidr_el0 = tls;
    fp_save(&np->fp); /* the parent's registers are live */
    for (int i = 0; i < NOFILE; i++)
        if (p->ofile[i])
            np->ofile[i] = filedup(p->ofile[i]);
    np->cloexec = p->cloexec;
    memcpy(np->cwd, p->cwd, sizeof(np->cwd));
    memcpy(np->name, p->name, sizeof(np->name));
    memcpy(np->exe, p->exe, sizeof(np->exe));
    memcpy(np->cmdline, p->cmdline, sizeof(np->cmdline));
    np->cmdlen = p->cmdlen;
    memcpy(np->sigact, p->sigact, sizeof(np->sigact));
    np->sigmask = p->sigmask;
    np->pgid = p->pgid;
    np->sid = p->sid;
    np->umask = p->umask;
    np->parent = p;
    int pid = np->pid;
    if (flags & CLONE_PARENT_SETTID)
        copyout(p->l1, ptid, &pid, sizeof(pid));
    if (flags & CLONE_CHILD_SETTID)
        copyout(np->l1, ctid, &pid, sizeof(pid));
    if (flags & CLONE_CHILD_CLEARTID)
        np->clear_child_tid = ctid;
    np->state = RUNNABLE;
    return pid;
}

static void sched(void)
{
    fp_save(&cur->fp);
    swtch(&cur->ctx, &sched_ctx);
}

/* status: a wait status ((code << 8) or the terminating signal). */
void exit(int status)
{
    struct proc *p = cur;
    if (p == initproc) {
        printf("lleix: init exited (status %x)\n", status);
        panic("init exited");
    }
    for (int i = 0; i < NOFILE; i++)
        if (p->ofile[i]) {
            fileclose(p->ofile[i]);
            p->ofile[i] = 0;
        }
    if (p->clear_child_tid) {
        int zero = 0;
        copyout(p->l1, p->clear_child_tid, &zero, sizeof(zero));
    }
    for (int i = 0; i < NPROC; i++)
        if (proc[i].parent == p) {
            proc[i].parent = initproc;
            if (proc[i].state == ZOMBIE)
                wakeup(initproc);
        }
    p->xstatus = status;
    p->state = ZOMBIE;
    if (p->parent) {
        wakeup(p->parent);
        if (p->parent->sigact[SIGCHLD].handler > SIG_IGN)
            send_signal(p->parent->pid, SIGCHLD);
    }
    swtch(&p->ctx, &sched_ctx);
    panic("zombie ran");
}

#define WNOHANG 1

static int matches(struct proc *c, int pid)
{
    if (pid > 0)
        return c->pid == pid;
    if (pid == -1)
        return 1;
    if (pid == 0)
        return c->pgid == cur->pgid;
    return c->pgid == -pid;
}

int wait4(int pid, int *status, int options)
{
    struct proc *p = cur;
    for (;;) {
        int kids = 0;
        for (int i = 0; i < NPROC; i++) {
            struct proc *c = &proc[i];
            if (c->parent != p || c->state == UNUSED || !matches(c, pid))
                continue;
            kids = 1;
            if (c->state == ZOMBIE) {
                int cpid = c->pid;
                if (status)
                    *status = c->xstatus;
                uvm_free(c->l1);
                c->l1 = 0;
                c->state = UNUSED;
                c->parent = 0;
                return cpid;
            }
        }
        if (!kids)
            return -ECHILD;
        if (options & WNOHANG)
            return 0;
        if (signal_pending(p))
            return -EINTR;
        sleep(p);
    }
}

void sleep(void *chan)
{
    cur->chan = chan;
    cur->state = SLEEPING;
    sched();
    cur->chan = 0;
}

void wakeup(void *chan)
{
    for (int i = 0; i < NPROC; i++)
        if (proc[i].state == SLEEPING && proc[i].chan == chan)
            proc[i].state = RUNNABLE;
}

void yield(void)
{
    cur->state = RUNNABLE;
    sched();
}

void scheduler(void)
{
    int next = 0;
    for (;;) {
        int found = 0;
        for (int n = 0; n < NPROC; n++) {
            struct proc *p = &proc[(next + n) % NPROC];
            if (p->state != RUNNABLE)
                continue;
            next = (int)(p - proc) + 1;
            cur = p;
            p->state = RUNNING;
            switch_uvm(p);
            fp_load(&p->fp);
            swtch(&sched_ctx, &p->ctx);
            cur = 0;
            found = 1;
            break;
        }
        if (!found)
            __asm__ volatile("msr daifclr, #2; wfi; msr daifset, #2" ::: "memory");
    }
}

/* ----------------------------------------------------------- signals */

int send_signal(int pid, int sig)
{
    if (sig < 0 || sig > NSIG)
        return -EINVAL;
    for (int i = 0; i < NPROC; i++) {
        struct proc *p = &proc[i];
        if (p->pid != pid || p->state == UNUSED || p->state == EMBRYO)
            continue;
        if (p->state == ZOMBIE || sig == 0)
            return 0;
        p->sigpending |= SIGBIT(sig);
        if (p->state == SLEEPING && (sig == SIGKILL || !(p->sigmask & SIGBIT(sig))))
            p->state = RUNNABLE; /* interrupted: its sleep loop sees the signal */
        return 0;
    }
    return -ESRCH;
}

int signal_pgrp(int pgid, int sig)
{
    int found = 0;
    for (int i = 0; i < NPROC; i++)
        if (proc[i].pgid == pgid && proc[i].state != UNUSED && proc[i].state != ZOMBIE) {
            send_signal(proc[i].pid, sig);
            found = 1;
        }
    return found ? 0 : -ESRCH;
}

int signal_pending(struct proc *p)
{
    return (p->sigpending & (~p->sigmask | SIGBIT(SIGKILL))) != 0;
}

struct sigframe {
    u64 magic;
    u64 oldmask;
    struct trapframe tf;
    struct fpstate fp;
    u64 siginfo[16];
    u64 ucontext[32];
};
#define SIGFRAME_MAGIC 0x6c6c656978736967ul /* "lleixsig" */

static int default_ignored(int sig)
{
    return sig == SIGCHLD || sig == SIGCONT || sig == SIGURG || sig == SIGWINCH || sig == SIGSTOP ||
           sig == SIGTSTP || sig == SIGTTIN || sig == SIGTTOU;
}

/* On the way back to user space: act on one pending signal. */
void deliver_signals(struct trapframe *tf)
{
    struct proc *p = cur;
    while (signal_pending(p)) {
        u64 ready = p->sigpending & (~p->sigmask | SIGBIT(SIGKILL));
        int sig = __builtin_ctzl(ready) + 1;
        p->sigpending &= ~SIGBIT(sig);
        struct ksigaction *a = &p->sigact[sig];
        if (sig == SIGKILL || a->handler == SIG_DFL) {
            if (sig != SIGKILL && default_ignored(sig))
                continue;
            exit(sig);
        }
        if (a->handler == SIG_IGN)
            continue;
        struct sigframe f;
        memset(&f, 0, sizeof(f));
        f.magic = SIGFRAME_MAGIC;
        f.oldmask = p->suspended ? p->suspend_mask : p->sigmask;
        p->suspended = 0;
        f.tf = *tf;
        fp_save(&f.fp);
        f.siginfo[0] = (u64)sig; /* si_signo */
        u64 sp = (tf->sp_el0 - sizeof(f)) & ~15ul;
        if (copyout(p->l1, sp, &f, sizeof(f)) < 0)
            exit(SIGSEGV);
        tf->x[0] = p->abi == ABI_FREEBSD ? freebsd_signal(sig) : sig;
        tf->x[1] = sp + __builtin_offsetof(struct sigframe, siginfo);
        tf->x[2] = sp + __builtin_offsetof(struct sigframe, ucontext);
        tf->x[30] = (a->flags & SA_RESTORER) ? a->restorer : SIGPAGE;
        tf->elr = a->handler;
        tf->sp_el0 = sp;
        if (!(a->flags & SA_NODEFER))
            p->sigmask |= SIGBIT(sig);
        p->sigmask |= a->mask;
        p->sigmask &= ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
        if (a->flags & SA_RESETHAND)
            a->handler = SIG_DFL;
        return;
    }
}

int sigreturn(struct trapframe *tf)
{
    struct proc *p = cur;
    struct sigframe f;
    if (copyin(p->l1, &f, tf->sp_el0, sizeof(f)) < 0 || f.magic != SIGFRAME_MAGIC)
        exit(SIGSEGV);
    *tf = f.tf;
    tf->spsr = f.tf.spsr & 0xf0000000ul; /* the flags; EL0t, interrupts on */
    p->sigmask = f.oldmask & ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
    fp_load(&f.fp);
    return 0;
}
