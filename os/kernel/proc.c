/* Processes: address spaces, scheduling, fork / exit / wait. */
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
#define PTE_ADDR(e) ((e) & 0x0000fffffffff000ul)

u64 *uvm_pte(struct proc *p, u64 va, int alloc)
{
    if (va < USER_BASE || va >= USER_TOP)
        return 0;
    u64 i2 = (va - USER_BASE) >> 21, i3 = (va >> 12) & 511;
    if (!(p->l2[i2] & 1)) {
        if (!alloc)
            return 0;
        u64 *l3 = kalloc();
        if (!l3)
            return 0;
        p->l2[i2] = (u64)l3 | 3;
    }
    u64 *l3 = (u64 *)PTE_ADDR(p->l2[i2]);
    return &l3[i3];
}

/* Map fresh zeroed pages over [va, va + n) where nothing is mapped yet. */
int uvm_map(struct proc *p, u64 va, u64 n, int zero)
{
    (void)zero; /* kalloc zeroes */
    for (u64 a = va & ~(PAGE - 1); a < va + n; a += PAGE) {
        u64 *pte = uvm_pte(p, a, 1);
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

/* Unmap and free the pages in [from, to) (page aligned). */
static void uvm_unmap(struct proc *p, u64 from, u64 to)
{
    for (u64 i2 = 0; i2 < 512; i2++) {
        if (!(p->l2[i2] & 1))
            continue;
        u64 *l3 = (u64 *)PTE_ADDR(p->l2[i2]);
        for (u64 i3 = 0; i3 < 512; i3++) {
            u64 a = USER_BASE + (i2 << 21) + (i3 << 12);
            if (a >= from && a < to && (l3[i3] & 1)) {
                kfree((void *)PTE_ADDR(l3[i3]));
                l3[i3] = 0;
            }
        }
    }
}

void uvm_free(struct proc *p)
{
    if (!p->l2)
        return;
    uvm_unmap(p, USER_BASE, USER_TOP);
    for (u64 i2 = 0; i2 < 512; i2++)
        if (p->l2[i2] & 1)
            kfree((void *)PTE_ADDR(p->l2[i2]));
    kfree(p->l2);
    kfree(p->l1);
    p->l1 = p->l2 = 0;
}

int uvm_copy(struct proc *from, struct proc *to)
{
    for (u64 i2 = 0; i2 < 512; i2++) {
        if (!(from->l2[i2] & 1))
            continue;
        u64 *l3 = (u64 *)PTE_ADDR(from->l2[i2]);
        for (u64 i3 = 0; i3 < 512; i3++) {
            if (!(l3[i3] & 1))
                continue;
            u64 a = USER_BASE + (i2 << 21) + (i3 << 12);
            if (uvm_map(to, a, PAGE, 1) < 0)
                return -1;
            memcpy((void *)PTE_ADDR(*uvm_pte(to, a, 0)), (void *)PTE_ADDR(l3[i3]), PAGE);
        }
    }
    return 0;
}

static u8 *uaddr(struct proc *p, u64 va)
{
    u64 *pte = uvm_pte(p, va, 0);
    if (!pte || !(*pte & 1))
        return 0;
    return (u8 *)(PTE_ADDR(*pte) | (va & (PAGE - 1)));
}

int copyin(struct proc *p, void *dst, u64 va, u64 n)
{
    while (n) {
        u8 *k = uaddr(p, va);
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

int copyout(struct proc *p, u64 va, const void *src, u64 n)
{
    while (n) {
        u8 *k = uaddr(p, va);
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

int copyinstr(struct proc *p, char *dst, u64 va, u64 max)
{
    for (u64 i = 0; i < max; i++) {
        u8 *k = uaddr(p, va + i);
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
    p->l1 = kalloc();
    p->l2 = kalloc();
    if (!p->l1 || !p->l2) {
        if (p->l1)
            kfree(p->l1);
        if (p->l2)
            kfree(p->l2);
        return 0;
    }
    memcpy(p->l1, kernel_l1_template(), 4 * sizeof(u64));
    p->l1[USER_BASE >> 30] = (u64)p->l2 | 3;
    p->pid = nextpid++;
    p->state = EMBRYO;
    p->tf = (struct trapframe *)(p->kstack + KSTACK - sizeof(struct trapframe));
    memset(p->tf, 0, sizeof(*p->tf));
    p->ctx.sp = (u64)p->tf;
    p->ctx.lr = (u64)trapret;
    p->start_ticks = ticks;
    strncpy0(p->cwd, "/", sizeof(p->cwd));
    return p;
}

void userinit(void)
{
    struct proc *p = allocproc();
    if (!p)
        panic("userinit");
    initproc = p;
    strncpy0(p->name, "init", sizeof(p->name));
    /* fds 0, 1, 2: the console */
    struct file *f = filealloc();
    f->type = FD_CONSOLE;
    f->readable = f->writable = 1;
    p->ofile[0] = f;
    p->ofile[1] = filedup(f);
    p->ofile[2] = filedup(f);
    cur = p;
    switch_uvm(p);
    char *argv[] = {"init", 0};
    if (exec("/bin/init", argv, 1) < 0)
        panic("cannot run /bin/init");
    cur = 0;
    p->state = RUNNABLE;
}

int fork(void)
{
    struct proc *p = cur, *np = allocproc();
    if (!np)
        return -1;
    if (uvm_copy(p, np) < 0) {
        uvm_free(np);
        np->state = UNUSED;
        return -1;
    }
    np->brk = p->brk;
    *np->tf = *p->tf;
    np->tf->x[0] = 0;
    for (int i = 0; i < NOFILE; i++)
        if (p->ofile[i])
            np->ofile[i] = filedup(p->ofile[i]);
    memcpy(np->cwd, p->cwd, sizeof(np->cwd));
    memcpy(np->name, p->name, sizeof(np->name));
    np->parent = p;
    np->state = RUNNABLE;
    return np->pid;
}

static void sched(void)
{
    struct proc *p = cur;
    swtch(&p->ctx, &sched_ctx);
}

void exit(int status)
{
    struct proc *p = cur;
    if (p == initproc)
        panic("init exited");
    for (int i = 0; i < NOFILE; i++)
        if (p->ofile[i]) {
            fileclose(p->ofile[i]);
            p->ofile[i] = 0;
        }
    for (int i = 0; i < NPROC; i++)
        if (proc[i].parent == p) {
            proc[i].parent = initproc;
            if (proc[i].state == ZOMBIE)
                wakeup(initproc);
        }
    wakeup(p->parent);
    p->xstatus = status;
    p->state = ZOMBIE;
    sched();
    panic("zombie ran");
}

int wait(int *status)
{
    struct proc *p = cur;
    for (;;) {
        int kids = 0;
        for (int i = 0; i < NPROC; i++) {
            struct proc *c = &proc[i];
            if (c->parent != p || c->state == UNUSED)
                continue;
            kids = 1;
            if (c->state == ZOMBIE) {
                int pid = c->pid;
                if (status)
                    *status = c->xstatus;
                uvm_free(c);
                c->state = UNUSED;
                c->parent = 0;
                return pid;
            }
        }
        if (!kids || p->killed)
            return -1;
        sleep(p);
    }
}

int kill(int pid)
{
    for (int i = 0; i < NPROC; i++)
        if (proc[i].pid == pid && proc[i].state != UNUSED && proc[i].state != ZOMBIE) {
            proc[i].killed = 1;
            if (proc[i].state == SLEEPING)
                proc[i].state = RUNNABLE;
            return 0;
        }
    return -1;
}

int growproc(long n)
{
    struct proc *p = cur;
    u64 old = p->brk, new = old + n;
    if (n > 0) {
        if (new >= USER_TOP - USER_STACK_PAGES * PAGE - PAGE || uvm_map(p, old, n, 1) < 0)
            return -1;
    } else if (n < 0) {
        if (new < USER_BASE)
            return -1;
        uvm_unmap(p, (new + PAGE - 1) & ~(PAGE - 1), (old + PAGE - 1) & ~(PAGE - 1));
    }
    p->brk = new;
    return 0;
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
            swtch(&sched_ctx, &p->ctx);
            cur = 0;
            found = 1;
            break;
        }
        if (!found)
            __asm__ volatile("msr daifclr, #2; wfi; msr daifset, #2" ::: "memory");
    }
}
