/* exec: replace the current process's memory with an ELF64 program. */
#include "kernel.h"

struct elfhdr {
    u8 ident[16];
    uint16_t type, machine;
    u32 version;
    u64 entry, phoff, shoff;
    u32 flags;
    uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};

struct proghdr {
    u32 type, flags;
    u64 off, vaddr, paddr, filesz, memsz, align;
};

#define PT_LOAD 1
#define EM_AARCH64 183
#define MAXARG 32

int exec(const char *path, char *const argv[], int argc)
{
    struct proc *p = myproc();
    struct inode *ip = fs_lookup(path);
    if (!ip || argc > MAXARG)
        return -1;
    struct elfhdr eh;
    if (fs_read(ip, 0, (char *)&eh, sizeof(eh)) != sizeof(eh) || memcmp(eh.ident, "\x7f"
                                                                              "ELF\x02",
                                                                          5) != 0 ||
        eh.machine != EM_AARCH64 || eh.phentsize != sizeof(struct proghdr))
        return -1;

    /* Build the new address space in a scratch process. */
    struct proc np;
    memset(&np, 0, sizeof(np));
    np.pid = p->pid;
    np.l1 = kalloc();
    np.l2 = kalloc();
    if (!np.l1 || !np.l2)
        goto bad;
    memcpy(np.l1, kernel_l1_template(), 4 * sizeof(u64));
    np.l1[USER_BASE >> 30] = (u64)np.l2 | 3;

    u64 end = USER_BASE;
    for (int i = 0; i < eh.phnum; i++) {
        struct proghdr ph;
        if (fs_read(ip, eh.phoff + i * sizeof(ph), (char *)&ph, sizeof(ph)) != sizeof(ph))
            goto bad;
        if (ph.type != PT_LOAD || ph.memsz == 0)
            continue;
        if (ph.vaddr < USER_BASE || ph.vaddr + ph.memsz > USER_TOP - USER_STACK_PAGES * PAGE || ph.filesz > ph.memsz)
            goto bad;
        if (uvm_map(&np, ph.vaddr, ph.memsz, 1) < 0)
            goto bad;
        /* Copy the file contents a page at a time. */
        static char buf[PAGE];
        for (u64 o = 0; o < ph.filesz; o += PAGE) {
            u64 n = ph.filesz - o < PAGE ? ph.filesz - o : PAGE;
            if (fs_read(ip, ph.off + o, buf, (int)n) != (int)n || copyout(&np, ph.vaddr + o, buf, n) < 0)
                goto bad;
        }
        if (ph.vaddr + ph.memsz > end)
            end = ph.vaddr + ph.memsz;
    }

    /* The stack, with the arguments on top. */
    u64 sp = USER_TOP;
    if (uvm_map(&np, USER_TOP - USER_STACK_PAGES * PAGE, USER_STACK_PAGES * PAGE, 1) < 0)
        goto bad;
    u64 uargv[MAXARG + 1];
    for (int i = 0; i < argc; i++) {
        u64 len = strlen(argv[i]) + 1;
        sp = (sp - len) & ~15ul;
        if (copyout(&np, sp, argv[i], len) < 0)
            goto bad;
        uargv[i] = sp;
    }
    uargv[argc] = 0;
    sp = (sp - (argc + 1) * sizeof(u64)) & ~15ul;
    if (copyout(&np, sp, uargv, (argc + 1) * sizeof(u64)) < 0)
        goto bad;

    /* Commit: drop the old memory, take the new. */
    struct proc old = *p;
    p->l1 = np.l1;
    p->l2 = np.l2;
    p->brk = (end + PAGE - 1) & ~(PAGE - 1);
    switch_uvm(p);
    uvm_free(&old);
    __asm__ volatile("dsb ish; ic iallu; dsb ish; isb" ::: "memory");

    memset(p->tf, 0, sizeof(*p->tf));
    p->tf->elr = eh.entry;
    p->tf->sp_el0 = sp;
    p->tf->spsr = 0; /* EL0t, interrupts on */
    p->tf->x[0] = argc;
    p->tf->x[1] = sp;
    const char *name = path;
    for (const char *s = path; *s; s++)
        if (*s == '/')
            name = s + 1;
    strncpy0(p->name, name, sizeof(p->name));
    return argc;

bad:
    if (np.l2)
        uvm_free(&np);
    else if (np.l1)
        kfree(np.l1);
    return -1;
}
