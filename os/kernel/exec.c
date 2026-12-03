/* exec: replace the current process's memory with a static ELF64 program
 * (or run a "#!" script's interpreter), with a Linux-style initial stack. */
#include "kernel.h"

struct elfhdr {
    u8 ident[16];
    u16 type, machine;
    u32 version;
    u64 entry, phoff, shoff;
    u32 flags;
    u16 ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};

struct proghdr {
    u32 type, flags;
    u64 off, vaddr, paddr, filesz, memsz, align;
};

#define PT_LOAD 1
#define PT_INTERP 3
#define PT_PHDR 6
#define ET_EXEC 2
#define ET_DYN 3
#define EM_AARCH64 183
#define MAXARG 64
#define PIE_BASE 0x1000000000ul
#define INTERP_BASE 0x2000000000ul

enum {
    AT_NULL = 0, AT_PHDR = 3, AT_PHENT = 4, AT_PHNUM = 5, AT_PAGESZ = 6, AT_BASE = 7, AT_FLAGS = 8,
    AT_ENTRY = 9, AT_UID = 11, AT_EUID = 12, AT_GID = 13, AT_EGID = 14, AT_PLATFORM = 15, AT_HWCAP = 16,
    AT_CLKTCK = 17, AT_SECURE = 23, AT_RANDOM = 25, AT_HWCAP2 = 26, AT_EXECFN = 31,
};

static u64 rand_state = 0x9e3779b97f4a7c15ul;
static u64 rnd(void)
{
    rand_state ^= read_cntpct();
    rand_state ^= rand_state << 13;
    rand_state ^= rand_state >> 7;
    rand_state ^= rand_state << 17;
    return rand_state;
}

/* Push n bytes onto the new stack. */
static int push(u64 *l1, u64 *sp, const void *src, u64 n)
{
    *sp -= n;
    return copyout(l1, *sp, src, n);
}

/* Map and fill the PT_LOAD segments of an ELF file at bias; note the end,
 * where the program headers are, and a PT_INTERP path if there is one. */
static int load_segments(u64 *l1, struct inode *ip, struct elfhdr *eh, u64 bias, u64 *end, u64 *phdr, char *interp)
{
    for (int i = 0; i < eh->phnum; i++) {
        struct proghdr ph;
        if (fs_read(ip, eh->phoff + i * sizeof(ph), (char *)&ph, sizeof(ph)) != sizeof(ph))
            return -ENOEXEC;
        if (ph.type == PT_INTERP) {
            if (ph.filesz >= PATHMAX || fs_read(ip, ph.off, interp, (int)ph.filesz) != (int)ph.filesz)
                return -ENOEXEC;
            interp[ph.filesz] = 0;
            continue;
        }
        if (ph.type == PT_PHDR)
            *phdr = ph.vaddr + bias;
        if (ph.type != PT_LOAD || ph.memsz == 0)
            continue;
        u64 va = ph.vaddr + bias;
        if (!user_va(va) || !user_va(va + ph.memsz - 1) || va + ph.memsz > STACK_TOP - STACK_PAGES * PAGE ||
            ph.filesz > ph.memsz)
            return -ENOEXEC;
        if (!*phdr && eh->phoff >= ph.off && eh->phoff < ph.off + ph.filesz)
            *phdr = va + (eh->phoff - ph.off);
        if (uvm_map(l1, va, ph.memsz) < 0)
            return -ENOMEM;
        static char buf[PAGE];
        for (u64 o = 0; o < ph.filesz; o += PAGE) {
            u64 n = ph.filesz - o < PAGE ? ph.filesz - o : PAGE;
            if (fs_read(ip, ph.off + o, buf, (int)n) != (int)n || copyout(l1, va + o, buf, n) < 0)
                return -ENOEXEC;
        }
        if (va + ph.memsz > *end)
            *end = va + ph.memsz;
    }
    return *end ? 0 : -ENOEXEC;
}

static int load(const char *path, char *const argv[], int argc, char *const envp[], int envc, int depth)
{
    struct proc *p = myproc();
    struct inode *ip = fs_lookup(path);
    if (!ip)
        return fs_isdir(path) ? -EACCES : -ENOENT;
    if (argc > MAXARG || envc > MAXARG)
        return -E2BIG;

    /* A script: run its interpreter with the script's path. */
    char head[128];
    int hn = fs_read(ip, 0, head, sizeof(head) - 1);
    if (hn > 2 && head[0] == '#' && head[1] == '!') {
        if (depth > 2)
            return -ENOEXEC;
        head[hn] = 0;
        char *s = head + 2, *e;
        while (*s == ' ' || *s == '\t')
            s++;
        for (e = s; *e && *e != '\n' && *e != ' ' && *e != '\t'; e++)
            ;
        char *arg = 0;
        if (*e == ' ' || *e == '\t') {
            *e++ = 0;
            while (*e == ' ' || *e == '\t')
                e++;
            arg = e;
            while (*e && *e != '\n')
                e++;
            while (e > arg && (e[-1] == ' ' || e[-1] == '\t'))
                e--;
            *e = 0;
            if (!*arg)
                arg = 0;
        } else {
            *e = 0;
        }
        static char *nargv[MAXARG + 3];
        static char spath[PATHMAX];
        strncpy0(spath, path, sizeof(spath));
        int n = 0;
        nargv[n++] = s;
        if (arg)
            nargv[n++] = arg;
        nargv[n++] = spath;
        for (int i = 1; i < argc && n < MAXARG; i++)
            nargv[n++] = argv[i];
        nargv[n] = 0;
        char interp[PATHMAX];
        strncpy0(interp, s, sizeof(interp));
        return load(interp, nargv, n, envp, envc, depth + 1);
    }

    struct elfhdr eh;
    if (fs_read(ip, 0, (char *)&eh, sizeof(eh)) != sizeof(eh) || memcmp(eh.ident, "\x7f"
                                                                              "ELF\x02",
                                                                          5) != 0 ||
        eh.machine != EM_AARCH64 || eh.phentsize != sizeof(struct proghdr) || (eh.type != ET_EXEC && eh.type != ET_DYN))
        return -ENOEXEC;
    u64 bias = eh.type == ET_DYN ? PIE_BASE : 0;

    u64 *l1 = uvm_new();
    if (!l1)
        return -ENOMEM;
    u64 end = 0, phdr = 0, entry = eh.entry + bias, interp_base = 0;
    char interp[PATHMAX] = "";
    int err = load_segments(l1, ip, &eh, bias, &end, &phdr, interp);
    if (err < 0)
        goto bad;
    if (interp[0]) {
        /* dynamically linked: also load the ELF interpreter, start there */
        struct inode *iip = fs_lookup(interp);
        struct elfhdr ieh;
        u64 iend = 0, iphdr = 0;
        char none[PATHMAX] = "";
        err = -ENOENT;
        if (!iip)
            goto bad;
        err = -ENOEXEC;
        if (fs_read(iip, 0, (char *)&ieh, sizeof(ieh)) != sizeof(ieh) || memcmp(ieh.ident, "\x7f"
                                                                                       "ELF\x02",
                                                                                   5) != 0 ||
            ieh.type != ET_DYN || ieh.machine != EM_AARCH64)
            goto bad;
        interp_base = INTERP_BASE;
        err = load_segments(l1, iip, &ieh, interp_base, &iend, &iphdr, none);
        if (err < 0 || none[0])
            goto bad;
        entry = ieh.entry + interp_base;
    }

    /* The stack: strings, random bytes, then argc / argv / envp / auxv. */
    err = -ENOMEM;
    if (uvm_map(l1, STACK_TOP - STACK_PAGES * PAGE, STACK_PAGES * PAGE) < 0)
        goto bad;
    /* rt_sigreturn for Linux handlers, sigreturn (417) for FreeBSD ones */
    static const u32 tramp[4] = {0xd2801168 /* mov x8, #139 */, 0xd4000001 /* svc #0 */,
                                 0xd2803428 /* mov x8, #417 */, 0xd4000001 /* svc #0 */};
    if (uvm_map(l1, SIGPAGE, PAGE) < 0 || copyout(l1, SIGPAGE, tramp, sizeof(tramp)) < 0)
        goto bad;
    u64 sp = STACK_TOP;
    static u64 uargv[MAXARG + 1], uenvp[MAXARG + 1];
    for (int i = envc - 1; i >= 0; i--)
        if (push(l1, &sp, envp[i], strlen(envp[i]) + 1) < 0)
            goto bad;
        else
            uenvp[i] = sp;
    for (int i = argc - 1; i >= 0; i--)
        if (push(l1, &sp, argv[i], strlen(argv[i]) + 1) < 0)
            goto bad;
        else
            uargv[i] = sp;
    if (push(l1, &sp, path, strlen(path) + 1) < 0)
        goto bad;
    u64 execfn = sp;
    if (push(l1, &sp, "aarch64", 8) < 0)
        goto bad;
    u64 platform = sp;
    int freebsd = eh.ident[7] == 9; /* ELFOSABI_FREEBSD */
    u64 random[8] = {rnd(), rnd(), rnd(), rnd(), rnd(), rnd(), rnd(), rnd()};
    sp &= ~15ul;
    if (push(l1, &sp, random, sizeof(random)) < 0)
        goto bad;
    u64 random_at = sp;
    static const u64 pagesizes[3] = {PAGE, 2ul << 20, 1ul << 30};
    if (push(l1, &sp, pagesizes, sizeof(pagesizes)) < 0)
        goto bad;
    u64 pagesizes_at = sp;
    u64 aux[] = {AT_PHDR,  phdr,   AT_PHENT,  sizeof(struct proghdr), AT_PHNUM,  eh.phnum, AT_PAGESZ,  PAGE,
                 AT_BASE,  interp_base, AT_FLAGS,  0,                 AT_ENTRY,  eh.entry + bias,
                 AT_UID,   0,      AT_EUID,   0,                      AT_GID,    0,        AT_EGID,    0,
                 AT_PLATFORM, platform, AT_HWCAP, 3, AT_HWCAP2, 0, AT_CLKTCK, TICK_HZ,
                 AT_SECURE, 0,     AT_RANDOM, random_at,             AT_EXECFN, execfn,   AT_NULL,    0};
    /* FreeBSD numbers its auxiliary vector differently */
    u64 faux[] = {3,  phdr,   4,  sizeof(struct proghdr), 5,  eh.phnum, 6,  PAGE, 7, interp_base, 8, 0,
                  9,  eh.entry + bias, 15, execfn, 16, random_at, 17, sizeof(random), 18, FREEBSD_OSRELDATE,
                  19, 1, 20, pagesizes_at, 21, sizeof(pagesizes), 23, 3, 25, 3, 26, 0, 28, argc,
                  35, STACK_TOP, 36, STACK_PAGES * PAGE, 0, 0};
    u64 *auxv = freebsd ? faux : aux;
    u64 auxbytes = freebsd ? sizeof(faux) : sizeof(aux);
    u64 words = 1 + (argc + 1) + (envc + 1) + auxbytes / 8;
    sp = (sp - words * 8) & ~15ul;
    u64 at = sp, argc64 = argc, zero = 0;
    if (copyout(l1, at, &argc64, 8) < 0)
        goto bad;
    at += 8;
    if (copyout(l1, at, uargv, argc * 8ul) < 0 || copyout(l1, at + argc * 8ul, &zero, 8) < 0)
        goto bad;
    at += (argc + 1) * 8ul;
    if (copyout(l1, at, uenvp, envc * 8ul) < 0 || copyout(l1, at + envc * 8ul, &zero, 8) < 0)
        goto bad;
    at += (envc + 1) * 8ul;
    if (copyout(l1, at, auxv, auxbytes) < 0)
        goto bad;

    /* Commit: the new memory, closed close-on-exec files, default
     * handlers, fresh registers. */
    u64 *old = p->l1;
    p->l1 = l1;
    switch_uvm(p);
    uvm_free(old);
    __asm__ volatile("dsb ish; ic iallu; dsb ish; isb" ::: "memory");
    p->brk = p->brk_base = (end + PAGE - 1) & ~(PAGE - 1); /* after the program, not the interpreter */
    p->mmap_next = MMAP_BASE;
    for (int fd = 0; fd < NOFILE; fd++)
        if ((p->cloexec >> fd) & 1 && p->ofile[fd]) {
            fileclose(p->ofile[fd]);
            p->ofile[fd] = 0;
        }
    p->cloexec = 0;
    for (int s = 1; s <= NSIG; s++)
        if (p->sigact[s].handler != SIG_IGN)
            memset(&p->sigact[s], 0, sizeof(p->sigact[s]));
    memset(p->tf, 0, sizeof(*p->tf));
    p->tf->elr = entry;
    p->tf->sp_el0 = sp;
    p->abi = freebsd ? ABI_FREEBSD : ABI_LINUX;
    if (freebsd)
        p->tf->x[0] = sp; /* FreeBSD's __start(char **ap, ...) gets the stack */
    memset(&p->fp, 0, sizeof(p->fp));
    fp_load(&p->fp);
    p->cmdlen = 0;
    for (int i = 0; i < argc; i++) {
        u64 n = strlen(argv[i]) + 1;
        if (p->cmdlen + n > sizeof(p->cmdline))
            break;
        memcpy(p->cmdline + p->cmdlen, argv[i], n);
        p->cmdlen += (int)n;
    }
    strncpy0(p->exe, path, sizeof(p->exe));
    const char *name = argv[0] ? argv[0] : path;
    for (const char *s = name; *s; s++)
        if (*s == '/')
            name = s + 1;
    strncpy0(p->name, name, sizeof(p->name));
    return 0;

bad:
    uvm_free(l1);
    return err;
}

int exec(const char *path, char *const argv[], int argc, char *const envp[], int envc)
{
    return load(path, argv, argc, envp, envc, 0);
}
