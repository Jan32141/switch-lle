/* System calls: the Linux AArch64 interface (svc #0, number in x8,
 * arguments in x0-x5, result in x0, -errno on failure). */
#include "kernel.h"

#define AT_FDCWD (-100)
#define AT_EMPTY_PATH 0x1000
#define AT_REMOVEDIR 0x200
#define O_ACCMODE 3
#define O_WRONLY 1
#define O_RDWR 2
#define O_CREAT 0x40
#define O_EXCL 0x80
#define O_TRUNC 0x200
#define O_APPEND 0x400
#define O_NONBLOCK 0x800
#define O_DIRECTORY 0x4000
#define O_CLOEXEC 0x80000
#define FD_CLOEXEC 1
#define BOOT_EPOCH 1767225600ul /* 2026-01-01 00:00:00 UTC */

static char hostname[65] = "lleix";

u64 realtime_seconds(void)
{
    return BOOT_EPOCH + ticks / TICK_HZ;
}

/* ------------------------------------------------------------ helpers */

int fdalloc(struct proc *p, struct file *f, int from)
{
    for (int fd = from; fd < NOFILE; fd++)
        if (!p->ofile[fd]) {
            p->ofile[fd] = f;
            p->cloexec &= ~(1ul << fd);
            return fd;
        }
    return -EMFILE;
}

struct file *getfile(struct proc *p, u64 fd)
{
    /* file descriptors are ints: the upper half of the register is not theirs */
    u32 n = (u32)fd;
    return n < NOFILE ? p->ofile[n] : 0;
}

static int at_path_raw(struct proc *p, long dirfd, u64 upath, char *abs, int allow_empty);

/* The absolute path for (dirfd, path), with /proc/self resolved. */
int at_path(struct proc *p, long dirfd, u64 upath, char *abs, int allow_empty)
{
    char raw[PATHMAX];
    int r = at_path_raw(p, dirfd, upath, raw, allow_empty);
    if (r == 0)
        procfs_self(raw, abs);
    return r;
}

static int at_path_raw(struct proc *p, long dirfd, u64 upath, char *abs, int allow_empty)
{
    char path[PATHMAX];
    if (copyinstr(p->l1, path, upath, sizeof(path)) < 0)
        return -EFAULT;
    if (!path[0] && !allow_empty)
        return -ENOENT;
    const char *base = p->cwd;
    dirfd = (int)dirfd; /* an int: ignore the register's upper half */
    if (path[0] != '/' && dirfd != AT_FDCWD) {
        struct file *f = getfile(p, dirfd);
        if (!f)
            return -EBADF;
        if (f->type == FD_DIR)
            base = f->dir;
        else if (!path[0] && f->type == FD_FILE)
            base = f->ip->path;
        else
            return -ENOTDIR;
    }
    return fs_resolve(base, path, abs);
}



int stat_path(const char *abs, struct kstat *st)
{
    memset(st, 0, sizeof(*st));
    st->dev = 1;
    st->nlink = 1;
    st->blksize = PAGE;
    if (procfs_path(abs) && strcmp(abs, "/proc") != 0) {
        static char tmp[PAGE];
        st->dev = 2;
        if (procfs_isdir(abs)) {
            st->mode = S_IFDIR | 0555;
            st->nlink = 2;
        } else if (procfs_read(abs, tmp, sizeof(tmp)) >= 0) {
            st->mode = S_IFREG | 0444;
        } else if (procfs_readlink(abs, tmp, sizeof(tmp)) >= 0) {
            st->mode = S_IFLNK | 0777;
        } else {
            return -ENOENT;
        }
        st->ino = fs_dir_ino(abs);
        st->mtime = st->atime = st->ctime = realtime_seconds();
        return 0;
    }
    struct inode *ip = fs_lookup(abs);
    if (ip && !ip->isdir) {
        st->ino = ip->ino;
        st->mode = ip->mode;
        st->size = ip->size;
        st->mtime = ip->mtime;
        if (ip->dev)
            st->rdev = ip->dev == DEV_CONSOLE ? (5 << 8) | 1 : (1 << 8) | (ip->dev == DEV_NULL ? 3 : 5);
    } else if (ip || fs_isdir(abs)) {
        st->ino = fs_dir_ino(abs);
        st->mode = ip ? ip->mode : (S_IFDIR | 0755);
        st->nlink = 2;
        st->size = PAGE;
        st->mtime = ip ? ip->mtime : BOOT_EPOCH;
    } else {
        return -ENOENT;
    }
    st->blocks = (st->size + 511) / 512;
    st->atime = st->ctime = st->mtime;
    return 0;
}

int stat_file(struct file *f, struct kstat *st)
{
    switch (f->type) {
    case FD_FILE:
        return stat_path(f->ip->path, st);
    case FD_DIR:
        return stat_path(f->dir, st);
    case FD_PROC:
        memset(st, 0, sizeof(*st));
        st->dev = 2;
        st->nlink = 1;
        st->mode = S_IFREG | 0444;
        st->blksize = PAGE;
        return 0;
    default:
        memset(st, 0, sizeof(*st));
        st->dev = 1;
        st->nlink = 1;
        st->blksize = PAGE;
        st->ino = 0x1000 + ((u64)f >> 4) % 1000;
        if (f->type == FD_PIPE) {
            st->mode = S_IFIFO | 0600;
        } else {
            st->mode = S_IFCHR | 0620;
            st->rdev = f->type == FD_CONSOLE ? (5 << 8) | 1 : (1 << 8) | 3;
        }
        return 0;
    }
}

static long sys_openat(struct proc *p, long dirfd, u64 upath, int flags, u32 mode)
{
    char abs[PATHMAX];
    int err = at_path(p, dirfd, upath, abs, 0);
    if (err < 0)
        return err;
    if (procfs_path(abs) && !procfs_isdir(abs) && strcmp(abs, "/proc") != 0) {
        if (flags & O_ACCMODE)
            return -EACCES;
        char *buf = kalloc();
        int n = buf ? procfs_read(abs, buf, PAGE) : -ENOMEM;
        if (n < 0) {
            if (buf)
                kfree(buf);
            return n;
        }
        struct file *f = filealloc();
        if (!f) {
            kfree(buf);
            return -ENFILE;
        }
        f->type = FD_PROC;
        f->readable = 1;
        f->buf = buf;
        f->size = n;
        int fd = fdalloc(p, f, 0);
        if (fd < 0)
            fileclose(f);
        else if (flags & O_CLOEXEC)
            p->cloexec |= 1ul << fd;
        return fd;
    }
    struct inode *ip = fs_lookup(abs);
    int isdir = (ip && ip->isdir) || (!ip && fs_isdir(abs)) || procfs_isdir(abs);
    if ((flags & O_DIRECTORY) && !isdir)
        return ip ? -ENOTDIR : -ENOENT;
    if (isdir && (flags & O_ACCMODE))
        return -EISDIR;
    if (ip && (flags & O_CREAT) && (flags & O_EXCL))
        return -EEXIST;
    struct file *f = filealloc();
    if (!f)
        return -ENFILE;
    if (isdir) {
        f->type = FD_DIR;
        f->readable = 1;
        strncpy0(f->dir, abs, sizeof(f->dir));
    } else if (ip && ip->dev) {
        f->type = ip->dev == DEV_CONSOLE ? FD_CONSOLE : ip->dev == DEV_NULL ? FD_NULL : ip->dev == DEV_FB ? FD_FB : FD_ZERO;
        f->readable = f->writable = 1;
    } else {
        if (!ip && (flags & O_CREAT)) {
            ip = fs_create(abs, &err);
            if (ip)
                ip->mode = S_IFREG | (mode & ~p->umask & 0777);
        }
        if (!ip) {
            f->ref = 0;
            return err ? err : -ENOENT;
        }
        if ((flags & O_TRUNC) && (flags & O_ACCMODE))
            fs_truncate(ip, 0);
        f->type = FD_FILE;
        f->ip = ip;
        f->readable = (flags & O_ACCMODE) != O_WRONLY;
        f->writable = (flags & O_ACCMODE) != 0;
    }
    f->flags = flags & (O_APPEND | O_NONBLOCK);
    int fd = fdalloc(p, f, 0);
    if (fd < 0) {
        fileclose(f);
        return fd;
    }
    if (flags & O_CLOEXEC)
        p->cloexec |= 1ul << fd;
    return fd;
}

static long sys_execve(struct proc *p, u64 upath, u64 uargv, u64 uenvp)
{
    char abs[PATHMAX];
    static char strs[16384];
    static char *argv[65], *envp[65];
    int err = at_path(p, AT_FDCWD, upath, abs, 0);
    if (err < 0)
        return err;
    if (procfs_path(abs)) {
        /* /proc/<pid>/exe: the program's file (BusyBox re-runs itself so) */
        char target[PATHMAX];
        int n = procfs_readlink(abs, target, sizeof(target) - 1);
        if (n < 0)
            return -EACCES;
        target[n] = 0;
        memcpy(abs, target, sizeof(target));
    }
    u64 used = 0;
    int counts[2] = {0, 0};
    for (int which = 0; which < 2; which++) {
        u64 list = which ? uenvp : uargv;
        char **out = which ? envp : argv;
        for (int i = 0; list; i++) {
            u64 a;
            if (i >= 64)
                return -E2BIG;
            if (copyin(p->l1, &a, list + i * 8ul, 8) < 0)
                return -EFAULT;
            if (!a)
                break;
            if (copyinstr(p->l1, strs + used, a, sizeof(strs) - used) < 0)
                return -E2BIG;
            out[i] = strs + used;
            used += strlen(strs + used) + 1;
            counts[which] = i + 1;
        }
        out[counts[which]] = 0;
    }
    if (counts[0] == 0) {
        argv[0] = abs;
        argv[1] = 0;
        counts[0] = 1;
    }
    return exec(abs, argv, counts[0], envp, counts[1]);
}

/* Sleep up to `until` ticks (0: no limit) or a signal: 0, or -EINTR. */
static int sleep_until(struct proc *p, u64 until)
{
    while (!until || ticks < until) {
        if (signal_pending(p))
            return -EINTR;
        sleep((void *)&ticks);
    }
    return 0;
}

static u64 timespec_ticks(struct proc *p, u64 uts, int *err)
{
    s64 ts[2];
    if (copyin(p->l1, ts, uts, sizeof(ts)) < 0) {
        *err = -EFAULT;
        return 0;
    }
    *err = 0;
    return (u64)ts[0] * TICK_HZ + ((u64)ts[1] + 9999999) / 10000000;
}

/* poll over pollfd records; timeout in ticks (-1: forever). */
long do_poll(struct proc *p, u64 ufds, u64 n, long timeout)
{
    struct pollfd {
        s32 fd;
        s16 events, revents;
    } pfd[64];
    if (n > 64)
        return -EINVAL;
    if (n && copyin(p->l1, pfd, ufds, n * sizeof(pfd[0])) < 0)
        return -EFAULT;
    u64 until = timeout > 0 ? ticks + timeout : 0;
    for (;;) {
        long ready = 0;
        for (u64 i = 0; i < n; i++) {
            pfd[i].revents = 0;
            if (pfd[i].fd < 0)
                continue;
            struct file *f = getfile(p, pfd[i].fd);
            pfd[i].revents = f ? file_poll(f, pfd[i].events) : 0x20 /* POLLNVAL */;
            if (pfd[i].revents)
                ready++;
        }
        if (ready || timeout == 0 || (until && ticks >= until)) {
            if (n && copyout(p->l1, ufds, pfd, n * sizeof(pfd[0])) < 0)
                return -EFAULT;
            return ready;
        }
        if (signal_pending(p))
            return -EINTR;
        sleep((void *)&ticks);
    }
}

long sys_pselect(struct proc *p, int n, u64 ur, u64 uw, u64 ue, long timeout)
{
    u64 in[2][1] = {{0}, {0}}, outs[2][1] = {{0}, {0}};
    if (n > 64)
        n = 64;
    u64 bytes = (n + 7) / 8;
    if ((ur && copyin(p->l1, in[0], ur, bytes) < 0) || (uw && copyin(p->l1, in[1], uw, bytes) < 0))
        return -EFAULT;
    u64 until = timeout > 0 ? ticks + timeout : 0;
    for (;;) {
        long ready = 0;
        for (int w = 0; w < 2; w++) {
            outs[w][0] = 0;
            for (int fd = 0; fd < n; fd++) {
                if (!((in[w][0] >> fd) & 1))
                    continue;
                struct file *f = getfile(p, fd);
                if (!f)
                    return -EBADF;
                if (file_poll(f, w ? 4 : 1)) {
                    outs[w][0] |= 1ul << fd;
                    ready++;
                }
            }
        }
        if (ready || timeout == 0 || (until && ticks >= until)) {
            u64 zero = 0;
            if ((ur && copyout(p->l1, ur, outs[0], bytes) < 0) || (uw && copyout(p->l1, uw, outs[1], bytes) < 0) ||
                (ue && copyout(p->l1, ue, &zero, bytes) < 0))
                return -EFAULT;
            return ready;
        }
        if (signal_pending(p))
            return -EINTR;
        sleep((void *)&ticks);
    }
}

long sys_mmap(struct proc *p, u64 addr, u64 len, int flags, long fd, u64 off)
{
    if (!len)
        return -EINVAL;
    len = (len + PAGE - 1) & ~(PAGE - 1);
    struct file *f = 0;
    if (!(flags & 0x20 /* MAP_ANONYMOUS */)) {
        f = getfile(p, fd);
        if (f && f->type == FD_FB) {
            if (off >= FB_SIZE || len > FB_SIZE - off)
                return -EINVAL;
            u64 va = flags & 0x10 ? addr : p->mmap_next;
            if ((va & (PAGE - 1)) || !user_va(va) || !user_va(va + len - 1))
                return -EINVAL;
            if (!(flags & 0x10))
                p->mmap_next += len + PAGE;
            return uvm_map_phys(p->l1, va, FB_ADDR + off, len) < 0 ? -ENOMEM : (long)va;
        }
        if (!f || f->type != FD_FILE)
            return -ENODEV;
    }
    u64 va;
    if (flags & 0x10 /* MAP_FIXED */) {
        if ((addr & (PAGE - 1)) || !user_va(addr) || !user_va(addr + len - 1))
            return -EINVAL;
        va = addr;
        uvm_unmap(p->l1, va, va + len);
    } else {
        va = p->mmap_next;
        p->mmap_next += len + PAGE; /* a guard page between mappings */
    }
    if (uvm_map(p->l1, va, len) < 0)
        return -ENOMEM;
    if (f) {
        /* a private copy of the file's contents */
        static char buf[PAGE];
        for (u64 o = 0; o < len; o += PAGE) {
            int n = fs_read(f->ip, off + o, buf, PAGE);
            if (n <= 0)
                break;
            copyout(p->l1, va + o, buf, n);
        }
    }
    return (long)va;
}

static long sys_brk(struct proc *p, u64 addr)
{
    if (addr < p->brk_base)
        return (long)p->brk;
    if (addr >= MMAP_BASE)
        return (long)p->brk;
    u64 oldtop = (p->brk + PAGE - 1) & ~(PAGE - 1), newtop = (addr + PAGE - 1) & ~(PAGE - 1);
    if (newtop > oldtop && uvm_map(p->l1, oldtop, newtop - oldtop) < 0)
        return (long)p->brk;
    if (newtop < oldtop)
        uvm_unmap(p->l1, newtop, oldtop);
    p->brk = addr;
    return (long)addr;
}

static void pmic_power_off(void)
{
    const u32 i2c = I2C5;
    REG32(i2c + 0x04) = 0x3c << 1;
    REG32(i2c + 0x0c) = 0x41 | (1 << 1) << 8; /* ONOFFCNFG1: power off */
    REG32(i2c + 0x00) = (1 << 1) | 0x2800;
    REG32(i2c + 0x8c) = 0x25;
    while (REG32(i2c + 0x8c) & 1)
        ;
    REG32(i2c + 0x00) |= 0x200;
    while (REG32(i2c + 0x1c) & 0x100)
        ;
}

static void put_field(char *uts, int i, const char *s)
{
    strncpy0(uts + i * 65, s, 65);
}

/* lleix's own: a list of processes (for ps without /proc). */
struct procinfo {
    int pid, ppid;
    int state;
    int pgid;
    unsigned long mem;
    unsigned long ticks;
    char name[16];
};

static long sys_procs(struct proc *p, u64 ubuf, u64 max)
{
    long n = 0;
    for (int i = 0; i < NPROC && (u64)n < max; i++) {
        struct proc *q = &proc[i];
        if (q->state == UNUSED || q->state == EMBRYO)
            continue;
        struct procinfo pi;
        memset(&pi, 0, sizeof(pi));
        pi.pid = q->pid;
        pi.ppid = q->parent ? q->parent->pid : 0;
        pi.state = q->state == SLEEPING ? 1 : q->state == RUNNABLE ? 2 : q->state == RUNNING ? 3 : 4;
        pi.pgid = q->pgid;
        pi.mem = (q->brk > q->brk_base ? q->brk - q->brk_base : 0) + STACK_PAGES * PAGE;
        pi.ticks = ticks - q->start_ticks;
        memcpy(pi.name, q->name, sizeof(pi.name));
        if (copyout(p->l1, ubuf + n * sizeof(pi), &pi, sizeof(pi)) < 0)
            return -EFAULT;
        n++;
    }
    return n;
}

/* ------------------------------------------------------------ dispatch */

/* One Linux system call: its result, or with *keep set, the frame already
 * holds what to return to (execve, sigreturn, sigsuspend). */
long linux_syscall(struct trapframe *tf, u64 nr, u64 *a, int *keep)
{
    struct proc *p = myproc();
    long r = -ENOSYS;
    *keep = 0;
    switch (nr) {
    case 17: { /* getcwd */
        u64 n = strlen(p->cwd) + 1;
        r = n > a[1] ? -ERANGE : copyout(p->l1, a[0], p->cwd, n) < 0 ? -EFAULT : (long)n;
        break;
    }
    case 23: { /* dup */
        struct file *f = getfile(p, a[0]);
        r = f ? fdalloc(p, f, 0) : -EBADF;
        if (r >= 0)
            filedup(f);
        break;
    }
    case 24: { /* dup3 */
        struct file *f = getfile(p, a[0]);
        if (!f || a[1] >= NOFILE) {
            r = -EBADF;
            break;
        }
        if (a[0] == a[1]) {
            r = -EINVAL;
            break;
        }
        if (p->ofile[a[1]])
            fileclose(p->ofile[a[1]]);
        p->ofile[a[1]] = filedup(f);
        if (a[2] & O_CLOEXEC)
            p->cloexec |= 1ul << a[1];
        else
            p->cloexec &= ~(1ul << a[1]);
        r = (long)a[1];
        break;
    }
    case 25: { /* fcntl */
        struct file *f = getfile(p, a[0]);
        if (!f) {
            r = -EBADF;
            break;
        }
        switch (a[1]) {
        case 0:    /* F_DUPFD */
        case 1030: /* F_DUPFD_CLOEXEC */
            r = fdalloc(p, f, (int)a[2]);
            if (r >= 0) {
                filedup(f);
                if (a[1] == 1030)
                    p->cloexec |= 1ul << r;
            }
            break;
        case 1: /* F_GETFD */
            r = (p->cloexec >> a[0]) & 1;
            break;
        case 2: /* F_SETFD */
            if (a[2] & FD_CLOEXEC)
                p->cloexec |= 1ul << a[0];
            else
                p->cloexec &= ~(1ul << a[0]);
            r = 0;
            break;
        case 3: /* F_GETFL */
            r = f->flags | (f->readable && f->writable ? O_RDWR : f->writable ? O_WRONLY : 0);
            break;
        case 4: /* F_SETFL */
            f->flags = (f->flags & ~(O_APPEND | O_NONBLOCK)) | (a[2] & (O_APPEND | O_NONBLOCK));
            r = 0;
            break;
        default:
            r = 0; /* locks and the like */
        }
        break;
    }
    case 29: { /* ioctl */
        struct file *f = getfile(p, a[0]);
        if (!f) {
            r = -EBADF;
            break;
        }
        if (f->type == FD_FB) {
            r = fb_ioctl(p, a[1], a[2]);
            break;
        }
        if (f->type != FD_CONSOLE) {
            r = -ENOTTY;
            break;
        }
        r = 0;
        switch (a[1]) {
        case 0x5401: /* TCGETS */
            if (copyout(p->l1, a[2], &console_termios, sizeof(console_termios)) < 0)
                r = -EFAULT;
            break;
        case 0x5402: /* TCSETS */
        case 0x5403: /* TCSETSW */
        case 0x5404: /* TCSETSF */
            if (copyin(p->l1, &console_termios, a[2], sizeof(console_termios)) < 0)
                r = -EFAULT;
            break;
        case 0x5413: { /* TIOCGWINSZ */
            int cols = 80, rows = 25;
            fbcon_text_cells(&cols, &rows);
            u16 ws[4] = {(u16)rows, (u16)cols, 0, 0};
            if (copyout(p->l1, a[2], ws, sizeof(ws)) < 0)
                r = -EFAULT;
            break;
        }
        case 0x540f: /* TIOCGPGRP */
            if (copyout(p->l1, a[2], &console_pgrp, 4) < 0)
                r = -EFAULT;
            break;
        case 0x5410: /* TIOCSPGRP */
            if (copyin(p->l1, &console_pgrp, a[2], 4) < 0)
                r = -EFAULT;
            break;
        case 0x5429: /* TIOCGSID */
            if (copyout(p->l1, a[2], &p->sid, 4) < 0)
                r = -EFAULT;
            break;
        case 0x541b: { /* FIONREAD */
            int n = console_ready();
            copyout(p->l1, a[2], &n, 4);
            break;
        }
        case 0x4b3a: /* KDSETMODE: graphics (1) keeps the text console off the screen */
            fbcon_enabled = fbcon_enabled ? (a[2] ? 2 : 1) : 0;
            if (fbcon_enabled == 1)
                fbcon_redraw();
            break;
        case 0x4b3b: { /* KDGETMODE */
            int m = fbcon_enabled == 2;
            copyout(p->l1, a[2], &m, 4);
            break;
        }
        case 0x5414: /* TIOCSWINSZ */
        case 0x540e: /* TIOCSCTTY */
        case 0x5422: /* TIOCNOTTY */
        case 0x540b: /* TCFLSH */
        case 0x5409: /* TCSBRK */
        case 0x540a: /* TCXONC */
            break;
        default:
            r = -EINVAL;
        }
        break;
    }
    case 34: { /* mkdirat */
        char abs[PATHMAX];
        r = at_path(p, (long)a[0], a[1], abs, 0);
        if (r == 0)
            r = fs_mkdir(abs);
        break;
    }
    case 35: { /* unlinkat */
        char abs[PATHMAX];
        r = at_path(p, (long)a[0], a[1], abs, 0);
        if (r == 0)
            r = (a[2] & AT_REMOVEDIR) ? fs_rmdir(abs) : fs_unlink(abs);
        break;
    }
    case 36: /* symlinkat */
    case 37: /* linkat */
        r = -EPERM;
        break;
    case 38:    /* renameat */
    case 276: { /* renameat2 */
        char from[PATHMAX], to[PATHMAX];
        r = at_path(p, (long)a[0], a[1], from, 0);
        if (r == 0)
            r = at_path(p, (long)a[2], a[3], to, 0);
        if (r == 0)
            r = fs_rename(from, to);
        break;
    }
    case 43:   /* statfs */
    case 44: { /* fstatfs */
        u64 st[15];
        memset(st, 0, sizeof(st));
        if (nr == 43) {
            char abs[PATHMAX];
            if (at_path(p, AT_FDCWD, a[0], abs, 0) == 0 && procfs_path(abs)) {
                st[0] = 0x9fa0; /* proc: no blocks */
                st[1] = st[9] = PAGE;
                st[8] = 255;
                r = copyout(p->l1, a[1], st, 120) < 0 ? -EFAULT : 0;
                break;
            }
        }
        st[0] = 0x858458f6; /* ramfs */
        st[1] = PAGE;
        st[2] = total_pages();
        st[3] = st[4] = free_pages();
        st[5] = 512;
        st[6] = 256;
        st[8] = 255;
        st[9] = PAGE;
        r = copyout(p->l1, a[1], st, 120) < 0 ? -EFAULT : 0;
        break;
    }
    case 45: { /* truncate */
        char abs[PATHMAX];
        r = at_path(p, AT_FDCWD, a[0], abs, 0);
        struct inode *ip = r == 0 ? fs_lookup(abs) : 0;
        if (r == 0)
            r = ip && !ip->isdir ? (fs_truncate(ip, a[1]), 0) : -ENOENT;
        break;
    }
    case 46: { /* ftruncate */
        struct file *f = getfile(p, a[0]);
        r = f && f->type == FD_FILE && f->writable ? (fs_truncate(f->ip, a[1]), 0) : -EINVAL;
        break;
    }
    case 48:    /* faccessat */
    case 439: { /* faccessat2 */
        char abs[PATHMAX];
        struct kstat st;
        r = at_path(p, (long)a[0], a[1], abs, 0);
        if (r == 0)
            r = stat_path(abs, &st);
        break;
    }
    case 49: { /* chdir */
        char abs[PATHMAX];
        r = at_path(p, AT_FDCWD, a[0], abs, 0);
        if (r == 0)
            r = fs_isdir(abs) ? (memcpy(p->cwd, abs, sizeof(abs)), 0) : fs_lookup(abs) ? -ENOTDIR : -ENOENT;
        break;
    }
    case 50: { /* fchdir */
        struct file *f = getfile(p, a[0]);
        r = !f ? -EBADF : f->type != FD_DIR ? -ENOTDIR : (memcpy(p->cwd, f->dir, sizeof(f->dir)), 0);
        break;
    }
    case 52: /* fchmod */
    case 55: /* fchown */
    case 54: /* fchownat */
    case 88: /* utimensat */
    case 81: /* sync */
    case 82: /* fsync */
    case 83: /* fdatasync */
        r = 0;
        break;
    case 53: { /* fchmodat */
        char abs[PATHMAX];
        r = at_path(p, (long)a[0], a[1], abs, 0);
        struct inode *ip = r == 0 ? fs_lookup(abs) : 0;
        if (ip)
            ip->mode = (ip->mode & S_IFMT) | (a[2] & 07777);
        else if (r == 0 && !fs_isdir(abs))
            r = -ENOENT;
        break;
    }
    case 56: /* openat */
        r = sys_openat(p, (long)a[0], a[1], (int)a[2], (u32)a[3]);
        break;
    case 57: { /* close */
        struct file *f = getfile(p, a[0]);
        if (f) {
            p->ofile[a[0]] = 0;
            fileclose(f);
            r = 0;
        } else {
            r = -EBADF;
        }
        break;
    }
    case 59: { /* pipe2 */
        struct file *rf, *wf;
        r = pipealloc(&rf, &wf);
        if (r < 0)
            break;
        int fds[2] = {fdalloc(p, rf, 0), -1};
        if (fds[0] >= 0)
            fds[1] = fdalloc(p, wf, 0);
        if (fds[1] < 0 || copyout(p->l1, a[0], fds, sizeof(fds)) < 0) {
            if (fds[0] >= 0)
                p->ofile[fds[0]] = 0;
            if (fds[1] >= 0)
                p->ofile[fds[1]] = 0;
            fileclose(rf);
            fileclose(wf);
            r = -EMFILE;
            break;
        }
        if (a[1] & O_CLOEXEC)
            p->cloexec |= (1ul << fds[0]) | (1ul << fds[1]);
        rf->flags = wf->flags = a[1] & O_NONBLOCK;
        r = 0;
        break;
    }
    case 61: { /* getdents64 */
        struct file *f = getfile(p, a[0]);
        r = f ? file_getdents(f, a[1], a[2]) : -EBADF;
        break;
    }
    case 62: { /* lseek */
        struct file *f = getfile(p, a[0]);
        if (!f) {
            r = -EBADF;
        } else if (f->type == FD_DIR) {
            if (a[2] == 0) {
                f->off = a[1];
                r = (long)a[1];
            } else {
                r = -EINVAL;
            }
        } else if (f->type == FD_PROC || f->type == FD_FB) {
            u64 size = f->type == FD_FB ? FB_SIZE : f->size;
            r = (long)(f->off = a[2] == 0 ? a[1] : a[2] == 1 ? f->off + a[1] : size + a[1]);
        } else if (f->type != FD_FILE) {
            r = (f->type == FD_NULL || f->type == FD_ZERO) ? 0 : -ESPIPE;
        } else {
            s64 base = a[2] == 0 ? 0 : a[2] == 1 ? (s64)f->off : a[2] == 2 ? (s64)f->ip->size : -1;
            s64 n = base + (s64)a[1];
            if (base < 0 || n < 0)
                r = -EINVAL;
            else
                r = (long)(f->off = (u64)n);
        }
        break;
    }
    case 63: { /* read */
        struct file *f = getfile(p, a[0]);
        r = f ? fileread(f, a[1], a[2]) : -EBADF;
        break;
    }
    case 64: { /* write */
        struct file *f = getfile(p, a[0]);
        r = f ? filewrite(f, a[1], a[2]) : -EBADF;
        break;
    }
    case 65:   /* readv */
    case 66: { /* writev */
        struct file *f = getfile(p, a[0]);
        if (!f) {
            r = -EBADF;
            break;
        }
        r = 0;
        for (u64 i = 0; i < a[2]; i++) {
            u64 iov[2];
            if (copyin(p->l1, iov, a[1] + i * 16, 16) < 0) {
                r = r ? r : -EFAULT;
                break;
            }
            if (!iov[1])
                continue;
            long n = nr == 65 ? fileread(f, iov[0], iov[1]) : filewrite(f, iov[0], iov[1]);
            if (n < 0) {
                r = r ? r : n;
                break;
            }
            r += n;
            if ((u64)n < iov[1])
                break;
        }
        break;
    }
    case 67:   /* pread64 */
    case 68: { /* pwrite64 */
        struct file *f = getfile(p, a[0]);
        if (!f || f->type != FD_FILE) {
            r = f ? -ESPIPE : -EBADF;
            break;
        }
        u64 save = f->off;
        int fl = f->flags;
        f->off = a[3];
        f->flags &= ~O_APPEND;
        r = nr == 67 ? fileread(f, a[1], a[2]) : filewrite(f, a[1], a[2]);
        f->off = save;
        f->flags = fl;
        break;
    }
    case 71: { /* sendfile(out, in, offset *, count) */
        struct file *out = getfile(p, a[0]), *in = getfile(p, a[1]);
        r = (!out || !in || in->type != FD_FILE) ? -EINVAL : 0;
        if (r < 0)
            break;
        u64 off = in->off;
        if (a[2] && copyin(p->l1, &off, a[2], 8) < 0) {
            r = -EFAULT;
            break;
        }
        static char buf[PAGE];
        while ((u64)r < a[3]) {
            u64 want = a[3] - r < PAGE ? a[3] - r : PAGE;
            int n = fs_read(in->ip, off, buf, (int)want);
            if (n <= 0)
                break;
            /* write from a kernel buffer: go through the file's own path */
            long w;
            if (out->type == FD_CONSOLE)
                w = console_write(buf, n);
            else if (out->type == FD_FILE)
                w = fs_write(out->ip, out->off, buf, n), out->off += w > 0 ? w : 0;
            else if (out->type == FD_NULL)
                w = n;
            else {
                r = r ? r : -EINVAL;
                break;
            }
            if (w <= 0)
                break;
            off += w;
            r += w;
        }
        if (a[2])
            copyout(p->l1, a[2], &off, 8);
        else
            in->off = off;
        break;
    }
    case 72: { /* pselect6 */
        long timeout = -1;
        if (a[4]) {
            int err;
            timeout = (long)timespec_ticks(p, a[4], &err);
            if (err) {
                r = err;
                break;
            }
        }
        r = sys_pselect(p, (int)a[0], a[1], a[2], a[3], timeout);
        break;
    }
    case 73: { /* ppoll */
        long timeout = -1;
        if (a[2]) {
            int err;
            timeout = (long)timespec_ticks(p, a[2], &err);
            if (err) {
                r = err;
                break;
            }
        }
        r = do_poll(p, a[0], a[1], timeout);
        break;
    }
    case 78: { /* readlinkat */
        char abs[PATHMAX], full[PATHMAX], target[PATHMAX];
        struct kstat st;
        r = at_path_raw(p, (long)a[0], a[1], abs, 0);
        if (r < 0)
            break;
        procfs_self(abs, full);
        int n = procfs_readlink(strcmp(abs, "/proc/self") == 0 ? abs : full, target, sizeof(target));
        if (n >= 0) {
            r = n < (int)a[3] ? n : (int)a[3];
            if (copyout(p->l1, a[2], target, r) < 0)
                r = -EFAULT;
        } else {
            r = stat_path(full, &st) == 0 ? -EINVAL : -ENOENT;
        }
        break;
    }
    case 79: { /* newfstatat */
        struct kstat st;
        char abs[PATHMAX];
        r = at_path(p, (long)a[0], a[1], abs, (a[3] & AT_EMPTY_PATH) != 0);
        if (r == 0) {
            char path0;
            copyin(p->l1, &path0, a[1], 1);
            struct file *f = (!path0 && (long)a[0] != AT_FDCWD) ? getfile(p, a[0]) : 0;
            r = f ? stat_file(f, &st) : stat_path(abs, &st);
        }
        if (r == 0 && copyout(p->l1, a[2], &st, sizeof(st)) < 0)
            r = -EFAULT;
        break;
    }
    case 80: { /* fstat */
        struct file *f = getfile(p, a[0]);
        struct kstat st;
        r = f ? stat_file(f, &st) : -EBADF;
        if (r == 0 && copyout(p->l1, a[1], &st, sizeof(st)) < 0)
            r = -EFAULT;
        break;
    }
    case 93: /* exit */
    case 94: /* exit_group */
        exit(((int)a[0] & 0xff) << 8);
    case 96: /* set_tid_address */
        p->clear_child_tid = a[0];
        r = p->pid;
        break;
    case 98: /* futex: one thread per process, so nothing ever waits */
        r = (a[1] & 0x7f) == 1 ? 0 : -EAGAIN;
        break;
    case 99:  /* set_robust_list */
    case 132: /* sigaltstack */
    case 140: /* setpriority */
    case 141: /* getpriority */
    case 226: /* mprotect */
    case 233: /* madvise */
    case 146: /* setresuid */
    case 147: /* setresgid */
    case 144: /* setgid */
        r = 0;
        break;
    case 101:   /* nanosleep */
    case 115: { /* clock_nanosleep */
        u64 uts = nr == 101 ? a[0] : a[2];
        int err;
        u64 t = timespec_ticks(p, uts, &err);
        r = err ? err : sleep_until(p, ticks + (t ? t : 1));
        break;
    }
    case 113: { /* clock_gettime */
        u64 cnt = read_cntpct();
        s64 ts[2];
        if (a[0] == 0 || a[0] == 5 || a[0] == 8 || a[0] == 11) /* REALTIME (_COARSE, _ALARM), TAI */
            ts[0] = (s64)(BOOT_EPOCH + cnt / 19200000ul);
        else
            ts[0] = (s64)(cnt / 19200000ul);
        ts[1] = (s64)((cnt % 19200000ul) * 1000 / 19200);
        r = copyout(p->l1, a[1], ts, sizeof(ts)) < 0 ? -EFAULT : 0;
        break;
    }
    case 114: { /* clock_getres */
        s64 ts[2] = {0, 1};
        r = a[1] && copyout(p->l1, a[1], ts, sizeof(ts)) < 0 ? -EFAULT : 0;
        break;
    }
    case 124: /* sched_yield */
        yield();
        r = 0;
        break;
    case 129: { /* kill */
        long pid = (long)a[0];
        int sig = (int)a[1];
        if (pid > 0)
            r = send_signal((int)pid, sig);
        else if (pid == 0)
            r = signal_pgrp(p->pgid, sig);
        else if (pid < -1)
            r = signal_pgrp((int)-pid, sig);
        else {
            r = 0;
            for (int i = 0; i < NPROC; i++)
                if (proc[i].pid > 1 && &proc[i] != p && proc[i].state != UNUSED)
                    send_signal(proc[i].pid, sig);
        }
        break;
    }
    case 130: /* tkill */
        r = send_signal((int)a[0], (int)a[1]);
        break;
    case 131: /* tgkill */
        r = send_signal((int)a[1], (int)a[2]);
        break;
    case 133: { /* rt_sigsuspend */
        u64 mask;
        if (copyin(p->l1, &mask, a[0], 8) < 0) {
            r = -EFAULT;
            break;
        }
        p->suspend_mask = p->sigmask;
        p->suspended = 1;
        p->sigmask = mask & ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
        while (!signal_pending(p))
            sleep(p);
        r = -EINTR;
        tf->x[0] = (u64)r;
        deliver_signals(tf); /* with the temporary mask; the frame restores the old one */
        if (p->suspended) {
            p->sigmask = p->suspend_mask;
            p->suspended = 0;
        }
        *keep = 1;
        return 0;
    }
    case 134: { /* rt_sigaction */
        int sig = (int)a[0];
        if (sig < 1 || sig > NSIG || (a[1] && (sig == SIGKILL || sig == SIGSTOP))) {
            r = -EINVAL;
            break;
        }
        if (a[2] && copyout(p->l1, a[2], &p->sigact[sig], sizeof(struct ksigaction)) < 0) {
            r = -EFAULT;
            break;
        }
        if (a[1] && copyin(p->l1, &p->sigact[sig], a[1], sizeof(struct ksigaction)) < 0) {
            r = -EFAULT;
            break;
        }
        r = 0;
        break;
    }
    case 135: { /* rt_sigprocmask */
        u64 old = p->sigmask, set;
        if (a[1]) {
            if (copyin(p->l1, &set, a[1], 8) < 0) {
                r = -EFAULT;
                break;
            }
            if (a[0] == 0)
                p->sigmask |= set;
            else if (a[0] == 1)
                p->sigmask &= ~set;
            else if (a[0] == 2)
                p->sigmask = set;
            else {
                r = -EINVAL;
                break;
            }
            p->sigmask &= ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
        }
        r = a[2] && copyout(p->l1, a[2], &old, 8) < 0 ? -EFAULT : 0;
        break;
    }
    case 136: { /* rt_sigpending */
        u64 pend = p->sigpending & p->sigmask;
        r = copyout(p->l1, a[0], &pend, 8) < 0 ? -EFAULT : 0;
        break;
    }
    case 139: /* rt_sigreturn: the frame holds the registers to go back to */
        sigreturn(tf);
        *keep = 1;
        return 0;
    case 142: /* reboot */
        if ((u32)a[2] == 0x01234567u /* RESTART */) {
            printf("lleix: rebooting\n");
            REG32(PMC + 0x000) |= 1 << 4; /* PMC_CNTRL.MAIN_RST */
        } else if ((u32)a[2] == 0x4321fedcu /* POWER_OFF */ || (u32)a[2] == 0xcdef0123u /* HALT */) {
            printf("lleix: powering off\n");
            pmic_power_off();
        } else {
            r = 0; /* CAD on / off */
            break;
        }
        for (;;)
            __asm__ volatile("wfi");
    case 148:   /* getresuid */
    case 150: { /* getresgid */
        u32 z = 0;
        copyout(p->l1, a[0], &z, 4);
        copyout(p->l1, a[1], &z, 4);
        copyout(p->l1, a[2], &z, 4);
        r = 0;
        break;
    }
    case 153: { /* times */
        u64 t[4] = {ticks - p->start_ticks, 0, 0, 0};
        if (a[0])
            copyout(p->l1, a[0], t, sizeof(t));
        r = (long)ticks;
        break;
    }
    case 154: { /* setpgid */
        int pid = a[0] ? (int)a[0] : p->pid;
        int pgid = a[1] ? (int)a[1] : pid;
        r = -ESRCH;
        for (int i = 0; i < NPROC; i++)
            if (proc[i].pid == pid && proc[i].state != UNUSED && (&proc[i] == p || proc[i].parent == p)) {
                proc[i].pgid = pgid;
                r = 0;
            }
        break;
    }
    case 155:   /* getpgid */
    case 156: { /* getsid */
        int pid = a[0] ? (int)a[0] : p->pid;
        r = -ESRCH;
        for (int i = 0; i < NPROC; i++)
            if (proc[i].pid == pid && proc[i].state != UNUSED)
                r = nr == 155 ? proc[i].pgid : proc[i].sid;
        break;
    }
    case 157: /* setsid */
        p->sid = p->pgid = p->pid;
        r = p->pid;
        break;
    case 158: /* getgroups */
        r = 0;
        break;
    case 160: { /* uname */
        static char uts[6 * 65];
        memset(uts, 0, sizeof(uts));
        put_field(uts, 0, "Linux");
        put_field(uts, 1, hostname);
        put_field(uts, 2, "6.1.0-lleix");
        put_field(uts, 3, "lleix 0.2 (Tegra X1)");
        put_field(uts, 4, "aarch64");
        put_field(uts, 5, "(none)");
        r = copyout(p->l1, a[0], uts, sizeof(uts)) < 0 ? -EFAULT : 0;
        break;
    }
    case 161: /* sethostname */
        r = a[1] < sizeof(hostname) && copyin(p->l1, hostname, a[0], a[1]) == 0 ? (hostname[a[1]] = 0, 0) : -EINVAL;
        break;
    case 163:   /* getrlimit */
    case 261: { /* prlimit64 */
        u64 res = nr == 163 ? a[0] : a[1], uold = nr == 163 ? a[1] : a[3];
        u64 lim[2] = {~0ul, ~0ul};
        if (res == 7) /* RLIMIT_NOFILE */
            lim[0] = lim[1] = NOFILE;
        else if (res == 3) /* RLIMIT_STACK */
            lim[0] = lim[1] = STACK_PAGES * PAGE;
        r = uold && copyout(p->l1, uold, lim, sizeof(lim)) < 0 ? -EFAULT : 0;
        break;
    }
    case 164: /* setrlimit */
        r = 0;
        break;
    case 165: { /* getrusage */
        static u64 zero[18];
        r = copyout(p->l1, a[1], zero, sizeof(zero)) < 0 ? -EFAULT : 0;
        break;
    }
    case 166: /* umask */
        r = p->umask;
        p->umask = a[0] & 0777;
        break;
    case 167: /* prctl */
        if (a[0] == 15 /* PR_SET_NAME */)
            copyinstr(p->l1, p->name, a[1], sizeof(p->name));
        r = 0;
        break;
    case 169: { /* gettimeofday */
        u64 cnt = read_cntpct();
        s64 tv[2] = {(s64)(BOOT_EPOCH + cnt / 19200000ul), (s64)((cnt % 19200000ul) / 19)};
        r = a[0] && copyout(p->l1, a[0], tv, sizeof(tv)) < 0 ? -EFAULT : 0;
        break;
    }
    case 172: /* getpid */
    case 178: /* gettid */
        r = p->pid;
        break;
    case 173: /* getppid */
        r = p->parent ? p->parent->pid : 0;
        break;
    case 174: /* getuid */
    case 175: /* geteuid */
    case 176: /* getgid */
    case 177: /* getegid */
        r = 0;
        break;
    case 179: { /* sysinfo */
        u64 si[14];
        memset(si, 0, sizeof(si));
        si[0] = ticks / TICK_HZ;
        si[4] = total_pages() * PAGE;
        si[5] = free_pages() * PAGE;
        int n = 0;
        for (int i = 0; i < NPROC; i++)
            n += proc[i].state != UNUSED;
        si[10] = (u64)n;                 /* procs (u16) */
        ((u32 *)si)[26] = 1;             /* mem_unit */
        r = copyout(p->l1, a[0], si, 112) < 0 ? -EFAULT : 0;
        break;
    }
    case 214: /* brk */
        r = sys_brk(p, a[0]);
        break;
    case 215: /* munmap */
        if ((a[0] & (PAGE - 1)) || !user_va(a[0])) {
            r = -EINVAL;
            break;
        }
        uvm_unmap(p->l1, a[0], a[0] + ((a[1] + PAGE - 1) & ~(PAGE - 1)));
        r = 0;
        break;
    case 216: /* mremap */
        r = -ENOMEM;
        break;
    case 220: /* clone */
        r = fork(a[0], a[1], a[2], a[3], a[4]);
        break;
    case 221: /* execve */
        r = sys_execve(p, a[0], a[1], a[2]);
        if (r == 0) {
            *keep = 1; /* the frame now starts the new program */
            return 0;
        }
        break;
    case 222: /* mmap */
        r = sys_mmap(p, a[0], a[1], (int)a[3], (long)a[4], a[5]);
        break;
    case 260: { /* wait4 */
        int st = 0;
        r = wait4((int)a[0], &st, (int)a[2]);
        if (r > 0 && a[1] && copyout(p->l1, a[1], &st, sizeof(st)) < 0)
            r = -EFAULT;
        break;
    }
    case 278: { /* getrandom */
        static u64 s = 0x2545f4914f6cdd1dul;
        for (u64 i = 0; i < a[1]; i++) {
            s ^= read_cntpct() + i;
            s ^= s << 13, s ^= s >> 7, s ^= s << 17;
            u8 b = (u8)s;
            if (copyout(p->l1, a[0] + i, &b, 1) < 0) {
                r = -EFAULT;
                goto done;
            }
        }
        r = (long)a[1];
        break;
    }
    case 1000: /* lleix: the process list */
        r = sys_procs(p, a[0], a[1]);
        break;
    default:
        r = -ENOSYS;
    }
done:
    return r;
}

void syscall(struct trapframe *tf)
{
    if (myproc()->abi == ABI_FREEBSD) {
        freebsd_syscall(tf);
        return;
    }
    int keep;
    long r = linux_syscall(tf, tf->x[8], tf->x, &keep);
    if (!keep)
        tf->x[0] = (u64)r;
}
