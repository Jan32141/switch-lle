/*
 * The FreeBSD personality: programs branded FreeBSD (ELF OS/ABI 9) call the
 * kernel with FreeBSD's AArch64 interface: svc #0 with the number in x8,
 * results in x0 (and x1), errors as the carry flag set and a positive
 * FreeBSD errno in x0. Calls are translated onto the Linux implementation
 * where they match, with FreeBSD's numbers, flags, signals and structures.
 */
#include "kernel.h"

#define CARRY (1ul << 29)
#define AT_FDCWD (-100)

/* ------------------------------------------------------------ errors */

static int freebsd_errno(long e)
{
    switch (e) {
    case EAGAIN: return 35;
    case ENAMETOOLONG: return 63;
    case ENOSYS: return 78;
    case ENOTEMPTY: return 66;
    case 40 /* ELOOP */: return 62;
    default: return (int)e; /* 1..34 match */
    }
}

/* ------------------------------------------------------------ signals */

/* FreeBSD's numbers 1..31 -> Linux's (0: none) */
static const u8 f2l[32] = {0, 1, 2, 3, 4, 5, 6, 31 /* EMT */, 8, 9, 7 /* BUS */, 11, 31 /* SYS */, 13, 14, 15,
                            23 /* URG */, 19 /* STOP */, 20 /* TSTP */, 18 /* CONT */, 17 /* CHLD */, 21, 22,
                            29 /* IO */, 24, 25, 26, 27, 28 /* WINCH */, 30 /* INFO */, 10 /* USR1 */, 12 /* USR2 */};

int linux_signal(int fsig)
{
    if (fsig <= 0)
        return fsig;
    return fsig < 32 ? f2l[fsig] : fsig;
}

int freebsd_signal(int lsig)
{
    if (lsig <= 0)
        return lsig;
    if (lsig == 31)
        return 12; /* SIGSYS */
    for (int f = 1; f < 32; f++)
        if (f2l[f] == lsig && f != 7)
            return f;
    return lsig;
}

/* FreeBSD sigset_t (4 x u32) <-> the kernel's mask (Linux numbering) */
static u64 mask_from_freebsd(const u32 *set)
{
    u64 m = 0;
    for (int f = 1; f < 32; f++)
        if (set[0] & (1u << (f - 1))) {
            int l = linux_signal(f);
            if (l > 0)
                m |= SIGBIT(l);
        }
    return m;
}

static void mask_to_freebsd(u64 m, u32 *set)
{
    set[0] = set[1] = set[2] = set[3] = 0;
    for (int l = 1; l <= NSIG; l++)
        if (m & SIGBIT(l)) {
            int f = freebsd_signal(l);
            if (f > 0 && f < 32)
                set[0] |= 1u << (f - 1);
        }
}

/* wait status: the terminating signal in FreeBSD's numbering */
static int status_to_freebsd(int st)
{
    int sig = st & 0x7f;
    if (sig && sig != 0x7f)
        st = (st & ~0x7f) | freebsd_signal(sig);
    return st;
}

/* ------------------------------------------------------------ flags */

static long open_flags(long f)
{
    long l = f & 3;
    if (f & 0x4)
        l |= 0x800; /* O_NONBLOCK */
    if (f & 0x8)
        l |= 0x400; /* O_APPEND */
    if (f & 0x200)
        l |= 0x40; /* O_CREAT */
    if (f & 0x400)
        l |= 0x200; /* O_TRUNC */
    if (f & 0x800)
        l |= 0x80; /* O_EXCL */
    if (f & 0x20000)
        l |= 0x4000; /* O_DIRECTORY */
    if (f & 0x100000)
        l |= 0x80000; /* O_CLOEXEC */
    return l;
}

static long status_flags_from(long f) /* FreeBSD F_SETFL -> Linux */
{
    return ((f & 4) ? 0x800 : 0) | ((f & 8) ? 0x400 : 0);
}

static long status_flags_to(long l) /* Linux F_GETFL -> FreeBSD */
{
    return (l & 3) | ((l & 0x800) ? 4 : 0) | ((l & 0x400) ? 8 : 0);
}

static long at_flags(long f) /* AT_* */
{
    return ((f & 0x200) ? 0x100 : 0) /* SYMLINK_NOFOLLOW */ | ((f & 0x800) ? 0x200 : 0) /* REMOVEDIR */ |
           ((f & 0x4000) ? 0x1000 : 0) /* EMPTY_PATH */;
}

/* ------------------------------------------------------------ structures */

struct fbsd_stat {
    u64 dev, ino, nlink;
    u16 mode;
    s16 bsdflags;
    u32 uid, gid;
    s32 pad1;
    u64 rdev;
    s64 atim[2], mtim[2], ctim[2], birthtim[2];
    s64 size, blocks;
    s32 blksize;
    u32 flags;
    u64 gen;
    u64 spare[10];
};

static int put_stat(struct proc *p, u64 ubuf, struct kstat *k)
{
    struct fbsd_stat s;
    memset(&s, 0, sizeof(s));
    s.dev = k->dev;
    s.ino = k->ino;
    s.nlink = k->nlink;
    s.mode = (u16)k->mode;
    s.rdev = k->rdev;
    s.atim[0] = k->atime;
    s.mtim[0] = k->mtime;
    s.ctim[0] = k->ctime;
    s.birthtim[0] = k->mtime;
    s.size = k->size;
    s.blocks = k->blocks;
    s.blksize = k->blksize;
    return copyout(p->l1, ubuf, &s, sizeof(s)) < 0 ? -EFAULT : 0;
}

/* termios: FreeBSD's bits and control characters <-> the console's (Linux) */
struct fbsd_termios {
    u32 iflag, oflag, cflag, lflag;
    u8 cc[20];
    u32 ispeed, ospeed;
};

static const struct {
    u32 f, l;
} lflags[] = {{0x80, 0x1} /* ISIG */,     {0x100, 0x2} /* ICANON */, {0x8, 0x8} /* ECHO */,
              {0x2, 0x10} /* ECHOE */,    {0x4, 0x20} /* ECHOK */,   {0x10, 0x40} /* ECHONL */,
              {0x40, 0x200} /* ECHOCTL */, {0x1, 0x800} /* ECHOKE */, {0x400, 0x8000} /* IEXTEN */};
/* FreeBSD c_cc index -> Linux */
static const s8 ccmap[20] = {4 /* VEOF */, 11, 16, 2 /* VERASE */, 14, 3 /* VKILL */, 12, -1, 0 /* VINTR */,
                             1 /* VQUIT */, 10, -1, 8, 9, 15, 13, 6 /* VMIN */, 5 /* VTIME */, -1, -1};

static void termios_to_freebsd(struct fbsd_termios *f)
{
    struct ktermios *k = &console_termios;
    memset(f, 0, sizeof(*f));
    f->iflag = k->iflag & 0x1ff; /* ICRNL and the like match */
    f->oflag = ((k->oflag & 1) ? 1 : 0) | ((k->oflag & 4) ? 2 : 0);
    f->cflag = 0x300 | 0x800; /* CS8 | CREAD */
    for (unsigned i = 0; i < sizeof(lflags) / sizeof(lflags[0]); i++)
        if (k->lflag & lflags[i].l)
            f->lflag |= lflags[i].f;
    for (int i = 0; i < 20; i++)
        if (ccmap[i] >= 0)
            f->cc[i] = k->cc[(int)ccmap[i]];
    f->ispeed = f->ospeed = 115200;
}

static void termios_from_freebsd(const struct fbsd_termios *f)
{
    struct ktermios *k = &console_termios;
    k->iflag = f->iflag & 0x1ff;
    k->oflag = ((f->oflag & 1) ? 1 : 0) | ((f->oflag & 2) ? 4 : 0);
    k->lflag = 0;
    for (unsigned i = 0; i < sizeof(lflags) / sizeof(lflags[0]); i++)
        if (f->lflag & lflags[i].f)
            k->lflag |= lflags[i].l;
    for (int i = 0; i < 20; i++)
        if (ccmap[i] >= 0)
            k->cc[(int)ccmap[i]] = f->cc[i];
}

/* ------------------------------------------------------------ sysctl */

static int sysctl_value(const char *name, void *buf, u64 *len)
{
    static const u64 pagesizes[3] = {PAGE, 2ul << 20, 1ul << 30};
    const char *s = 0;
    u64 v = 0;
    int isint = 0, islong = 0;
    if (!strcmp(name, "kern.ostype"))
        s = "FreeBSD";
    else if (!strcmp(name, "kern.osrelease"))
        s = "14.4-RELEASE-lleix";
    else if (!strcmp(name, "kern.version"))
        s = "FreeBSD 14.4-RELEASE-lleix (lleix 0.3, Tegra X1)\n";
    else if (!strcmp(name, "kern.hostname"))
        s = "lleix";
    else if (!strcmp(name, "hw.machine"))
        s = "arm64";
    else if (!strcmp(name, "hw.machine_arch"))
        s = "aarch64";
    else if (!strcmp(name, "hw.model"))
        s = "NVIDIA Tegra X1 (Nintendo Switch)";
    else if (!strcmp(name, "kern.vm_guest"))
        s = "none";
    else if (!strcmp(name, "user.cs_path"))
        s = "/usr/bin:/bin:/usr/sbin:/sbin";
    else if (!strcmp(name, "kern.osreldate"))
        v = FREEBSD_OSRELDATE, isint = 1;
    else if (!strcmp(name, "kern.osrevision"))
        v = 199506, isint = 1;
    else if (!strcmp(name, "hw.ncpu") || !strcmp(name, "kern.smp.cpus"))
        v = 1, isint = 1;
    else if (!strcmp(name, "hw.pagesize"))
        v = PAGE, isint = 1;
    else if (!strcmp(name, "kern.argmax"))
        v = 262144, isint = 1;
    else if (!strcmp(name, "vm.overcommit") || !strcmp(name, "kern.ngroups"))
        v = 0, isint = 1;
    else if (!strcmp(name, "hw.physmem") || !strcmp(name, "hw.usermem") || !strcmp(name, "hw.realmem"))
        v = total_pages() * PAGE, islong = 1;
    else if (!strcmp(name, "kern.usrstack"))
        v = STACK_TOP, islong = 1;
    else if (!strcmp(name, "hw.pagesizes")) {
        u64 n = *len < sizeof(pagesizes) ? *len : sizeof(pagesizes);
        if (buf)
            memcpy(buf, pagesizes, n);
        *len = buf ? n : sizeof(pagesizes);
        return 0;
    } else if (!strcmp(name, "kern.arandom")) {
        u64 n = *len > 256 ? 256 : *len;
        for (u64 i = 0; buf && i < n; i++)
            ((u8 *)buf)[i] = (u8)(read_cntpct() * 2654435761u >> (i % 24));
        *len = n;
        return 0;
    } else
        return -ENOENT;
    if (s) {
        u64 n = strlen(s) + 1;
        if (buf)
            memcpy(buf, s, n < *len ? n : *len);
        *len = n;
    } else if (isint) {
        u32 x = (u32)v;
        if (buf)
            memcpy(buf, &x, *len < 4 ? *len : 4);
        *len = 4;
    } else if (islong) {
        if (buf)
            memcpy(buf, &v, *len < 8 ? *len : 8);
        *len = 8;
    }
    return 0;
}

static const char *mib_name(const int *mib, int n)
{
    if (n < 2)
        return 0;
    switch (mib[0]) {
    case 1: /* CTL_KERN */
        switch (mib[1]) {
        case 1: return "kern.ostype";
        case 2: return "kern.osrelease";
        case 3: return "kern.osrevision";
        case 4: return "kern.version";
        case 8: return "kern.argmax";
        case 10: return "kern.hostname";
        case 24: return "kern.osreldate";
        case 33: return "kern.usrstack";
        case 37: return "kern.arandom";
        }
        break;
    case 6: /* CTL_HW */
        switch (mib[1]) {
        case 1: return "hw.machine";
        case 2: return "hw.model";
        case 3: return "hw.ncpu";
        case 5: return "hw.physmem";
        case 6: return "hw.usermem";
        case 7: return "hw.pagesize";
        case 11: return "hw.machine_arch";
        }
        break;
    case 8: /* CTL_USER */
        if (mib[1] == 1)
            return "user.cs_path";
        break;
    }
    return 0;
}

static long do_sysctl(struct proc *p, const char *name, u64 uold, u64 uoldlen)
{
    if (!name)
        return -ENOENT;
    u64 len = 0;
    if (uoldlen && copyin(p->l1, &len, uoldlen, 8) < 0)
        return -EFAULT;
    static u8 buf[512];
    if (len > sizeof(buf))
        len = sizeof(buf);
    u64 got = len;
    int r = sysctl_value(name, uold ? buf : 0, &got);
    if (r < 0)
        return r;
    if (uold && copyout(p->l1, uold, buf, got < len ? got : len) < 0)
        return -EFAULT;
    if (uoldlen && copyout(p->l1, uoldlen, &got, 8) < 0)
        return -EFAULT;
    return 0;
}

/* ------------------------------------------------------------ directories */

static long getdirentries(struct proc *p, u64 fd, u64 ubuf, u64 n, u64 ubase)
{
    struct file *f = getfile(p, fd);
    if (!f)
        return -EBADF;
    if (f->type != FD_DIR)
        return -EINVAL;
    u64 base = f->off;
    long got = 0;
    for (;;) {
        char name[64];
        int type;
        u64 ino, idx = f->off;
        if (idx < 2) {
            strncpy0(name, idx == 0 ? "." : "..", sizeof(name));
            type = 4;
            ino = fs_dir_ino(f->dir);
        } else if (procfs_path(f->dir) ? !procfs_dirent(f->dir, idx - 2, name, &type, &ino)
                                       : !fs_dirent(f->dir, idx - 2, name, &type, &ino)) {
            break;
        }
        u64 len = strlen(name);
        u64 reclen = (24 + len + 1 + 7) & ~7ul;
        if (got + reclen > n)
            break;
        u8 rec[96];
        memset(rec, 0, sizeof(rec));
        *(u64 *)(rec + 0) = ino;
        *(s64 *)(rec + 8) = (s64)idx + 1;
        *(u16 *)(rec + 16) = (u16)reclen;
        rec[18] = (u8)(type == 10 ? 10 : type);
        *(u16 *)(rec + 20) = (u16)len;
        memcpy(rec + 24, name, len);
        if (copyout(p->l1, ubuf + got, rec, reclen) < 0)
            return -EFAULT;
        got += reclen;
        f->off++;
    }
    if (ubase)
        copyout(p->l1, ubase, &base, 8);
    return got;
}

static long statfs_out(struct proc *p, u64 ubuf, const char *on)
{
    static u8 b[2344];
    memset(b, 0, sizeof(b));
    int proc_fs = procfs_path(on);
    *(u32 *)(b + 0) = 0x20140518;              /* f_version */
    *(u32 *)(b + 4) = proc_fs ? 0x10 : 0x3e;    /* f_type */
    *(u64 *)(b + 16) = PAGE;                    /* f_bsize */
    *(u64 *)(b + 24) = PAGE;                    /* f_iosize */
    if (!proc_fs) {
        *(u64 *)(b + 32) = total_pages();       /* f_blocks */
        *(u64 *)(b + 40) = free_pages();        /* f_bfree */
        *(u64 *)(b + 48) = free_pages();        /* f_bavail */
        *(u64 *)(b + 56) = 512;                 /* f_files */
        *(u64 *)(b + 64) = 256;                 /* f_ffree */
    }
    *(u32 *)(b + 184) = 255;                    /* f_namemax */
    strncpy0((char *)b + 280, proc_fs ? "procfs" : "tmpfs", 16);
    strncpy0((char *)b + 296, proc_fs ? "procfs" : "tmpfs", 1024);
    strncpy0((char *)b + 1320, proc_fs ? "/proc" : "/", 1024);
    return copyout(p->l1, ubuf, b, sizeof(b)) < 0 ? -EFAULT : 0;
}

/* ------------------------------------------------------------ dispatch */

/* Run Linux call nr with these arguments. */
static long lx(struct trapframe *tf, u64 nr, u64 a0, u64 a1, u64 a2, u64 a3, u64 a4, u64 a5, int *keep)
{
    u64 a[6] = {a0, a1, a2, a3, a4, a5};
    return linux_syscall(tf, nr, a, keep);
}

static long ticks_of_timeval(struct proc *p, u64 utv, int *err)
{
    s64 tv[2];
    if (copyin(p->l1, tv, utv, sizeof(tv)) < 0) {
        *err = -EFAULT;
        return 0;
    }
    *err = 0;
    return tv[0] * TICK_HZ + (tv[1] + 9999) / 10000;
}

void freebsd_syscall(struct trapframe *tf)
{
    struct proc *p = myproc();
    u64 nr = tf->x[8], *a = tf->x;
    u64 b[6] = {a[0], a[1], a[2], a[3], a[4], a[5]};
    if (nr == 0 || nr == 198) { /* syscall() / __syscall(): the number in x0 */
        nr = a[0];
        for (int i = 0; i < 5; i++)
            b[i] = a[i + 1];
    }
    int keep = 0;
    long r = -ENOSYS;
    long r1 = 0;
    switch (nr) {
    case 1: /* exit */
    case 431: /* thr_exit */
        exit(((int)b[0] & 0xff) << 8);
    case 2:  /* fork */
    case 66: /* vfork */
        r = fork(17 /* SIGCHLD */, 0, 0, 0, 0);
        break;
    case 3: r = lx(tf, 63, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 4: r = lx(tf, 64, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 5: r = lx(tf, 56, AT_FDCWD, b[0], open_flags(b[1]), b[2], 0, 0, &keep); break;
    case 6: r = lx(tf, 57, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 7: { /* wait4 */
        int st = 0;
        r = wait4((int)b[0], &st, (int)b[2]);
        st = status_to_freebsd(st);
        if (r > 0 && b[1] && copyout(p->l1, b[1], &st, 4) < 0)
            r = -EFAULT;
        if (r >= 0 && b[3]) {
            static u8 zero[144];
            copyout(p->l1, b[3], zero, sizeof(zero));
        }
        break;
    }
    case 9:   /* link */
    case 57:  /* symlink */
    case 494: /* linkat */
    case 502: /* symlinkat */
        r = -EPERM;
        break;
    case 10: r = lx(tf, 35, AT_FDCWD, b[0], 0, 0, 0, 0, &keep); break;
    case 12: r = lx(tf, 49, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 13: r = lx(tf, 50, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 15: r = lx(tf, 53, AT_FDCWD, b[0], b[1], 0, 0, 0, &keep); break;
    case 16:  /* chown */
    case 23:  /* setuid */
    case 36:  /* sync */
    case 53:  /* sigaltstack */
    case 74:  /* mprotect */
    case 75:  /* madvise */
    case 95:  /* fsync */
    case 96:  /* setpriority */
    case 123: /* fchown */
    case 124: /* fchmod */
    case 165: /* sysarch */
    case 181: /* setgid */
    case 182: /* setegid */
    case 183: /* seteuid */
    case 195: /* setrlimit */
    case 250: /* minherit */
    case 254: /* lchown */
    case 454: /* _umtx_op */
    case 464: /* thr_set_name */
    case 491: /* fchownat */
    case 544: /* procctl */
    case 546: /* futimens */
    case 547: /* utimensat */
        r = 0;
        break;
    case 20: r = p->pid; break;
    case 24: case 25: case 43: case 47: r = 0; break; /* getuid & co */
    case 33: r = lx(tf, 48, AT_FDCWD, b[0], b[1], 0, 0, 0, &keep); break;
    case 37: r = lx(tf, 129, b[0], linux_signal((int)b[1]), 0, 0, 0, 0, &keep); break;
    case 39: r = lx(tf, 173, 0, 0, 0, 0, 0, 0, &keep); break;
    case 41: r = lx(tf, 23, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 49: /* getlogin */
        r = b[1] >= 5 && copyout(p->l1, b[0], "root", 5) == 0 ? 0 : -ERANGE;
        break;
    case 50: /* setlogin */
        r = 0;
        break;
    case 54: { /* ioctl */
        struct file *f = getfile(p, b[0]);
        if (!f) {
            r = -EBADF;
            break;
        }
        u32 req = (u32)b[1];
        if (req == 0x20006601 || req == 0x20006602) { /* FIOCLEX / FIONCLEX */
            if (req == 0x20006601)
                p->cloexec |= 1ul << b[0];
            else
                p->cloexec &= ~(1ul << b[0]);
            r = 0;
            break;
        }
        if (req == 0x8004667e) { /* FIONBIO */
            int on = 0;
            copyin(p->l1, &on, b[2], 4);
            f->flags = on ? f->flags | 0x800 : f->flags & ~0x800;
            r = 0;
            break;
        }
        if (f->type != FD_CONSOLE) {
            r = -ENOTTY;
            break;
        }
        struct fbsd_termios t;
        r = 0;
        switch (req) {
        case 0x402c7413: /* TIOCGETA */
            termios_to_freebsd(&t);
            if (copyout(p->l1, b[2], &t, sizeof(t)) < 0)
                r = -EFAULT;
            break;
        case 0x802c7414: /* TIOCSETA */
        case 0x802c7415: /* TIOCSETAW */
        case 0x802c7416: /* TIOCSETAF */
            if (copyin(p->l1, &t, b[2], sizeof(t)) < 0)
                r = -EFAULT;
            else
                termios_from_freebsd(&t);
            break;
        case 0x40087468: { /* TIOCGWINSZ */
            u16 ws[4] = {25, 80, 0, 0};
            r = copyout(p->l1, b[2], ws, sizeof(ws)) < 0 ? -EFAULT : 0;
            break;
        }
        case 0x40047477: /* TIOCGPGRP */
            r = copyout(p->l1, b[2], &console_pgrp, 4) < 0 ? -EFAULT : 0;
            break;
        case 0x80047476: /* TIOCSPGRP */
            r = copyin(p->l1, &console_pgrp, b[2], 4) < 0 ? -EFAULT : 0;
            break;
        case 0x40047463: /* TIOCGSID */
            r = copyout(p->l1, b[2], &p->sid, 4) < 0 ? -EFAULT : 0;
            break;
        case 0x4004667f: { /* FIONREAD */
            int n = console_ready();
            copyout(p->l1, b[2], &n, 4);
            break;
        }
        case 0x80087467: /* TIOCSWINSZ */
        case 0x20007461: /* TIOCSCTTY */
        case 0x80047410: /* TIOCFLUSH */
        case 0x2000745e: /* TIOCDRAIN */
            break;
        default:
            r = -ENOTTY;
        }
        break;
    }
    case 55: /* reboot(howto) */
        r = lx(tf, 142, 0, 0, (b[0] & (0x8 | 0x4000)) ? 0x4321fedc : 0x01234567, 0, 0, 0, &keep);
        break;
    case 58: r = lx(tf, 78, AT_FDCWD, b[0], b[1], b[2], 0, 0, &keep); break;
    case 59: r = lx(tf, 221, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 60: r = lx(tf, 166, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 73: r = lx(tf, 215, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 79: r = 0; break; /* getgroups */
    case 81: r = p->pgid; break;
    case 82: r = lx(tf, 154, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 89: r = NOFILE; break; /* getdtablesize */
    case 90: /* dup2 */
        if (b[0] == b[1])
            r = getfile(p, b[0]) ? (long)b[1] : -EBADF;
        else
            r = lx(tf, 24, b[0], b[1], 0, 0, 0, 0, &keep);
        break;
    case 92: { /* fcntl */
        u64 cmd = b[1], arg = b[2];
        if (cmd == 17)
            cmd = 1030; /* F_DUPFD_CLOEXEC */
        else if (cmd == 4)
            arg = status_flags_from(arg);
        else if (cmd > 4)
            cmd = 99; /* locks and the like: accepted */
        r = lx(tf, 25, b[0], cmd, arg, 0, 0, 0, &keep);
        if (cmd == 3 && r >= 0)
            r = status_flags_to(r);
        break;
    }
    case 93: { /* select */
        long timeout = -1;
        if (b[4]) {
            int err;
            timeout = ticks_of_timeval(p, b[4], &err);
            if (err) {
                r = err;
                break;
            }
        }
        r = sys_pselect(p, (int)b[0], b[1], b[2], b[3], timeout);
        break;
    }
    case 116: r = lx(tf, 169, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 117: { /* getrusage */
        static u8 zero[144];
        r = copyout(p->l1, b[1], zero, sizeof(zero)) < 0 ? -EFAULT : 0;
        break;
    }
    case 120: r = lx(tf, 65, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 121: r = lx(tf, 66, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 128: r = lx(tf, 38, AT_FDCWD, b[0], AT_FDCWD, b[1], 0, 0, &keep); break;
    case 136: r = lx(tf, 34, AT_FDCWD, b[0], b[1], 0, 0, 0, &keep); break;
    case 137: r = lx(tf, 35, AT_FDCWD, b[0], 0x200, 0, 0, 0, &keep); break;
    case 147: r = lx(tf, 157, 0, 0, 0, 0, 0, 0, &keep); break;
    case 194: { /* getrlimit */
        u64 lim[2] = {~0ul >> 1, ~0ul >> 1};
        if (b[0] == 8) /* RLIMIT_NOFILE */
            lim[0] = lim[1] = NOFILE;
        else if (b[0] == 3) /* RLIMIT_STACK */
            lim[0] = lim[1] = STACK_PAGES * PAGE;
        r = copyout(p->l1, b[1], lim, sizeof(lim)) < 0 ? -EFAULT : 0;
        break;
    }
    case 202: { /* __sysctl(mib, n, old, oldlen, new, newlen) */
        int mib[8];
        u64 n = b[1] > 8 ? 8 : b[1];
        if (copyin(p->l1, mib, b[0], n * 4) < 0) {
            r = -EFAULT;
            break;
        }
        r = b[4] ? 0 : do_sysctl(p, mib_name(mib, (int)n), b[2], b[3]);
        break;
    }
    case 570: { /* __sysctlbyname(name, namelen, old, oldlen, new, newlen) */
        char name[64];
        u64 n = b[1] < sizeof(name) - 1 ? b[1] : sizeof(name) - 1;
        if (copyin(p->l1, name, b[0], n) < 0) {
            r = -EFAULT;
            break;
        }
        name[n] = 0;
        r = b[4] ? 0 : do_sysctl(p, name, b[2], b[3]);
        break;
    }
    case 209: /* poll(fds, n, timeout ms) */
        r = do_poll(p, b[0], b[1], (long)(int)b[2] < 0 ? -1 : (long)(int)b[2] / (1000 / TICK_HZ) + ((int)b[2] > 0));
        break;
    case 232: /* clock_gettime */
    case 234: /* clock_getres */
    {
        u64 id = b[0];
        id = (id == 0 || id == 9 || id == 10 || id == 13) ? 0 : 1;
        r = lx(tf, nr == 232 ? 113 : 114, id, b[1], 0, 0, 0, 0, &keep);
        break;
    }
    case 240: r = lx(tf, 101, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 253: r = 0; break; /* issetugid */
    case 310: r = lx(tf, 156, b[0], 0, 0, 0, 0, 0, &keep); break;
    case 326: /* __getcwd */
        r = lx(tf, 17, b[0], b[1], 0, 0, 0, 0, &keep);
        if (r > 0)
            r = 0;
        break;
    case 331: r = lx(tf, 124, 0, 0, 0, 0, 0, 0, &keep); break;
    case 340: { /* sigprocmask(how, set, oset) */
        u32 set[4];
        u64 old = p->sigmask;
        if (b[1]) {
            if (copyin(p->l1, set, b[1], sizeof(set)) < 0) {
                r = -EFAULT;
                break;
            }
            u64 m = mask_from_freebsd(set);
            if (b[0] == 1)
                p->sigmask |= m;
            else if (b[0] == 2)
                p->sigmask &= ~m;
            else if (b[0] == 3)
                p->sigmask = m;
            else {
                r = -EINVAL;
                break;
            }
            p->sigmask &= ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
        }
        mask_to_freebsd(old, set);
        r = b[2] && copyout(p->l1, b[2], set, sizeof(set)) < 0 ? -EFAULT : 0;
        break;
    }
    case 341: { /* sigsuspend(set) */
        u32 set[4];
        if (copyin(p->l1, set, b[0], sizeof(set)) < 0) {
            r = -EFAULT;
            break;
        }
        p->suspend_mask = p->sigmask;
        p->suspended = 1;
        p->sigmask = mask_from_freebsd(set) & ~(SIGBIT(SIGKILL) | SIGBIT(SIGSTOP));
        while (!signal_pending(p))
            sleep(p);
        tf->x[0] = 4; /* EINTR */
        tf->spsr |= CARRY;
        deliver_signals(tf);
        if (p->suspended) {
            p->sigmask = p->suspend_mask;
            p->suspended = 0;
        }
        return;
    }
    case 343: { /* sigpending */
        u32 set[4];
        mask_to_freebsd(p->sigpending & p->sigmask, set);
        r = copyout(p->l1, b[0], set, sizeof(set)) < 0 ? -EFAULT : 0;
        break;
    }
    case 416: { /* sigaction(sig, act, oact) */
        int sig = linux_signal((int)b[0]);
        if (sig < 1 || sig > NSIG || (b[1] && (sig == SIGKILL || sig == SIGSTOP))) {
            r = -EINVAL;
            break;
        }
        struct {
            u64 handler;
            s32 flags;
            u32 mask[4];
        } __attribute__((packed)) fa;
        struct ksigaction *ka = &p->sigact[sig];
        if (b[2]) {
            memset(&fa, 0, sizeof(fa));
            fa.handler = ka->handler;
            fa.flags = (s32)(((ka->flags & SA_NODEFER) ? 0x10 : 0) | ((ka->flags & SA_RESETHAND) ? 4 : 0) |
                             ((ka->flags & 0x10000000) ? 2 : 0) | ((ka->flags & 4) ? 0x40 : 0));
            mask_to_freebsd(ka->mask, fa.mask);
            if (copyout(p->l1, b[2], &fa, sizeof(fa)) < 0) {
                r = -EFAULT;
                break;
            }
        }
        if (b[1]) {
            if (copyin(p->l1, &fa, b[1], sizeof(fa)) < 0) {
                r = -EFAULT;
                break;
            }
            ka->handler = fa.handler;
            ka->flags = SA_RESTORER | ((fa.flags & 0x10) ? SA_NODEFER : 0) | ((fa.flags & 4) ? SA_RESETHAND : 0) |
                        ((fa.flags & 2) ? 0x10000000 /* SA_RESTART */ : 0) | ((fa.flags & 0x40) ? 4 /* SA_SIGINFO */ : 0);
            ka->restorer = SIGPAGE_FREEBSD;
            ka->mask = mask_from_freebsd(fa.mask);
        }
        r = 0;
        break;
    }
    case 417: /* sigreturn(ucontext) */
        sigreturn(tf);
        return;
    case 432: { /* thr_self(long *id) */
        long id = 100000 + p->pid;
        r = copyout(p->l1, b[0], &id, 8) < 0 ? -EFAULT : 0;
        break;
    }
    case 433: /* thr_kill(id, sig) */
        r = send_signal(p->pid, linux_signal((int)b[1]));
        break;
    case 475: r = lx(tf, 67, b[0], b[1], b[2], b[3], 0, 0, &keep); break;
    case 476: r = lx(tf, 68, b[0], b[1], b[2], b[3], 0, 0, &keep); break;
    case 477: { /* mmap(addr, len, prot, flags, fd, pos) */
        long fl = (long)b[3];
        long lf = (fl & 3) | ((fl & 0x10) ? 0x10 : 0) | ((fl & 0x1000) ? 0x20 : 0);
        if (fl & 0x2000) { /* MAP_GUARD: reserve addresses only */
            u64 len = (b[1] + PAGE - 1) & ~(PAGE - 1);
            if (fl & 0x10) {
                r = (long)b[0];
            } else {
                r = (long)p->mmap_next;
                p->mmap_next += len + PAGE;
            }
            break;
        }
        u32 align = (u32)(fl >> 24) & 0xff;
        if (align && !(fl & 0x10)) { /* MAP_ALIGNED(n) */
            u64 m = (1ul << align) - 1;
            p->mmap_next = (p->mmap_next + m) & ~m;
        }
        if ((fl & 0x10) && (fl & 0x4000)) /* MAP_FIXED | MAP_EXCL */
            lf |= 0x10;
        r = sys_mmap(p, b[0], b[1], (int)lf, (long)b[4], b[5]);
        break;
    }
    case 478: r = lx(tf, 62, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 479: r = lx(tf, 45, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 480: r = lx(tf, 46, b[0], b[1], 0, 0, 0, 0, &keep); break;
    case 487: { /* cpuset_getaffinity(level, which, id, size, mask) */
        u8 m[32];
        memset(m, 0, sizeof(m));
        m[0] = 1;
        r = copyout(p->l1, b[4], m, b[3] < sizeof(m) ? b[3] : sizeof(m)) < 0 ? -EFAULT : 0;
        break;
    }
    case 489: r = lx(tf, 48, b[0], b[1], b[2], at_flags(b[3]), 0, 0, &keep); break;
    case 490: r = lx(tf, 53, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 496: r = lx(tf, 34, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 499: r = lx(tf, 56, b[0], b[1], open_flags(b[2]), b[3], 0, 0, &keep); break;
    case 500: r = lx(tf, 78, b[0], b[1], b[2], b[3], 0, 0, &keep); break;
    case 501: r = lx(tf, 38, b[0], b[1], b[2], b[3], 0, 0, &keep); break;
    case 503: r = lx(tf, 35, b[0], b[1], at_flags(b[2]) & 0x200, 0, 0, 0, &keep); break;
    case 522: r = lx(tf, 72, b[0], b[1], b[2], b[3], b[4], 0, &keep); break; /* pselect */
    case 542: /* pipe2(fds, flags) */
        r = lx(tf, 59, b[0], ((b[1] & 0x100000) ? 0x80000 : 0) | ((b[1] & 4) ? 0x800 : 0), 0, 0, 0, 0, &keep);
        break;
    case 545: r = lx(tf, 73, b[0], b[1], b[2], 0, 0, 0, &keep); break; /* ppoll */
    case 551: { /* fstat */
        struct file *f = getfile(p, b[0]);
        struct kstat st;
        r = f ? stat_file(f, &st) : -EBADF;
        if (r == 0)
            r = put_stat(p, b[1], &st);
        break;
    }
    case 552: { /* fstatat(fd, path, sb, flag) */
        char abs[PATHMAX];
        struct kstat st;
        r = at_path(p, (long)(int)b[0], b[1], abs, (b[3] & 0x4000) != 0);
        if (r == 0) {
            char c0 = 1;
            copyin(p->l1, &c0, b[1], 1);
            struct file *f = (!c0 && (int)b[0] != AT_FDCWD) ? getfile(p, b[0]) : 0;
            r = f ? stat_file(f, &st) : stat_path(abs, &st);
        }
        if (r == 0)
            r = put_stat(p, b[2], &st);
        break;
    }
    case 554: r = getdirentries(p, b[0], b[1], b[2], b[3]); break;
    case 191: /* pathconf */
    case 192: /* fpathconf */
    case 513: /* lpathconf */
        switch (b[1]) {
        case 1: r = 1; break;     /* _PC_LINK_MAX */
        case 4: r = 255; break;   /* _PC_NAME_MAX */
        case 5: r = 1024; break;  /* _PC_PATH_MAX */
        case 6: r = 512; break;   /* _PC_PIPE_BUF */
        default: r = 0;           /* no ACLs, extended attributes and the like */
        }
        break;
    case 569: /* copy_file_range(in, inoff, out, outoff, len, flags): as sendfile */
        r = b[3] ? -EINVAL : lx(tf, 71, b[2], b[0], b[1], b[4], 0, 0, &keep);
        break;
    case 516: /* cap_enter: Capsicum sandboxing, accepted (not enforced) */
    case 533: /* cap_rights_limit */
    case 534: /* cap_ioctls_limit */
    case 536: /* cap_fcntls_limit */
        r = 0;
        break;
    case 517: { /* cap_getmode */
        u32 zero = 0;
        r = copyout(p->l1, b[0], &zero, 4) < 0 ? -EFAULT : 0;
        break;
    }
    case 421: /* getcontext */
    case 443: /* thr_wake */
    case 466: /* rtprio_thread */
        r = 0;
        break;
    case 555: { /* statfs(path, buf) */
        char abs[PATHMAX];
        struct kstat st;
        r = at_path(p, AT_FDCWD, b[0], abs, 0);
        if (r == 0)
            r = stat_path(abs, &st);
        if (r == 0)
            r = statfs_out(p, b[1], abs);
        break;
    }
    case 556: { /* fstatfs */
        struct file *f = getfile(p, b[0]);
        r = f ? statfs_out(p, b[1], f->type == FD_DIR ? f->dir : "/") : -EBADF;
        break;
    }
    case 557: /* getfsstat(buf, size, mode): one file system */
        if (b[0] && b[1] >= 2344)
            r = statfs_out(p, b[0], "/") < 0 ? -EFAULT : 1;
        else
            r = 1;
        break;
    case 563: r = lx(tf, 278, b[0], b[1], b[2], 0, 0, 0, &keep); break;
    case 575: /* close_range(low, high, flags) */
        for (u64 fd = b[0]; fd <= b[1] && fd < NOFILE; fd++)
            if (p->ofile[fd]) {
                fileclose(p->ofile[fd]);
                p->ofile[fd] = 0;
            }
        r = 0;
        break;
    default: {
        /* say once which call is missing */
        static u64 told[10];
        if (nr < 640 && !((told[nr / 64] >> (nr % 64)) & 1)) {
            told[nr / 64] |= 1ul << (nr % 64);
            printf("lleix: FreeBSD system call %lu (from %s) not implemented\n", nr, p->name);
        }
        r = -ENOSYS;
    }
    }
    if (keep)
        return; /* execve: the frame starts the new program */
    if (r < 0) {
        tf->x[0] = (u64)freebsd_errno(-r);
        tf->spsr |= CARRY;
    } else {
        tf->x[0] = (u64)r;
        tf->x[1] = (u64)r1;
        tf->spsr &= ~CARRY;
    }
}
