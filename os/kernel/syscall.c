/* System calls. */
#include "kernel.h"
#include "syscall.h"

static int fdalloc(struct proc *p, struct file *f)
{
    for (int fd = 0; fd < NOFILE; fd++)
        if (!p->ofile[fd]) {
            p->ofile[fd] = f;
            return fd;
        }
    return -1;
}

static struct file *getfile(struct proc *p, u64 fd)
{
    return fd < NOFILE ? p->ofile[fd] : 0;
}

static int user_path(struct proc *p, u64 uaddr, char *abs)
{
    char path[128];
    if (copyinstr(p, path, uaddr, sizeof(path)) < 0)
        return -1;
    return fs_resolve(p->cwd, path, abs);
}

static long sys_exec(struct proc *p, u64 upath, u64 uargv)
{
    char abs[64];
    static char args[32][128];
    static char *argv[33];
    int argc = 0;
    if (user_path(p, upath, abs) < 0)
        return -1;
    for (;; argc++) {
        u64 a;
        if (argc >= 32 || copyin(p, &a, uargv + argc * 8, 8) < 0)
            return -1;
        if (!a)
            break;
        if (copyinstr(p, args[argc], a, sizeof(args[argc])) < 0)
            return -1;
        argv[argc] = args[argc];
    }
    argv[argc] = 0;
    return exec(abs, argv, argc);
}

static long sys_open(struct proc *p, u64 upath, int flags)
{
    char abs[64];
    if (user_path(p, upath, abs) < 0)
        return -1;
    struct file *f = filealloc();
    if (!f)
        return -1;
    if (fs_isdir(abs) && !fs_lookup(abs)) {
        if (flags & (O_WRONLY | O_RDWR)) {
            f->ref = 0;
            return -1;
        }
        f->type = FD_DIR;
        f->readable = 1;
        strncpy0(f->dir, abs, sizeof(f->dir));
    } else {
        struct inode *ip = (flags & O_CREAT) ? fs_create(abs) : fs_lookup(abs);
        if (!ip) {
            f->ref = 0;
            return -1;
        }
        if (flags & O_TRUNC)
            fs_truncate(ip);
        f->type = FD_FILE;
        f->ip = ip;
        f->readable = (flags & 3) != O_WRONLY;
        f->writable = (flags & 3) != O_RDONLY;
        f->off = (flags & O_APPEND) ? ip->size : 0;
    }
    int fd = fdalloc(p, f);
    if (fd < 0)
        fileclose(f);
    return fd;
}

static void pmic_power_off(void)
{
    const u32 i2c = I2C5;
    REG32(i2c + 0x04) = 0x3c << 1;
    REG32(i2c + 0x0c) = 0x41 | (1 << 1) << 8; /* ONOFFCNFG1: SFT_RST_WK.. PWR_OFF */
    REG32(i2c + 0x00) = (1 << 1) | 0x2800;
    REG32(i2c + 0x8c) = 0x25;
    while (REG32(i2c + 0x8c) & 1)
        ;
    REG32(i2c + 0x00) |= 0x200;
    while (REG32(i2c + 0x1c) & 0x100)
        ;
}

void syscall(struct trapframe *tf)
{
    struct proc *p = myproc();
    u64 *a = tf->x;
    long r = -1;
    switch (tf->x[8]) {
    case SYS_exit:
        exit((int)a[0]);
    case SYS_fork:
        r = fork();
        break;
    case SYS_wait: {
        int st = 0;
        r = wait(&st);
        if (r >= 0 && a[0] && copyout(p, a[0], &st, sizeof(st)) < 0)
            r = -1;
        break;
    }
    case SYS_exec:
        r = sys_exec(p, a[0], a[1]);
        if (r >= 0)
            return; /* the frame now starts the new program */
        break;
    case SYS_read: {
        struct file *f = getfile(p, a[0]);
        r = f ? fileread(f, a[1], (int)a[2]) : -1;
        break;
    }
    case SYS_write: {
        struct file *f = getfile(p, a[0]);
        r = f ? filewrite(f, a[1], (int)a[2]) : -1;
        break;
    }
    case SYS_open:
        r = sys_open(p, a[0], (int)a[1]);
        break;
    case SYS_close: {
        struct file *f = getfile(p, a[0]);
        if (f) {
            p->ofile[a[0]] = 0;
            fileclose(f);
            r = 0;
        }
        break;
    }
    case SYS_getpid:
        r = p->pid;
        break;
    case SYS_sbrk:
        r = (long)p->brk;
        if (growproc((long)a[0]) < 0)
            r = -1;
        break;
    case SYS_dup: {
        struct file *f = getfile(p, a[0]);
        if (f) {
            r = fdalloc(p, f);
            if (r >= 0)
                filedup(f);
        }
        break;
    }
    case SYS_pipe: {
        struct file *rf, *wf;
        if (pipealloc(&rf, &wf) < 0)
            break;
        int fds[2] = {fdalloc(p, rf), -1};
        if (fds[0] >= 0)
            fds[1] = fdalloc(p, wf);
        if (fds[1] < 0 || copyout(p, a[0], fds, sizeof(fds)) < 0) {
            if (fds[0] >= 0)
                p->ofile[fds[0]] = 0;
            if (fds[1] >= 0)
                p->ofile[fds[1]] = 0;
            fileclose(rf);
            fileclose(wf);
            break;
        }
        r = 0;
        break;
    }
    case SYS_chdir: {
        char abs[64];
        if (user_path(p, a[0], abs) == 0 && fs_isdir(abs) && !fs_lookup(abs)) {
            memcpy(p->cwd, abs, sizeof(abs));
            r = 0;
        }
        break;
    }
    case SYS_getcwd: {
        u64 n = strlen(p->cwd) + 1;
        if (n <= a[1] && copyout(p, a[0], p->cwd, n) == 0)
            r = 0;
        break;
    }
    case SYS_uptime:
        r = (long)ticks;
        break;
    case SYS_sleep: {
        u64 until = ticks + a[0];
        while (ticks < until && !p->killed)
            sleep((void *)&ticks);
        r = p->killed ? -1 : 0;
        break;
    }
    case SYS_kill:
        r = kill((int)a[0]);
        break;
    case SYS_unlink: {
        char abs[64];
        if (user_path(p, a[0], abs) == 0)
            r = fs_unlink(abs);
        break;
    }
    case SYS_ps: {
        struct procinfo pi;
        r = 0;
        for (int i = 0; i < NPROC && (u64)r < a[1]; i++) {
            struct proc *q = &proc[i];
            if (q->state == UNUSED || q->state == EMBRYO)
                continue;
            memset(&pi, 0, sizeof(pi));
            pi.pid = q->pid;
            pi.ppid = q->parent ? q->parent->pid : 0;
            pi.state = q->state == SLEEPING ? 1 : q->state == RUNNABLE ? 2 : q->state == RUNNING ? 3 : 4;
            pi.mem = q->brk > USER_BASE ? q->brk - USER_BASE + USER_STACK_PAGES * PAGE : 0;
            pi.ticks = ticks - q->start_ticks;
            memcpy(pi.name, q->name, sizeof(pi.name));
            if (copyout(p, a[0] + r * sizeof(pi), &pi, sizeof(pi)) < 0)
                return;
            r++;
        }
        break;
    }
    case SYS_meminfo:
        r = (long)(free_pages() * PAGE);
        break;
    case SYS_poweroff:
        printf("lleix: %s\n", a[0] == REBOOT ? "rebooting" : "powering off");
        if (a[0] == REBOOT)
            REG32(PMC + 0x000) |= 1 << 4; /* PMC_CNTRL.MAIN_RST */
        else
            pmic_power_off();
        for (;;)
            __asm__ volatile("wfi");
    case SYS_stat: {
        char abs[64];
        struct stat st = {0, 0, 0};
        if (user_path(p, a[0], abs) < 0)
            break;
        struct inode *ip = fs_lookup(abs);
        if (ip)
            st.size = ip->size;
        else if (fs_isdir(abs))
            st.isdir = 1;
        else
            break;
        r = copyout(p, a[1], &st, sizeof(st));
        break;
    }
    }
    tf->x[0] = (u64)r;
}
