/* /proc: process and system information as text, made when opened. */
#include "kernel.h"

struct out {
    char *buf;
    int cap, len;
};

static void put(struct out *o, const char *s)
{
    while (*s && o->len < o->cap)
        o->buf[o->len++] = *s++;
}

static void putn(struct out *o, u64 v)
{
    char tmp[24];
    int n = 0;
    do {
        tmp[n++] = '0' + v % 10;
        v /= 10;
    } while (v);
    while (n && o->len < o->cap)
        o->buf[o->len++] = tmp[--n];
}

static int atoi_n(const char *s, const char **end)
{
    int n = 0;
    if (*s < '0' || *s > '9')
        return -1;
    while (*s >= '0' && *s <= '9')
        n = n * 10 + (*s++ - '0');
    *end = s;
    return n;
}

static struct proc *by_pid(int pid)
{
    for (int i = 0; i < NPROC; i++)
        if (proc[i].pid == pid && proc[i].state != UNUSED && proc[i].state != EMBRYO)
            return &proc[i];
    return 0;
}

/* /proc/self... -> /proc/<pid>... */
void procfs_self(const char *abs, char *out)
{
    if (strncmp(abs, "/proc/self", 10) == 0 && (abs[10] == 0 || abs[10] == '/')) {
        struct out o = {out, PATHMAX - 1, 0};
        put(&o, "/proc/");
        putn(&o, myproc()->pid);
        put(&o, abs + 10);
        out[o.len] = 0;
    } else {
        strncpy0(out, abs, PATHMAX);
    }
}

int procfs_path(const char *abs)
{
    return strncmp(abs, "/proc", 5) == 0 && (abs[5] == 0 || abs[5] == '/');
}

/* The process a /proc/<pid>[/...] path names, and the rest. */
static struct proc *pid_path(const char *abs, const char **rest)
{
    const char *e;
    if (strncmp(abs, "/proc/", 6) != 0)
        return 0;
    int pid = atoi_n(abs + 6, &e);
    if (pid < 0 || (*e && *e != '/'))
        return 0;
    *rest = e;
    return by_pid(pid);
}

int procfs_isdir(const char *abs)
{
    const char *rest;
    if (strcmp(abs, "/proc") == 0)
        return 1;
    return pid_path(abs, &rest) && !*rest;
}

static const char *const sysfiles[] = {"meminfo", "mounts", "uptime", "loadavg", "stat", "cpuinfo", "version", "filesystems", "self", 0};
static const char *const pidfiles[] = {"stat", "status", "cmdline", "comm", "exe", 0};

int procfs_dirent(const char *dir, u64 index, char *name, int *type, u64 *ino)
{
    const char *rest;
    struct proc *p = pid_path(dir, &rest);
    if (p) {
        for (u64 i = 0; pidfiles[i]; i++)
            if (i == index) {
                strncpy0(name, pidfiles[i], 64);
                *type = 8;
                *ino = 0x500000 + p->pid * 16 + i;
                return 1;
            }
        return 0;
    }
    if (strcmp(dir, "/proc") != 0)
        return 0;
    u64 n = 0;
    for (int i = 0; i < NPROC; i++) {
        if (proc[i].state == UNUSED || proc[i].state == EMBRYO)
            continue;
        if (n++ == index) {
            struct out o = {name, 63, 0};
            putn(&o, proc[i].pid);
            name[o.len] = 0;
            *type = 4;
            *ino = 0x400000 + proc[i].pid;
            return 1;
        }
    }
    for (u64 i = 0; sysfiles[i]; i++)
        if (n + i == index) {
            strncpy0(name, sysfiles[i], 64);
            *type = i == 8 ? 10 /* link */ : 8;
            *ino = 0x300000 + i;
            return 1;
        }
    return 0;
}

int procfs_readlink(const char *abs, char *buf, int cap)
{
    struct out o = {buf, cap, 0};
    const char *rest;
    if (strcmp(abs, "/proc/self") == 0) {
        putn(&o, myproc()->pid);
        return o.len;
    }
    struct proc *p = pid_path(abs, &rest);
    if (p && strcmp(rest, "/exe") == 0) {
        put(&o, p->exe);
        return o.len;
    }
    return -EINVAL;
}

static char state_char(struct proc *p)
{
    switch (p->state) {
    case SLEEPING: return 'S';
    case RUNNABLE:
    case RUNNING: return 'R';
    case ZOMBIE: return 'Z';
    default: return '?';
    }
}

static u64 rss_pages(struct proc *p)
{
    return (p->brk > p->brk_base ? (p->brk - p->brk_base) / PAGE : 0) + STACK_PAGES + 64;
}

/* The contents of a /proc file, or -ENOENT. */
int procfs_read(const char *abs, char *buf, int cap)
{
    struct out o = {buf, cap, 0};
    const char *rest;
    struct proc *p = pid_path(abs, &rest);
    u64 secs = ticks / TICK_HZ, hund = ticks % TICK_HZ;
    if (p) {
        if (strcmp(rest, "/stat") == 0) {
            putn(&o, p->pid);
            put(&o, " (");
            put(&o, p->name);
            put(&o, ") ");
            char st[3] = {state_char(p), ' ', 0};
            put(&o, st);
            putn(&o, p->parent ? p->parent->pid : 0);
            put(&o, " ");
            putn(&o, p->pgid);
            put(&o, " ");
            putn(&o, p->sid);
            put(&o, " 34817 "); /* tty: /dev/ttyS0-ish */
            putn(&o, console_pgrp);
            put(&o, " 0 0 0 0 0 ");
            putn(&o, ticks - p->start_ticks); /* utime */
            put(&o, " 0 0 0 20 0 1 0 ");
            putn(&o, p->start_ticks);
            put(&o, " ");
            putn(&o, rss_pages(p) * PAGE); /* vsize */
            put(&o, " ");
            putn(&o, rss_pages(p));
            put(&o, " 18446744073709551615 0 0 0 0 0 0 0 0 0 0 0 0 0 17 0 0 0 0 0 0\n");
        } else if (strcmp(rest, "/status") == 0) {
            put(&o, "Name:\t");
            put(&o, p->name);
            put(&o, "\nState:\t");
            char st[2] = {state_char(p), 0};
            put(&o, st);
            put(&o, "\nPid:\t");
            putn(&o, p->pid);
            put(&o, "\nPPid:\t");
            putn(&o, p->parent ? p->parent->pid : 0);
            put(&o, "\nUid:\t0\t0\t0\t0\nGid:\t0\t0\t0\t0\nVmRSS:\t");
            putn(&o, rss_pages(p) * 4);
            put(&o, " kB\nThreads:\t1\n");
        } else if (strcmp(rest, "/cmdline") == 0) {
            for (int i = 0; i < p->cmdlen && o.len < o.cap; i++)
                o.buf[o.len++] = p->cmdline[i];
        } else if (strcmp(rest, "/comm") == 0) {
            put(&o, p->name);
            put(&o, "\n");
        } else {
            return -ENOENT;
        }
        return o.len;
    }
    if (strcmp(abs, "/proc/meminfo") == 0) {
        u64 total = total_pages() * 4, freek = free_pages() * 4;
        put(&o, "MemTotal:       ");
        putn(&o, total);
        put(&o, " kB\nMemFree:        ");
        putn(&o, freek);
        put(&o, " kB\nMemAvailable:   ");
        putn(&o, freek);
        put(&o, " kB\nBuffers:               0 kB\nCached:                0 kB\nSwapCached:            0 kB\n"
                "SwapTotal:             0 kB\nSwapFree:              0 kB\nShmem:                 0 kB\n"
                "SReclaimable:          0 kB\n");
    } else if (strcmp(abs, "/proc/mounts") == 0) {
        put(&o, "ramfs / ramfs rw 0 0\nproc /proc proc rw 0 0\n");
    } else if (strcmp(abs, "/proc/uptime") == 0) {
        putn(&o, secs);
        put(&o, hund < 10 ? ".0" : ".");
        putn(&o, hund);
        put(&o, " 0.00\n");
    } else if (strcmp(abs, "/proc/loadavg") == 0) {
        int n = 0, last = 0;
        for (int i = 0; i < NPROC; i++)
            if (proc[i].state != UNUSED) {
                n++;
                if (proc[i].pid > last)
                    last = proc[i].pid;
            }
        put(&o, "0.00 0.00 0.00 1/");
        putn(&o, n);
        put(&o, " ");
        putn(&o, last);
        put(&o, "\n");
    } else if (strcmp(abs, "/proc/stat") == 0) {
        put(&o, "cpu  ");
        putn(&o, ticks / 2);
        put(&o, " 0 0 ");
        putn(&o, ticks - ticks / 2);
        put(&o, " 0 0 0 0 0 0\ncpu0 ");
        putn(&o, ticks / 2);
        put(&o, " 0 0 ");
        putn(&o, ticks - ticks / 2);
        put(&o, " 0 0 0 0 0 0\nbtime ");
        putn(&o, realtime_seconds() - secs);
        put(&o, "\nprocesses 0\nprocs_running 1\nprocs_blocked 0\n");
    } else if (strcmp(abs, "/proc/cpuinfo") == 0) {
        put(&o, "processor\t: 0\nBogoMIPS\t: 38.40\nFeatures\t: fp asimd evtstrm aes pmull sha1 sha2 crc32\n"
                "CPU implementer\t: 0x41\nCPU architecture: 8\nCPU variant\t: 0x1\nCPU part\t: 0xd07\n"
                "CPU revision\t: 1\n\nHardware\t: Nintendo Switch (Tegra X1)\n");
    } else if (strcmp(abs, "/proc/version") == 0) {
        put(&o, "Linux version 6.1.0-lleix (lleix 0.2, Tegra X1)\n");
    } else if (strcmp(abs, "/proc/filesystems") == 0) {
        put(&o, "nodev\tramfs\nnodev\tproc\n");
    } else {
        return -ENOENT;
    }
    return o.len;
}
