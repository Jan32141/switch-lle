/* lleix user library. */
#include "ulib.h"

extern char **environ;

static long sys6(long n, long a, long b, long c, long d, long e)
{
    register long x8 __asm__("x8") = n;
    register long x0 __asm__("x0") = a;
    register long x1 __asm__("x1") = b;
    register long x2 __asm__("x2") = c;
    register long x3 __asm__("x3") = d;
    register long x4 __asm__("x4") = e;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4) : "memory");
    return x0;
}
#define sys(n, a, b, c) sys6(n, (long)(a), (long)(b), (long)(c), 0, 0)
/* -1 for a failed call (the kernel returns -errno) */
static long ok(long r)
{
    return r < 0 ? -1 : r;
}
#define AT_FDCWD (-100)

int ioctl(int fd, unsigned long req, void *arg) { return (int)ok(sys(29, fd, req, arg)); }
void *mmap(void *addr, unsigned long len, int prot, int flags, int fd, long off)
{
    register long x8 __asm__("x8") = 222;
    register long x0 __asm__("x0") = (long)addr;
    register long x1 __asm__("x1") = (long)len;
    register long x2 __asm__("x2") = prot;
    register long x3 __asm__("x3") = flags;
    register long x4 __asm__("x4") = fd;
    register long x5 __asm__("x5") = off;
    __asm__ volatile("svc #0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5) : "memory");
    long r = x0;
    return r < 0 ? (void *)-1 : (void *)r;
}

void exit(int status)
{
    sys(94, status, 0, 0);
    for (;;)
        ;
}
int fork(void) { return (int)ok(sys(220, 17 /* SIGCHLD */, 0, 0)); }
int wait(int *status) { return (int)ok(sys6(260, -1, (long)status, 0, 0, 0)); }
int exec(const char *path, char *const argv[]) { return (int)ok(sys(221, path, argv, environ)); }
long read(int fd, void *buf, long n) { return ok(sys(63, fd, buf, n)); }
long write(int fd, const void *buf, long n) { return ok(sys(64, fd, buf, n)); }
int open(const char *path, int flags) { return (int)ok(sys6(56, AT_FDCWD, (long)path, flags, 0644, 0)); }
int close(int fd) { return (int)ok(sys(57, fd, 0, 0)); }
int getpid(void) { return (int)sys(172, 0, 0, 0); }
void *sbrk(long n)
{
    static long cur;
    if (!cur)
        cur = sys(214, 0, 0, 0);
    long old = cur, want = cur + n;
    if (sys(214, want, 0, 0) != want)
        return (void *)-1;
    cur = want;
    return (void *)old;
}
int dup(int fd) { return (int)ok(sys(23, fd, 0, 0)); }
int pipe(int fds[2]) { return (int)ok(sys(59, fds, 0, 0)); }
int chdir(const char *path) { return (int)ok(sys(49, path, 0, 0)); }
int getcwd(char *buf, unsigned long n) { return sys(17, buf, n, 0) < 0 ? -1 : 0; }
long uptime(void)
{
    long ts[2];
    sys(113, 1 /* CLOCK_MONOTONIC */, ts, 0);
    return ts[0] * 100 + ts[1] / 10000000;
}
int sleep_ticks(long ticks)
{
    long ts[2] = {ticks / 100, (ticks % 100) * 10000000};
    return (int)ok(sys(101, ts, 0, 0));
}
int kill(int pid) { return (int)ok(sys(129, pid, 15 /* SIGTERM */, 0)); }
int unlink(const char *path) { return (int)ok(sys(35, AT_FDCWD, path, 0)); }
int ps(struct procinfo *buf, int max) { return (int)ok(sys(SYS_lleix_procs, buf, max, 0)); }
long meminfo(void)
{
    unsigned long si[14];
    sys(179, si, 0, 0);
    return (long)si[5];
}
int poweroff(int mode)
{
    return (int)ok(sys6(142, 0xfee1dead, 672274793, mode == REBOOT ? 0x01234567 : 0x4321fedc, 0, 0));
}
int stat(const char *path, struct stat *st)
{
    unsigned long k[16];
    if (sys6(79, AT_FDCWD, (long)path, (long)k, 0, 0) < 0)
        return -1;
    st->size = k[6];
    st->isdir = (((unsigned)k[2]) & 0170000) == 0040000;
    return 0;
}
int getdents(int fd, void *buf, long n) { return (int)ok(sys(61, fd, buf, n)); }
int sigaction_simple(int sig, void (*handler)(int))
{
    extern void sig_restorer(void);
    unsigned long act[4] = {(unsigned long)handler, 0x04000000 /* SA_RESTORER */, (unsigned long)sig_restorer, 0};
    return (int)ok(sys6(134, sig, (long)act, 0, 8, 0));
}
__asm__(".global sig_restorer\nsig_restorer:\n mov x8, #139\n svc #0\n");

/* ------------------------------------------------------------ strings */

size_t strlen(const char *s)
{
    size_t n = 0;
    while (s[n])
        n++;
    return n;
}

int strcmp(const char *a, const char *b)
{
    while (*a && *a == *b)
        a++, b++;
    return (unsigned char)*a - (unsigned char)*b;
}

int strncmp(const char *a, const char *b, size_t n)
{
    for (; n; n--, a++, b++) {
        if (*a != *b)
            return (unsigned char)*a - (unsigned char)*b;
        if (!*a)
            return 0;
    }
    return 0;
}

char *strcpy(char *d, const char *s)
{
    char *r = d;
    while ((*d++ = *s++))
        ;
    return r;
}

char *strchr(const char *s, int c)
{
    for (; *s; s++)
        if (*s == (char)c)
            return (char *)s;
    return c ? 0 : (char *)s;
}

void *memcpy(void *d, const void *s, size_t n)
{
    char *dp = d;
    const char *sp = s;
    while (n--)
        *dp++ = *sp++;
    return d;
}

void *memmove(void *d, const void *s, size_t n)
{
    char *dp = d;
    const char *sp = s;
    if (dp < sp)
        while (n--)
            *dp++ = *sp++;
    else
        while (n--)
            dp[n] = sp[n];
    return d;
}

void *memset(void *d, int c, size_t n)
{
    char *dp = d;
    while (n--)
        *dp++ = (char)c;
    return d;
}

int memcmp(const void *a, const void *b, size_t n)
{
    const unsigned char *x = a, *y = b;
    for (; n; n--, x++, y++)
        if (*x != *y)
            return *x - *y;
    return 0;
}

int atoi(const char *s)
{
    int n = 0, neg = *s == '-';
    if (neg)
        s++;
    while (*s >= '0' && *s <= '9')
        n = n * 10 + (*s++ - '0');
    return neg ? -n : n;
}

/* ------------------------------------------------------------- malloc */

struct block {
    size_t size; /* bytes after the header */
    struct block *next;
};
static struct block *free_list;

void *malloc(size_t n)
{
    n = (n + 15) & ~(size_t)15;
    for (struct block **pp = &free_list; *pp; pp = &(*pp)->next) {
        struct block *b = *pp;
        if (b->size >= n) {
            *pp = b->next;
            return b + 1;
        }
    }
    size_t want = n < 4096 ? 4096 : n;
    struct block *b = sbrk(sizeof(struct block) + want);
    if (b == (void *)-1)
        return 0;
    b->size = want;
    if (want > n + 2 * sizeof(struct block)) {
        /* keep the rest for later */
        struct block *rest = (struct block *)((char *)(b + 1) + n);
        rest->size = want - n - sizeof(struct block);
        rest->next = free_list;
        free_list = rest;
        b->size = n;
    }
    return b + 1;
}

void free(void *p)
{
    if (!p)
        return;
    struct block *b = (struct block *)p - 1;
    b->next = free_list;
    free_list = b;
}

/* ------------------------------------------------------------- printf */

struct out {
    char *buf;
    size_t cap, len;
};

static void put(struct out *o, char c)
{
    if (o->len + 1 < o->cap)
        o->buf[o->len] = c;
    o->len++;
}

static void put_num(struct out *o, unsigned long v, int base, int width, char pad, int neg, int left)
{
    char tmp[24];
    int n = 0;
    do {
        tmp[n++] = "0123456789abcdef"[v % base];
        v /= base;
    } while (v);
    if (neg)
        tmp[n++] = '-';
    int fill = width > n ? width - n : 0;
    if (!left)
        while (fill--)
            put(o, pad);
    while (n)
        put(o, tmp[--n]);
    if (left)
        while (fill-- > 0)
            put(o, ' ');
}

static void format(struct out *o, const char *fmt, va_list ap)
{
    for (; *fmt; fmt++) {
        if (*fmt != '%') {
            put(o, *fmt);
            continue;
        }
        fmt++;
        int left = 0, width = 0, lng = 0;
        char pad = ' ';
        if (*fmt == '-')
            left = 1, fmt++;
        if (*fmt == '0')
            pad = '0', fmt++;
        while (*fmt >= '0' && *fmt <= '9')
            width = width * 10 + (*fmt++ - '0');
        while (*fmt == 'l')
            lng = 1, fmt++;
        switch (*fmt) {
        case 'd': {
            long v = lng ? va_arg(ap, long) : va_arg(ap, int);
            put_num(o, v < 0 ? -(unsigned long)v : (unsigned long)v, 10, width, pad, v < 0, left);
            break;
        }
        case 'u':
            put_num(o, lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned), 10, width, pad, 0, left);
            break;
        case 'x':
            put_num(o, lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned), 16, width, pad, 0, left);
            break;
        case 'p':
            put(o, '0');
            put(o, 'x');
            put_num(o, (unsigned long)va_arg(ap, void *), 16, width, pad, 0, left);
            break;
        case 'c':
            put(o, (char)va_arg(ap, int));
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (!s)
                s = "(null)";
            int n = (int)strlen(s);
            if (!left)
                for (int i = n; i < width; i++)
                    put(o, ' ');
            while (*s)
                put(o, *s++);
            if (left)
                for (int i = n; i < width; i++)
                    put(o, ' ');
            break;
        }
        case '%':
            put(o, '%');
            break;
        default:
            put(o, '%');
            put(o, *fmt);
        }
    }
}

int vfprintf(int fd, const char *fmt, va_list ap)
{
    char buf[512];
    struct out o = {buf, sizeof(buf), 0};
    format(&o, fmt, ap);
    size_t n = o.len < sizeof(buf) ? o.len : sizeof(buf) - 1;
    write(fd, buf, (long)n);
    return (int)o.len;
}

int printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vfprintf(1, fmt, ap);
    va_end(ap);
    return n;
}

int fprintf(int fd, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vfprintf(fd, fmt, ap);
    va_end(ap);
    return n;
}

int snprintf(char *buf, size_t cap, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    struct out o = {buf, cap, 0};
    format(&o, fmt, ap);
    va_end(ap);
    if (cap)
        buf[o.len < cap ? o.len : cap - 1] = 0;
    return (int)o.len;
}

int puts(const char *s)
{
    write(1, s, (long)strlen(s));
    write(1, "\n", 1);
    return 0;
}

/* Read one line (without the newline); -1 at end of input. */
int getline_fd(int fd, char *buf, int max)
{
    int n = 0;
    while (n < max - 1) {
        char c;
        long r = read(fd, &c, 1);
        if (r <= 0) {
            if (n == 0)
                return -1;
            break;
        }
        if (c == '\n')
            break;
        buf[n++] = c;
    }
    buf[n] = 0;
    return n;
}
