/* lleix: a small Unix-like kernel for the Tegra X1 (Nintendo Switch) that
 * speaks the Linux AArch64 system call interface. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "../../fw/common/regs.h"

typedef uint64_t u64;
typedef int64_t s64;
typedef int32_t s32;
typedef int16_t s16;
typedef int8_t s8;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;

#define PAGE 4096ul
#define NPROC 64
#define NOFILE 64
#define NFILE 256
#define KSTACK (4 * PAGE)
#define PATHMAX 128

/*
 * Address space (TTBR0, 39-bit): user space is [0, 1 GiB) and
 * [4 GiB, 512 GiB); the kernel maps [1 GiB, 4 GiB) one to one (registers,
 * IRAM, DRAM), present but not accessible in every process.
 */
#define USER_LOW_END 0x40000000ul
#define USER_HIGH 0x100000000ul
#define USER_END 0x8000000000ul
#define STACK_TOP 0x7ffffff000ul
#define STACK_PAGES 64
#define MMAP_BASE 0x4000000000ul
#define SIGPAGE STACK_TOP /* "mov x8, #139; svc #0": rt_sigreturn for handlers */
static inline int user_va(u64 va)
{
    return va < USER_LOW_END || (va >= USER_HIGH && va < USER_END);
}

/* GIC-400 */
#define GICD 0x50041000u
#define GICC 0x50042000u
#define IRQ_TIMER 30
#define IRQ_UART_A (32 + 36)

/* errno */
#define EPERM 1
#define ENOENT 2
#define ESRCH 3
#define EINTR 4
#define EIO 5
#define ENXIO 6
#define E2BIG 7
#define ENOEXEC 8
#define EBADF 9
#define ECHILD 10
#define EAGAIN 11
#define ENOMEM 12
#define EACCES 13
#define EFAULT 14
#define EBUSY 16
#define EEXIST 17
#define EXDEV 18
#define ENODEV 19
#define ENOTDIR 20
#define EISDIR 21
#define EINVAL 22
#define ENFILE 23
#define EMFILE 24
#define ENOTTY 25
#define EFBIG 27
#define ENOSPC 28
#define ESPIPE 29
#define EROFS 30
#define EPIPE 32
#define ERANGE 34
#define ENAMETOOLONG 36
#define ENOSYS 38
#define ENOTEMPTY 39

/* signals */
#define NSIG 64
#define SIGHUP 1
#define SIGINT 2
#define SIGQUIT 3
#define SIGKILL 9
#define SIGSEGV 11
#define SIGPIPE 13
#define SIGALRM 14
#define SIGTERM 15
#define SIGCHLD 17
#define SIGCONT 18
#define SIGSTOP 19
#define SIGTSTP 20
#define SIGTTIN 21
#define SIGTTOU 22
#define SIGURG 23
#define SIGWINCH 28
#define SIG_DFL 0
#define SIG_IGN 1
#define SA_NODEFER 0x40000000u
#define SA_RESETHAND 0x80000000u
#define SA_RESTORER 0x04000000u
#define SIGBIT(s) (1ul << ((s) - 1))

struct ksigaction {
    u64 handler, flags, restorer, mask;
};

/* ---- lib (fw/common/lib.c and klib.c) */
int printf(const char *fmt, ...);
void *memcpy(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
int memcmp(const void *a, const void *b, size_t n);
size_t strlen(const char *s);
int strcmp(const char *a, const char *b);
int strncmp(const char *a, const char *b, size_t n);
char *strncpy0(char *d, const char *s, size_t n);
void uart_init(void);
void uart_putc(char c);
void panic(const char *msg) __attribute__((noreturn));

/* ---- mm.c */
void kinit(void);
void *kalloc(void); /* one zeroed page, or 0 */
void kfree(void *p);
u64 free_pages(void);
u64 total_pages(void);
u64 *kernel_l1_template(void);
void mmu_init(void);

/* ---- trap frame (start.S layout) */
struct trapframe {
    u64 x[31];
    u64 elr;
    u64 spsr;
    u64 sp_el0;
    u64 tpidr_el0;
    u64 pad;
};

struct fpstate {
    __uint128_t v[32];
    u64 fpcr, fpsr;
};
void fp_save(struct fpstate *f);
void fp_load(const struct fpstate *f);

struct context {
    u64 x19, x20, x21, x22, x23, x24, x25, x26, x27, x28, fp, lr, sp;
};

/* ---- files */
enum { FD_NONE, FD_CONSOLE, FD_FILE, FD_DIR, FD_PIPE, FD_NULL, FD_ZERO, FD_PROC, FD_FB };
struct inode;
struct pipe;
struct file {
    int type;
    int ref;
    int readable, writable;
    int flags; /* open flags (O_APPEND, O_NONBLOCK) */
    struct inode *ip;
    struct pipe *pipe;
    u64 off;
    char dir[PATHMAX]; /* FD_DIR: the directory's path */
    char *buf;         /* FD_PROC: the generated contents (a page) */
    u64 size;
};

/* ---- proc.c */
enum procstate { UNUSED, EMBRYO, SLEEPING, RUNNABLE, RUNNING, ZOMBIE };
struct proc {
    int pid;
    enum procstate state;
    u64 *l1; /* translation table (TTBR0) */
    u64 brk, brk_base;
    u64 mmap_next;
    char *kstack;
    struct trapframe *tf;
    struct context ctx;
    struct fpstate fp;
    struct proc *parent;
    int xstatus; /* wait status */
    void *chan;
    struct file *ofile[NOFILE];
    u64 cloexec; /* bit per fd */
    char cwd[PATHMAX];
    char name[16];
    u64 start_ticks;
    int pgid, sid;
    u64 sigpending, sigmask;
    struct ksigaction sigact[NSIG + 1]; /* by signal number */
    u64 clear_child_tid;
    u32 umask;
    int abi; /* ABI_LINUX or ABI_FREEBSD: which system call interface */
    char cmdline[256]; /* argv, NUL separated (for /proc) */
    int cmdlen;
    char exe[PATHMAX];
    int suspended;       /* in rt_sigsuspend: */
    u64 suspend_mask;    /* the mask to restore after the handler */
};

extern struct proc proc[NPROC];
struct proc *myproc(void);
void procinit(void);
void userinit(void);
void scheduler(void) __attribute__((noreturn));
void yield(void);
void sleep(void *chan);
void wakeup(void *chan);
int fork(u64 flags, u64 stack, u64 ptid, u64 tls, u64 ctid);
void exit(int status) __attribute__((noreturn));
int wait4(int pid, int *status, int options);
int send_signal(int pid, int sig);
int signal_pgrp(int pgid, int sig);
int signal_pending(struct proc *p);
void deliver_signals(struct trapframe *tf);
int sigreturn(struct trapframe *tf);

/* ---- vm (proc.c) */
u64 *uvm_pte(u64 *l1, u64 va, int alloc);
int uvm_map(u64 *l1, u64 va, u64 n);
void uvm_unmap(u64 *l1, u64 from, u64 to);
int uvm_copy(u64 *from, u64 *to);
void uvm_free(u64 *l1);
u64 *uvm_new(void);
int copyin(u64 *l1, void *dst, u64 va, u64 n);
int copyout(u64 *l1, u64 va, const void *src, u64 n);
int copyinstr(u64 *l1, char *dst, u64 va, u64 max);
void switch_uvm(struct proc *p);

/* ---- exec.c */
int exec(const char *path, char *const argv[], int argc, char *const envp[], int envc);

/* ---- trap.c */
extern volatile u64 ticks;
#define TICK_HZ 100
void trap_init(void);
void timer_init(void);
void gic_enable(int irq);

/* ---- console.c */
struct ktermios {
    u32 iflag, oflag, cflag, lflag;
    u8 line;
    u8 cc[19];
};
extern struct ktermios console_termios;
extern int console_pgrp;
void console_init(void);
void console_intr(void);
int console_read(char *dst, int n, int nonblock);
int console_write(const char *src, int n);
int console_ready(void);

/* ---- fs.c */
#define S_IFMT 0170000
#define S_IFDIR 0040000
#define S_IFREG 0100000
#define S_IFCHR 0020000
#define S_IFIFO 0010000
#define S_IFLNK 0120000
struct inode {
    char path[PATHMAX];
    u64 size;
    u8 *data;       /* archive file: in place; else pages[] */
    u8 *pages[512]; /* 2 MiB max */
    int ramfile;
    int used;
    int isdir;
    u32 mode;
    u64 ino;
    u64 mtime;
    int dev; /* DEV_*: a device node */
};
enum { DEV_NONE, DEV_CONSOLE, DEV_NULL, DEV_ZERO, DEV_FB };

/* ---- fb.c: the display */
#define FB_ADDR 0xc0000000u
#define FB_W 1280
#define FB_H 720
#define FB_SIZE ((u64)FB_W * FB_H * 4)
extern int fbcon_enabled;
void fb_init(void);
void fbcon_init(void);
void fbcon_putc(char c);
void fbcon_redraw(void);
void fbcon_text_cells(int *cols, int *rows);
long fb_ioctl(struct proc *p, u64 req, u64 arg);
long fb_rw(struct file *f, u64 uaddr, u64 n, int write);
int uvm_map_phys(u64 *l1, u64 va, u64 pa, u64 n);
void console_inject(const char *s, int n);
#define EXTRA_ARCHIVE 0xa0000000ul /* a second boot archive (--load) */
void fs_init(void);
int fs_resolve(const char *cwd, const char *path, char *out);
struct inode *fs_lookup(const char *abspath);
int fs_isdir(const char *abspath);
struct inode *fs_create(const char *abspath, int *err);
int fs_mkdir(const char *abspath);
int fs_rmdir(const char *abspath);
void fs_truncate(struct inode *ip, u64 size);
int fs_read(struct inode *ip, u64 off, char *dst, int n);
int fs_write(struct inode *ip, u64 off, const char *src, int n);
int fs_dirent(const char *dir, u64 index, char *name, int *type, u64 *ino);
int fs_unlink(const char *abspath);
int fs_rename(const char *from, const char *to);
u64 fs_dir_ino(const char *abspath);

/* ---- procfs.c */
int procfs_path(const char *abs);
int procfs_isdir(const char *abs);
int procfs_read(const char *abs, char *buf, int cap);
int procfs_dirent(const char *dir, u64 index, char *name, int *type, u64 *ino);
int procfs_readlink(const char *abs, char *buf, int cap);
void procfs_self(const char *abs, char *out);

/* ---- file.c */
struct file *filealloc(void);
struct file *filedup(struct file *f);
void fileclose(struct file *f);
long fileread(struct file *f, u64 uaddr, u64 n);
long filewrite(struct file *f, u64 uaddr, u64 n);
int pipealloc(struct file **r, struct file **w);
int file_poll(struct file *f, int events);
long file_getdents(struct file *f, u64 uaddr, u64 n);

/* ---- syscall.c */
void syscall(struct trapframe *tf);
long linux_syscall(struct trapframe *tf, u64 nr, u64 *a, int *keep);
struct kstat {
    u64 dev, ino;
    u32 mode, nlink, uid, gid;
    u64 rdev, pad1;
    s64 size;
    s32 blksize, pad2;
    s64 blocks;
    s64 atime, atime_ns, mtime, mtime_ns, ctime, ctime_ns;
    u32 unused[2];
};
int fdalloc(struct proc *p, struct file *f, int from);
struct file *getfile(struct proc *p, u64 fd);
int at_path(struct proc *p, long dirfd, u64 upath, char *abs, int allow_empty);
int stat_path(const char *abs, struct kstat *st);
int stat_file(struct file *f, struct kstat *st);
long do_poll(struct proc *p, u64 ufds, u64 n, long timeout);
long sys_pselect(struct proc *p, int n, u64 ur, u64 uw, u64 ue, long timeout);
long sys_mmap(struct proc *p, u64 addr, u64 len, int flags, long fd, u64 off);

/* ---- freebsd.c: the FreeBSD personality */
enum { ABI_LINUX, ABI_FREEBSD };
void freebsd_syscall(struct trapframe *tf);
int freebsd_signal(int linux_sig);
int linux_signal(int freebsd_sig);
#define SIGPAGE_FREEBSD (SIGPAGE + 8) /* "mov x8, #417; svc #0": FreeBSD sigreturn */
#define FREEBSD_OSRELDATE 1404000
u64 realtime_seconds(void);

static inline u64 read_cntpct(void)
{
    u64 v;
    __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(v));
    return v;
}
