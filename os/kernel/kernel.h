/* lleix: a small Unix-like kernel for the Tegra X1 (Nintendo Switch). */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "../../fw/common/regs.h"

typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;

#define PAGE 4096ul
#define NPROC 64
#define NOFILE 16
#define NFILE 128
#define KSTACK (4 * PAGE)

/* User address space: one 1 GiB region (TTBR0 level 1 entry 4). */
#define USER_BASE 0x100000000ul
#define USER_TOP 0x140000000ul
#define USER_STACK_PAGES 16

/* GIC-400 */
#define GICD 0x50041000u
#define GICC 0x50042000u
#define IRQ_TIMER 30      /* EL1 physical timer (PPI) */
#define IRQ_UART_A (32 + 36)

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
void *kalloc(void);          /* one zeroed page, or 0 */
void kfree(void *p);
u64 free_pages(void);
u64 *kernel_l1_template(void);
void mmu_init(void);

/* ---- trap frame (start.S layout) */
struct trapframe {
    u64 x[31];
    u64 elr;
    u64 spsr;
    u64 sp_el0;
};

struct context {
    u64 x19, x20, x21, x22, x23, x24, x25, x26, x27, x28, fp, lr, sp;
};

/* ---- files */
enum { FD_NONE, FD_CONSOLE, FD_FILE, FD_DIR, FD_PIPE };
struct inode;
struct pipe;
struct file {
    int type;
    int ref;
    int readable, writable;
    struct inode *ip;
    struct pipe *pipe;
    u64 off;
    char dir[64];          /* FD_DIR: the directory's path */
};

/* ---- proc.c */
enum procstate { UNUSED, EMBRYO, SLEEPING, RUNNABLE, RUNNING, ZOMBIE };
struct proc {
    int pid;
    enum procstate state;
    u64 *l1;                /* translation table (TTBR0) */
    u64 *l2;                /* the user region's level 2 table */
    u64 brk;                /* end of the heap */
    char *kstack;
    struct trapframe *tf;
    struct context ctx;
    struct proc *parent;
    int xstatus;
    void *chan;
    struct file *ofile[NOFILE];
    char cwd[64];
    char name[16];
    u64 start_ticks;
    int killed;
};

extern struct proc proc[NPROC];
struct proc *myproc(void);
void procinit(void);
void userinit(void);
void scheduler(void) __attribute__((noreturn));
void yield(void);
void sleep(void *chan);
void wakeup(void *chan);
int fork(void);
void exit(int status) __attribute__((noreturn));
int wait(int *status);
int growproc(long n);
int kill(int pid);

/* ---- vm (proc.c) */
int uvm_map(struct proc *p, u64 va, u64 n, int zero);
int uvm_copy(struct proc *from, struct proc *to);
void uvm_free(struct proc *p);
u64 *uvm_pte(struct proc *p, u64 va, int alloc);
int copyin(struct proc *p, void *dst, u64 va, u64 n);
int copyout(struct proc *p, u64 va, const void *src, u64 n);
int copyinstr(struct proc *p, char *dst, u64 va, u64 max);
void switch_uvm(struct proc *p);

/* ---- exec.c */
int exec(const char *path, char *const argv[], int argc);

/* ---- trap.c */
extern volatile u64 ticks;
void trap_init(void);
void timer_init(void);
void gic_enable(int irq);

/* ---- console.c */
void console_init(void);
void console_intr(void);
int console_read(char *dst, int n);
int console_write(const char *src, int n);

/* ---- fs.c */
struct inode {
    char path[64];
    u64 size;
    u8 *data;               /* initrd file: in place; created: kalloc'd pages */
    u8 *pages[256];         /* created / rewritten files (1 MiB max) */
    int ramfile;            /* 1: contents in pages[] */
    int used;
};
void fs_init(void);
int fs_resolve(const char *cwd, const char *path, char *out);
struct inode *fs_lookup(const char *abspath);
int fs_isdir(const char *abspath);
struct inode *fs_create(const char *abspath);
void fs_truncate(struct inode *ip);
int fs_read(struct inode *ip, u64 off, char *dst, int n);
int fs_write(struct inode *ip, u64 off, const char *src, int n);
int fs_dirent(const char *dir, u64 index, char *name, u64 *size, int *isdir);
int fs_unlink(const char *abspath);

/* ---- file.c */
struct file *filealloc(void);
struct file *filedup(struct file *f);
void fileclose(struct file *f);
int fileread(struct file *f, u64 uaddr, int n);
int filewrite(struct file *f, u64 uaddr, int n);
int pipealloc(struct file **r, struct file **w);

/* ---- syscall.c */
void syscall(struct trapframe *tf);

static inline u64 read_cntpct(void)
{
    u64 v;
    __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(v));
    return v;
}
