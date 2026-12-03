/* lleix user library: system calls and a few C library functions. */
#pragma once
#include <stdarg.h>
#include <stddef.h>
#include "../kernel/syscall.h"

void exit(int status) __attribute__((noreturn));
int fork(void);
int wait(int *status);
int exec(const char *path, char *const argv[]);
long read(int fd, void *buf, long n);
long write(int fd, const void *buf, long n);
int open(const char *path, int flags);
int close(int fd);
int getpid(void);
void *sbrk(long n);
int dup(int fd);
int pipe(int fds[2]);
int chdir(const char *path);
int getcwd(char *buf, unsigned long n);
long uptime(void);
int sleep_ticks(long ticks);
int kill(int pid);
int unlink(const char *path);
int ps(struct procinfo *buf, int max);
long meminfo(void);
int poweroff(int mode);
int stat(const char *path, struct stat *st);

/* Linux getdents64 records */
struct dirent64 {
    unsigned long ino;
    long off;
    unsigned short reclen;
    unsigned char type; /* 4 directory, 8 file, 2 device */
    char name[];
};
int getdents(int fd, void *buf, long n);
int sigaction_simple(int sig, void (*handler)(int));
int ioctl(int fd, unsigned long req, void *arg);
void *mmap(void *addr, unsigned long len, int prot, int flags, int fd, long off);
extern char **environ;

size_t strlen(const char *s);
int strcmp(const char *a, const char *b);
int strncmp(const char *a, const char *b, size_t n);
char *strcpy(char *d, const char *s);
char *strchr(const char *s, int c);
void *memcpy(void *d, const void *s, size_t n);
void *memmove(void *d, const void *s, size_t n);
void *memset(void *d, int c, size_t n);
int memcmp(const void *a, const void *b, size_t n);
int atoi(const char *s);
void *malloc(size_t n);
void free(void *p);
int printf(const char *fmt, ...);
int fprintf(int fd, const char *fmt, ...);
int vfprintf(int fd, const char *fmt, va_list ap);
int snprintf(char *buf, size_t n, const char *fmt, ...);
int puts(const char *s);
int getline_fd(int fd, char *buf, int max);
