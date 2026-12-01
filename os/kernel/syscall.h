/* lleix system call numbers (svc #0, number in x8, arguments in x0-x5,
 * result in x0; negative = error). Shared by the kernel and user space. */
#pragma once
#define SYS_exit 1
#define SYS_fork 2
#define SYS_wait 3
#define SYS_exec 4
#define SYS_read 5
#define SYS_write 6
#define SYS_open 7
#define SYS_close 8
#define SYS_getpid 9
#define SYS_sbrk 10
#define SYS_dup 11
#define SYS_pipe 12
#define SYS_chdir 13
#define SYS_getcwd 14
#define SYS_uptime 15
#define SYS_sleep 16
#define SYS_kill 17
#define SYS_unlink 18
#define SYS_ps 19
#define SYS_meminfo 20
#define SYS_poweroff 21
#define SYS_stat 22

#define O_RDONLY 0
#define O_WRONLY 1
#define O_RDWR 2
#define O_CREAT 0x40
#define O_TRUNC 0x200
#define O_APPEND 0x400

#define POWEROFF 0
#define REBOOT 1

struct procinfo {
    int pid, ppid;
    int state; /* 1 sleeping, 2 runnable, 3 running, 4 zombie */
    int pad;
    unsigned long mem; /* bytes */
    unsigned long ticks;
    char name[16];
};

struct stat {
    unsigned long size;
    int isdir;
    int pad;
};
