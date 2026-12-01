/* What lleix's own user programs need beyond the Linux interface. */
#pragma once
#define SYS_lleix_procs 1000

#define O_RDONLY 0
#define O_WRONLY 1
#define O_RDWR 2
#define O_CREAT 0x40
#define O_EXCL 0x80
#define O_TRUNC 0x200
#define O_APPEND 0x400
#define O_DIRECTORY 0x4000
#define O_CLOEXEC 0x80000

#define POWEROFF 0
#define REBOOT 1

struct procinfo {
    int pid, ppid;
    int state; /* 1 sleeping, 2 runnable, 3 running, 4 zombie */
    int pgid;
    unsigned long mem; /* bytes */
    unsigned long ticks;
    char name[16];
};

struct stat {
    unsigned long size;
    int isdir;
    int pad;
};
