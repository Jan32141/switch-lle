/* init: start the shell on the console, restart it when it ends, and
 * collect orphaned processes. */
#include "ulib.h"

/* BusyBox's halt / poweroff / reboot ask init with a signal. */
static void on_poweroff(int sig)
{
    (void)sig;
    poweroff(POWEROFF);
}

static void on_reboot(int sig)
{
    (void)sig;
    poweroff(REBOOT);
}

int main(void)
{
    sigaction_simple(10 /* SIGUSR1: halt */, on_poweroff);
    sigaction_simple(12 /* SIGUSR2: poweroff */, on_poweroff);
    sigaction_simple(15 /* SIGTERM: reboot */, on_reboot);
    int fd = open("/etc/motd", O_RDONLY);
    if (fd >= 0) {
        char buf[512];
        long n;
        printf("\n");
        while ((n = read(fd, buf, sizeof(buf))) > 0)
            write(1, buf, n);
        close(fd);
    }
    printf("\nWelcome to lleix! Type 'help' for the commands.\n\n");
    for (;;) {
        int pid = fork();
        if (pid < 0) {
            printf("init: fork failed\n");
            exit(1);
        }
        if (pid == 0) {
            char *argv[] = {"-sh", 0}; /* a login shell: it reads /etc/profile */
            exec("/bin/sh", argv);
            printf("init: cannot run /bin/sh\n");
            exit(1);
        }
        int w;
        while ((w = wait(0)) >= 0 && w != pid)
            ;
        printf("init: shell ended, starting a new one\n");
    }
}
