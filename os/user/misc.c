/* Small programs in one file: the name it is run as picks the program
 * (the boot archive holds it under several names). */
#include "ulib.h"

static int name_is(const char *argv0, const char *name)
{
    const char *base = argv0;
    for (const char *s = argv0; *s; s++)
        if (*s == '/')
            base = s + 1;
    return strcmp(base, name) == 0;
}

int main(int argc, char **argv)
{
    if (name_is(argv[0], "uname")) {
        printf("lleix 0.1 aarch64 Tegra X1 (Nintendo Switch)\n");
    } else if (name_is(argv[0], "uptime")) {
        long t = uptime();
        printf("up %ld.%02ld s\n", t / 100, t % 100);
    } else if (name_is(argv[0], "free")) {
        long b = meminfo();
        printf("%ld KiB free (%ld pages)\n", b / 1024, b / 4096);
    } else if (name_is(argv[0], "pwd")) {
        char cwd[64];
        getcwd(cwd, sizeof(cwd));
        printf("%s\n", cwd);
    } else if (name_is(argv[0], "rm")) {
        for (int i = 1; i < argc; i++)
            if (unlink(argv[i]) < 0)
                fprintf(2, "rm: %s: no such file\n", argv[i]);
    } else if (name_is(argv[0], "sleep")) {
        if (argc < 2) {
            fprintf(2, "usage: sleep <seconds>\n");
            return 1;
        }
        sleep_ticks(atoi(argv[1]) * 100);
    } else if (name_is(argv[0], "kill")) {
        for (int i = 1; i < argc; i++)
            if (kill(atoi(argv[i])) < 0)
                fprintf(2, "kill: %s: no such process\n", argv[i]);
    } else if (name_is(argv[0], "poweroff")) {
        poweroff(POWEROFF);
    } else if (name_is(argv[0], "reboot")) {
        poweroff(REBOOT);
    } else if (name_is(argv[0], "touch")) {
        for (int i = 1; i < argc; i++) {
            int fd = open(argv[i], O_WRONLY | O_CREAT);
            if (fd < 0)
                fprintf(2, "touch: cannot create %s\n", argv[i]);
            else
                close(fd);
        }
    } else {
        fprintf(2, "%s: unknown program\n", argv[0]);
        return 1;
    }
    return 0;
}
