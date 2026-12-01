/* init: start the shell on the console, restart it when it ends, and
 * collect orphaned processes. */
#include "ulib.h"

int main(void)
{
    printf("\nWelcome to lleix! Type 'help' for the commands.\n\n");
    for (;;) {
        int pid = fork();
        if (pid < 0) {
            printf("init: fork failed\n");
            exit(1);
        }
        if (pid == 0) {
            char *argv[] = {"sh", 0};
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
