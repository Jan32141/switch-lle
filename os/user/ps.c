#include "ulib.h"

int main(void)
{
    static struct procinfo p[64];
    static const char *states[] = {"?", "sleep", "ready", "run", "zombie"};
    int n = ps(p, 64);
    printf("  PID  PPID STATE    MEM(K)   TIME  NAME\n");
    for (int i = 0; i < n; i++)
        printf("%5d %5d %-7s %7lu %4lu.%02lu  %s\n", p[i].pid, p[i].ppid, states[p[i].state], p[i].mem / 1024,
               p[i].ticks / 100, p[i].ticks % 100, p[i].name);
    return 0;
}
