/* String helpers the shared lib.c lacks. */
#include "kernel.h"

int strcmp(const char *a, const char *b)
{
    while (*a && *a == *b)
        a++, b++;
    return (u8)*a - (u8)*b;
}

int strncmp(const char *a, const char *b, size_t n)
{
    for (; n; n--, a++, b++) {
        if (*a != *b)
            return (u8)*a - (u8)*b;
        if (!*a)
            return 0;
    }
    return 0;
}

/* Copy at most n-1 characters and always terminate. */
char *strncpy0(char *d, const char *s, size_t n)
{
    size_t i = 0;
    for (; i + 1 < n && s[i]; i++)
        d[i] = s[i];
    if (n)
        d[i] = 0;
    return d;
}

void panic(const char *msg)
{
    __asm__ volatile("msr daifset, #0xf");
    printf("\nlleix: panic: %s\n", msg);
    for (;;)
        __asm__ volatile("wfi");
}
