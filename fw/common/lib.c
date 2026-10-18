/* Tiny freestanding support library: UART console, printf, mem*, delays. */
#include <stdarg.h>
#include "regs.h"

void uart_init(void)
{
    REG32(UART_A + 0x0c) = 0x80;  /* LCR: DLAB */
    REG32(UART_A + 0x00) = 0x11;  /* DLL: 115200 from a 408 MHz/16 clock */
    REG32(UART_A + 0x04) = 0x00;  /* DLH */
    REG32(UART_A + 0x0c) = 0x03;  /* LCR: 8N1 */
    REG32(UART_A + 0x08) = 0x07;  /* FCR: enable + reset FIFOs */
}

void uart_putc(char c)
{
    if (c == '\n')
        uart_putc('\r');
    while (!(REG32(UART_A + 0x14) & 0x20)) /* LSR.THRE */
        ;
    REG32(UART_A) = (uint8_t)c;
}

void uart_puts(const char *s)
{
    while (*s)
        uart_putc(*s++);
}

/* 64-by-32 division without libgcc helpers (the ARMv4T build has none). */
static unsigned long long divmod(unsigned long long v, unsigned base, unsigned *rem)
{
    unsigned long long q = 0;
    unsigned long long r = 0;
    for (int i = 63; i >= 0; i--) {
        r = (r << 1) | ((v >> i) & 1);
        if (r >= base) {
            r -= base;
            q |= 1ull << i;
        }
    }
    *rem = (unsigned)r;
    return q;
}

static void put_num(unsigned long long v, unsigned base, int width, char pad, int neg)
{
    char buf[24];
    int n = 0;
    do {
        unsigned d;
        v = divmod(v, base, &d);
        buf[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
    } while (v);
    if (neg)
        buf[n++] = '-';
    while (n < width)
        buf[n++] = pad;
    while (n)
        uart_putc(buf[--n]);
}

int printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    for (; *fmt; fmt++) {
        if (*fmt != '%') {
            uart_putc(*fmt);
            continue;
        }
        fmt++;
        char pad = ' ';
        int width = 0, lng = 0;
        if (*fmt == '0') {
            pad = '0';
            fmt++;
        }
        while (*fmt >= '0' && *fmt <= '9')
            width = width * 10 + (*fmt++ - '0');
        while (*fmt == 'l') {
            lng++;
            fmt++;
        }
        switch (*fmt) {
        case 'd': {
            long long v = lng ? va_arg(ap, long long) : va_arg(ap, int);
            put_num(v < 0 ? -v : v, 10, width, pad, v < 0);
            break;
        }
        case 'u':
            put_num(lng ? va_arg(ap, unsigned long long) : va_arg(ap, unsigned), 10, width, pad, 0);
            break;
        case 'x':
            put_num(lng ? va_arg(ap, unsigned long long) : va_arg(ap, unsigned), 16, width, pad, 0);
            break;
        case 'p':
            put_num((uintptr_t)va_arg(ap, void *), 16, width, pad, 0);
            break;
        case 's':
            uart_puts(va_arg(ap, const char *));
            break;
        case 'c':
            uart_putc((char)va_arg(ap, int));
            break;
        default:
            uart_putc(*fmt);
        }
    }
    va_end(ap);
    return 0;
}

void *memcpy(void *d, const void *s, size_t n)
{
    uint8_t *dp = d;
    const uint8_t *sp = s;
    while (n--)
        *dp++ = *sp++;
    return d;
}

void *memset(void *d, int c, size_t n)
{
    uint8_t *dp = d;
    while (n--)
        *dp++ = (uint8_t)c;
    return d;
}

int memcmp(const void *a, const void *b, size_t n)
{
    const uint8_t *x = a, *y = b;
    for (; n; n--, x++, y++)
        if (*x != *y)
            return *x - *y;
    return 0;
}

size_t strlen(const char *s)
{
    size_t n = 0;
    while (s[n])
        n++;
    return n;
}

uint32_t get_tmr_us(void)
{
    return REG32(TIMERUS);
}

void usleep(uint32_t us)
{
    uint32_t start = get_tmr_us();
    while (get_tmr_us() - start < us)
        ;
}
