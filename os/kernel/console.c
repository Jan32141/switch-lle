/* The console on UART-A: line editing, echo, blocking reads. */
#include "kernel.h"

#define UART_RBR 0x00
#define UART_IER 0x04
#define UART_LSR 0x14
#define BUF 256

static struct {
    char buf[BUF];
    u64 r, w, e; /* read, written (complete lines), edit */
} cons;

void console_init(void)
{
    REG32(UART_A + UART_IER) = 1; /* receive data interrupt */
    gic_enable(IRQ_UART_A);
}

void console_intr(void)
{
    while (REG32(UART_A + UART_LSR) & 1) {
        char c = (char)REG32(UART_A + UART_RBR);
        if (c == '\r')
            c = '\n';
        if (c == 0x7f || c == '\b') {
            if (cons.e != cons.w) {
                cons.e--;
                uart_putc('\b');
                uart_putc(' ');
                uart_putc('\b');
            }
            continue;
        }
        if (c == 0x15) { /* Ctrl+U: erase the line */
            while (cons.e != cons.w) {
                cons.e--;
                uart_putc('\b');
                uart_putc(' ');
                uart_putc('\b');
            }
            continue;
        }
        if (cons.e - cons.r >= BUF)
            continue;
        cons.buf[cons.e++ % BUF] = c;
        if (c != 0x04)
            uart_putc(c);
        if (c == '\n' || c == 0x04 || cons.e - cons.r == BUF) {
            cons.w = cons.e;
            wakeup(&cons);
        }
    }
}

int console_read(char *dst, int n)
{
    int got = 0;
    while (got < n) {
        while (cons.r == cons.w) {
            if (myproc()->killed)
                return -1;
            sleep(&cons);
        }
        char c = cons.buf[cons.r++ % BUF];
        if (c == 0x04) { /* Ctrl+D: end of file (if at the line start) */
            if (got > 0)
                cons.r--;
            break;
        }
        dst[got++] = c;
        if (c == '\n')
            break;
    }
    return got;
}

int console_write(const char *src, int n)
{
    for (int i = 0; i < n; i++)
        uart_putc(src[i]);
    return n;
}
