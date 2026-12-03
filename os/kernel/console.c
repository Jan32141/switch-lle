/* The console on UART-A: a terminal with termios (canonical line editing
 * or raw input, echo, Ctrl+C / Ctrl+\ signals to the foreground group). */
#include "kernel.h"

#define UART_RBR 0x00
#define UART_IER 0x04
#define UART_LSR 0x14
#define BUF 1024

/* termios flags */
#define ICRNL 0x100
#define OPOST 0x1
#define ONLCR 0x4
#define ISIG 0x1
#define ICANON 0x2
#define ECHO 0x8
#define ECHOE 0x10
#define VINTR 0
#define VQUIT 1
#define VERASE 2
#define VKILL 3
#define VEOF 4
#define VMIN 6

struct ktermios console_termios = {
    .iflag = ICRNL,
    .oflag = OPOST | ONLCR,
    .cflag = 0x10b2, /* B115200 | CS8 | CREAD | HUPCL */
    .lflag = ISIG | ICANON | ECHO | ECHOE | 0x20 | 0x200 | 0x800 | 0x8000,
    .cc = {3, 0x1c, 0x7f, 0x15, 4, 0, 1, 0, 0x11, 0x13, 0x1a, 0, 0x12, 0x0f, 0x17, 0x16},
};
int console_pgrp;

static struct {
    char buf[BUF];
    u64 r, w, e; /* read, available, edit */
} cons;

static void raw_putc(char c)
{
    while (!(REG32(UART_A + UART_LSR) & 0x20))
        ;
    REG32(UART_A) = (u8)c;
}

static void out(char c)
{
    if (c == '\n' && (console_termios.oflag & (OPOST | ONLCR)) == (OPOST | ONLCR)) {
        raw_putc('\r');
        fbcon_putc('\r');
    }
    raw_putc(c);
    fbcon_putc(c);
}

static void echo(char c)
{
    if (!(console_termios.lflag & ECHO))
        return;
    if ((u8)c < 0x20 && c != '\n' && c != '\t') {
        out('^');
        out(c + '@');
    } else {
        out(c);
    }
}

void console_init(void)
{
    REG32(UART_A + UART_IER) = 1; /* receive data interrupt */
    gic_enable(IRQ_UART_A);
}

static void erase_one(void)
{
    cons.e--;
    if (console_termios.lflag & ECHO) {
        out('\b');
        out(' ');
        out('\b');
    }
}

void console_intr(void)
{
    struct ktermios *t = &console_termios;
    while (REG32(UART_A + UART_LSR) & 1) {
        char c = (char)REG32(UART_A + UART_RBR);
        if (c == '\r' && (t->iflag & ICRNL))
            c = '\n';
        if ((t->lflag & ISIG) && (c == t->cc[VINTR] || c == t->cc[VQUIT])) {
            echo(c);
            out('\n');
            cons.e = cons.w; /* drop the line being typed */
            if (console_pgrp)
                signal_pgrp(console_pgrp, c == t->cc[VINTR] ? SIGINT : SIGQUIT);
            wakeup(&cons);
            continue;
        }
        if (t->lflag & ICANON) {
            if (c == t->cc[VERASE] || c == '\b') {
                if (cons.e != cons.w)
                    erase_one();
                continue;
            }
            if (c == t->cc[VKILL]) {
                while (cons.e != cons.w)
                    erase_one();
                continue;
            }
        }
        if (cons.e - cons.r >= BUF)
            continue;
        cons.buf[cons.e++ % BUF] = c;
        if (!((t->lflag & ICANON) && c == t->cc[VEOF]))
            echo(c);
        if (!(t->lflag & ICANON) || c == '\n' || c == t->cc[VEOF] || cons.e - cons.r == BUF) {
            cons.w = cons.e;
            wakeup(&cons);
        }
    }
}

/* Bytes the terminal itself answers with (a cursor position report). */
void console_inject(const char *s, int n)
{
    for (int i = 0; i < n && cons.e - cons.r < BUF; i++)
        cons.buf[cons.e++ % BUF] = s[i];
    cons.w = cons.e;
    wakeup(&cons);
}

int console_ready(void)
{
    return cons.r != cons.w;
}

int console_read(char *dst, int n, int nonblock)
{
    struct ktermios *t = &console_termios;
    struct proc *p = myproc();
    int got = 0;
    while (got < n) {
        while (cons.r == cons.w) {
            if (got > 0 && !(t->lflag & ICANON))
                return got;
            if (nonblock || (!(t->lflag & ICANON) && t->cc[VMIN] == 0))
                return got ? got : -EAGAIN;
            if (signal_pending(p))
                return got ? got : -EINTR;
            sleep(&cons);
        }
        char c = cons.buf[cons.r++ % BUF];
        if ((t->lflag & ICANON) && c == t->cc[VEOF]) {
            if (got > 0)
                cons.r--; /* end the read here; the next one sees end of file */
            break;
        }
        dst[got++] = c;
        if ((t->lflag & ICANON) && c == '\n')
            break;
    }
    return got;
}

int console_write(const char *src, int n)
{
    for (int i = 0; i < n; i++)
        out(src[i]);
    return n;
}
