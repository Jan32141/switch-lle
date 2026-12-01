/* Open files: the console, memory files, directories and pipes. */
#include "kernel.h"

static struct file ftable[NFILE];

struct pipe {
    char data[2048];
    u64 nread, nwrite;
    int readopen, writeopen;
};

struct dirent {
    char name[56];
    u64 size;
    u32 isdir;
    u32 pad;
};

struct file *filealloc(void)
{
    for (int i = 0; i < NFILE; i++)
        if (ftable[i].ref == 0) {
            memset(&ftable[i], 0, sizeof(ftable[i]));
            ftable[i].ref = 1;
            return &ftable[i];
        }
    return 0;
}

struct file *filedup(struct file *f)
{
    f->ref++;
    return f;
}

void fileclose(struct file *f)
{
    if (--f->ref > 0)
        return;
    if (f->type == FD_PIPE) {
        struct pipe *pi = f->pipe;
        if (f->writable) {
            pi->writeopen = 0;
            wakeup(&pi->nread);
        } else {
            pi->readopen = 0;
            wakeup(&pi->nwrite);
        }
        if (!pi->readopen && !pi->writeopen)
            kfree(pi);
    }
    f->type = FD_NONE;
}

int pipealloc(struct file **r, struct file **w)
{
    struct pipe *pi = kalloc();
    *r = filealloc();
    *w = *r ? filealloc() : 0;
    if (!pi || !*r || !*w) {
        if (pi)
            kfree(pi);
        if (*r)
            (*r)->ref = 0;
        if (*w)
            (*w)->ref = 0;
        return -1;
    }
    pi->readopen = pi->writeopen = 1;
    (*r)->type = (*w)->type = FD_PIPE;
    (*r)->pipe = (*w)->pipe = pi;
    (*r)->readable = 1;
    (*w)->writable = 1;
    return 0;
}

static char kbuf[1024];

int fileread(struct file *f, u64 uaddr, int n)
{
    struct proc *p = myproc();
    if (!f->readable)
        return -1;
    if (n > (int)sizeof(kbuf))
        n = sizeof(kbuf);
    int got = -1;
    switch (f->type) {
    case FD_CONSOLE:
        got = console_read(kbuf, n);
        break;
    case FD_FILE:
        got = fs_read(f->ip, f->off, kbuf, n);
        if (got > 0)
            f->off += got;
        break;
    case FD_DIR: {
        struct dirent d;
        got = 0;
        while (got + (int)sizeof(d) <= n) {
            int isdir;
            memset(&d, 0, sizeof(d));
            if (!fs_dirent(f->dir, f->off, d.name, &d.size, &isdir))
                break;
            d.isdir = isdir;
            memcpy(kbuf + got, &d, sizeof(d));
            got += sizeof(d);
            f->off++;
        }
        break;
    }
    case FD_PIPE: {
        struct pipe *pi = f->pipe;
        while (pi->nread == pi->nwrite && pi->writeopen) {
            if (p->killed)
                return -1;
            sleep(&pi->nread);
        }
        got = 0;
        while (got < n && pi->nread != pi->nwrite)
            kbuf[got++] = pi->data[pi->nread++ % sizeof(pi->data)];
        wakeup(&pi->nwrite);
        break;
    }
    }
    if (got > 0 && copyout(p, uaddr, kbuf, got) < 0)
        return -1;
    return got;
}

int filewrite(struct file *f, u64 uaddr, int n)
{
    struct proc *p = myproc();
    if (!f->writable)
        return -1;
    int done = 0;
    while (done < n) {
        int m = n - done;
        if (m > (int)sizeof(kbuf))
            m = sizeof(kbuf);
        if (copyin(p, kbuf, uaddr + done, m) < 0)
            return -1;
        int r = -1;
        switch (f->type) {
        case FD_CONSOLE:
            r = console_write(kbuf, m);
            break;
        case FD_FILE:
            r = fs_write(f->ip, f->off, kbuf, m);
            if (r > 0)
                f->off += r;
            break;
        case FD_PIPE: {
            struct pipe *pi = f->pipe;
            for (r = 0; r < m; r++) {
                while (pi->nwrite == pi->nread + sizeof(pi->data)) {
                    if (!pi->readopen || p->killed)
                        return done + r ? done + r : -1;
                    wakeup(&pi->nread);
                    sleep(&pi->nwrite);
                }
                pi->data[pi->nwrite++ % sizeof(pi->data)] = kbuf[r];
            }
            wakeup(&pi->nread);
            if (!pi->readopen)
                return -1;
            break;
        }
        }
        if (r <= 0)
            return done ? done : -1;
        done += r;
    }
    return done;
}
