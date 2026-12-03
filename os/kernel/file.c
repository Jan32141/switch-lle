/* Open files: the console, memory files, directories, pipes, null / zero. */
#include "kernel.h"

#define O_NONBLOCK 0x800
#define POLLIN 1
#define POLLOUT 4
#define POLLHUP 0x10

static struct file ftable[NFILE];

struct pipe {
    char data[3072];
    u64 nread, nwrite;
    int readopen, writeopen;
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
    if (f->type == FD_PROC && f->buf) {
        kfree(f->buf);
        f->buf = 0;
    }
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
        return -ENFILE;
    }
    pi->readopen = pi->writeopen = 1;
    (*r)->type = (*w)->type = FD_PIPE;
    (*r)->pipe = (*w)->pipe = pi;
    (*r)->readable = 1;
    (*w)->writable = 1;
    return 0;
}

int file_poll(struct file *f, int events)
{
    int r = 0;
    switch (f->type) {
    case FD_CONSOLE:
        if (console_ready())
            r |= POLLIN;
        r |= POLLOUT;
        break;
    case FD_PIPE: {
        struct pipe *pi = f->pipe;
        if (f->readable && (pi->nread != pi->nwrite))
            r |= POLLIN;
        if (f->readable && !pi->writeopen)
            r |= POLLHUP;
        if (f->writable && pi->nwrite - pi->nread < sizeof(pi->data))
            r |= POLLOUT;
        if (f->writable && !pi->readopen)
            r |= POLLHUP;
        break;
    }
    default:
        r = POLLIN | POLLOUT;
    }
    return r & (events | POLLHUP);
}

static char kbuf[PAGE];

long fileread(struct file *f, u64 uaddr, u64 n)
{
    struct proc *p = myproc();
    if (!f->readable)
        return -EBADF;
    if (f->type == FD_DIR)
        return -EISDIR;
    long total = 0;
    while ((u64)total < n) {
        int m = n - total > sizeof(kbuf) ? (int)sizeof(kbuf) : (int)(n - total);
        long got = 0;
        switch (f->type) {
        case FD_CONSOLE:
            got = console_read(kbuf, m, (f->flags & O_NONBLOCK) || total > 0);
            if (got == -EAGAIN && total > 0)
                got = 0;
            break;
        case FD_NULL:
            got = 0;
            break;
        case FD_FB:
            return fb_rw(f, uaddr, n, 0);
        case FD_ZERO:
            memset(kbuf, 0, m);
            got = m;
            break;
        case FD_FILE:
            got = fs_read(f->ip, f->off, kbuf, m);
            if (got > 0)
                f->off += got;
            break;
        case FD_PROC:
            got = f->off >= f->size ? 0 : (long)(f->size - f->off < (u64)m ? f->size - f->off : (u64)m);
            memcpy(kbuf, f->buf + f->off, got);
            f->off += got;
            break;
        case FD_PIPE: {
            struct pipe *pi = f->pipe;
            while (pi->nread == pi->nwrite && pi->writeopen && total == 0) {
                if (f->flags & O_NONBLOCK)
                    return -EAGAIN;
                if (signal_pending(p))
                    return -EINTR;
                sleep(&pi->nread);
            }
            while (got < m && pi->nread != pi->nwrite)
                kbuf[got++] = pi->data[pi->nread++ % sizeof(pi->data)];
            wakeup(&pi->nwrite);
            break;
        }
        }
        if (got < 0)
            return total ? total : got;
        if (got > 0 && copyout(p->l1, uaddr + total, kbuf, got) < 0)
            return total ? total : -EFAULT;
        total += got;
        /* the console and pipes return what there is */
        if (got < m || f->type == FD_CONSOLE || f->type == FD_PIPE)
            break;
    }
    return total;
}

long filewrite(struct file *f, u64 uaddr, u64 n)
{
    struct proc *p = myproc();
    if (!f->writable)
        return -EBADF;
    if (f->type == FD_FILE && (f->flags & 0x400 /* O_APPEND */))
        f->off = f->ip->size;
    long done = 0;
    while ((u64)done < n) {
        int m = n - done > sizeof(kbuf) ? (int)sizeof(kbuf) : (int)(n - done);
        if (copyin(p->l1, kbuf, uaddr + done, m) < 0)
            return done ? done : -EFAULT;
        long r = m;
        if (f->type == FD_FB)
            return fb_rw(f, uaddr, n, 1);
        switch (f->type) {
        case FD_CONSOLE:
            r = console_write(kbuf, m);
            break;
        case FD_NULL:
        case FD_ZERO:
            break;
        case FD_FILE:
            r = fs_write(f->ip, f->off, kbuf, m);
            if (r > 0)
                f->off += r;
            break;
        case FD_PIPE: {
            struct pipe *pi = f->pipe;
            for (r = 0; r < m; r++) {
                while (pi->nwrite == pi->nread + sizeof(pi->data) || !pi->readopen) {
                    if (!pi->readopen) {
                        send_signal(p->pid, SIGPIPE);
                        return done + r ? done + r : -EPIPE;
                    }
                    if (f->flags & O_NONBLOCK)
                        return done + r ? done + r : -EAGAIN;
                    if (signal_pending(p))
                        return done + r ? done + r : -EINTR;
                    wakeup(&pi->nread);
                    sleep(&pi->nwrite);
                }
                pi->data[pi->nwrite++ % sizeof(pi->data)] = kbuf[r];
            }
            wakeup(&pi->nread);
            break;
        }
        default:
            return -EBADF;
        }
        if (r <= 0)
            return done ? done : r;
        done += r;
    }
    return done;
}

/* Linux getdents64 records for a directory. */
long file_getdents(struct file *f, u64 uaddr, u64 n)
{
    if (f->type != FD_DIR)
        return -ENOTDIR;
    struct proc *p = myproc();
    long got = 0;
    for (;;) {
        char name[64];
        int type;
        u64 ino;
        u64 idx = f->off;
        if (idx == 0 || idx == 1) {
            strncpy0(name, idx == 0 ? "." : "..", sizeof(name));
            type = 4;
            ino = fs_dir_ino(f->dir);
        } else if (procfs_path(f->dir) ? !procfs_dirent(f->dir, idx - 2, name, &type, &ino)
                                       : !fs_dirent(f->dir, idx - 2, name, &type, &ino)) {
            break;
        }
        u64 len = strlen(name);
        u64 reclen = (19 + len + 1 + 7) & ~7ul;
        if (got + reclen > n)
            break;
        u8 rec[96];
        memset(rec, 0, sizeof(rec));
        *(u64 *)(rec + 0) = ino;
        *(s64 *)(rec + 8) = (s64)idx + 1;
        *(u16 *)(rec + 16) = (u16)reclen;
        rec[18] = (u8)type;
        memcpy(rec + 19, name, len);
        if (copyout(p->l1, uaddr + got, rec, reclen) < 0)
            return -EFAULT;
        got += reclen;
        f->off++;
    }
    if (got == 0 && f->off < 2)
        return -EINVAL; /* buffer too small */
    return got;
}
