/*
 * A memory file system. It starts with the files of the boot archives
 * (tools/mkfs.py: one packed into the kernel, optionally a second one
 * placed in DRAM at EXTRA_ARCHIVE), read in place; new and changed files
 * live in kalloc'd pages. Directories are explicit entries or implied by
 * the paths of the files in them.
 */
#include "kernel.h"

#define NINODE 512

extern char initrd_start[], initrd_end[];

static struct inode inodes[NINODE];
static u64 next_ino = 2;

struct archive_hdr {
    char name[56];
    u32 size;
    u32 flags; /* 1: link (contents = target name), 2: directory */
};

static struct inode *new_inode(const char *path)
{
    for (int i = 0; i < NINODE; i++)
        if (!inodes[i].used) {
            struct inode *ip = &inodes[i];
            memset(ip, 0, sizeof(*ip));
            ip->used = 1;
            ip->ino = next_ino++;
            ip->mtime = realtime_seconds();
            strncpy0(ip->path, path, sizeof(ip->path));
            return ip;
        }
    return 0;
}

static int load_archive(char *p, char *end)
{
    int n = 0;
    if (end - p >= 8 && memcmp(p, "LLXFS001", 8) == 0)
        p += 8;
    while (p + sizeof(struct archive_hdr) <= end) {
        struct archive_hdr *h = (struct archive_hdr *)p;
        if (!h->name[0])
            break;
        char path[PATHMAX] = "/";
        strncpy0(path + 1, h->name, sizeof(path) - 1);
        u8 *data = (u8 *)(p + sizeof(*h));
        p += sizeof(*h) + ((h->size + 7) & ~7u);
        if (fs_lookup(path))
            continue;
        struct inode *ip = new_inode(path);
        if (!ip)
            break;
        n++;
        if (h->flags & 2) {
            ip->isdir = 1;
            ip->mode = S_IFDIR | 0755;
            continue;
        }
        ip->mode = S_IFREG | 0755;
        ip->size = h->size;
        ip->data = data;
        if (h->flags & 1) {
            char target[PATHMAX] = "/";
            memcpy(target + 1, data, h->size < PATHMAX - 2 ? h->size : PATHMAX - 2);
            struct inode *t = fs_lookup(target);
            ip->data = t ? t->data : 0;
            ip->size = t ? t->size : 0;
        }
    }
    return n;
}

void fs_init(void)
{
    /* the second archive first, so its files win */
    char *extra = (char *)EXTRA_ARCHIVE;
    int n = 0;
    if (memcmp(extra, "LLXFS001", 8) == 0) {
        n = load_archive(extra, extra + (512ul << 20));
        printf("lleix: %d files in the archive at %lx\n", n, EXTRA_ARCHIVE);
    }
    n = load_archive(initrd_start, initrd_end);
    printf("lleix: %d files in the boot archive\n", n);
    struct inode *procdir = new_inode("/proc");
    procdir->isdir = 1;
    procdir->mode = S_IFDIR | 0555;
    static const struct {
        const char *path;
        int dev;
    } devs[] = {{"/dev/console", DEV_CONSOLE}, {"/dev/tty", DEV_CONSOLE}, {"/dev/null", DEV_NULL}, {"/dev/zero", DEV_ZERO}, {"/dev/fb0", DEV_FB}};
    for (unsigned i = 0; i < sizeof(devs) / sizeof(devs[0]); i++) {
        struct inode *ip = new_inode(devs[i].path);
        ip->dev = devs[i].dev;
        ip->mode = S_IFCHR | 0666;
    }
}

/* Join cwd and path and fold "." and ".." into an absolute path. */
int fs_resolve(const char *cwd, const char *path, char *out)
{
    char tmp[2 * PATHMAX];
    u64 n = 0;
    if (path[0] != '/') {
        for (const char *s = cwd; *s && n < sizeof(tmp) - 1; s++)
            tmp[n++] = *s;
        if (n < sizeof(tmp) - 1)
            tmp[n++] = '/';
    }
    for (const char *s = path; *s && n < sizeof(tmp) - 1; s++)
        tmp[n++] = *s;
    tmp[n] = 0;
    u64 o = 0;
    out[o++] = '/';
    const char *s = tmp;
    while (*s) {
        while (*s == '/')
            s++;
        const char *e = s;
        while (*e && *e != '/')
            e++;
        u64 len = e - s;
        if (len == 0)
            break;
        if (len == 1 && s[0] == '.') {
        } else if (len == 2 && s[0] == '.' && s[1] == '.') {
            /* drop the last component and its slash */
            while (o > 1 && out[o - 1] != '/')
                o--;
            if (o > 1)
                o--;
        } else {
            if (o + len + 2 >= PATHMAX)
                return -ENAMETOOLONG;
            if (o > 1)
                out[o++] = '/';
            memcpy(out + o, s, len);
            o += len;
        }
        s = e;
    }
    if (o > 1 && out[o - 1] == '/')
        o--;
    out[o] = 0;
    return 0;
}

struct inode *fs_lookup(const char *abspath)
{
    for (int i = 0; i < NINODE; i++)
        if (inodes[i].used && strcmp(inodes[i].path, abspath) == 0)
            return &inodes[i];
    return 0;
}

int fs_isdir(const char *abspath)
{
    if (strcmp(abspath, "/") == 0)
        return 1;
    u64 n = strlen(abspath);
    for (int i = 0; i < NINODE; i++) {
        if (!inodes[i].used)
            continue;
        if (inodes[i].isdir && strcmp(inodes[i].path, abspath) == 0)
            return 1;
        if (strncmp(inodes[i].path, abspath, n) == 0 && inodes[i].path[n] == '/')
            return 1;
    }
    return 0;
}

/* A number for a directory (implied ones get one from their path). */
u64 fs_dir_ino(const char *abspath)
{
    struct inode *ip = fs_lookup(abspath);
    if (ip)
        return ip->ino;
    u64 h = 1469598103934665603ul;
    for (const char *s = abspath; *s; s++)
        h = (h ^ (u8)*s) * 1099511628211ul;
    return (h | (1ul << 40)) & 0xffffffffffful;
}

static int parent_exists(const char *abspath)
{
    char parent[PATHMAX];
    strncpy0(parent, abspath, sizeof(parent));
    char *slash = parent;
    for (char *s = parent; *s; s++)
        if (*s == '/')
            slash = s;
    if (slash == parent)
        slash[1] = 0;
    else
        *slash = 0;
    return fs_isdir(parent);
}

struct inode *fs_create(const char *abspath, int *err)
{
    struct inode *ip = fs_lookup(abspath);
    if (ip) {
        *err = ip->isdir ? -EISDIR : 0;
        return ip->isdir ? 0 : ip;
    }
    if (fs_isdir(abspath)) {
        *err = -EISDIR;
        return 0;
    }
    if (!parent_exists(abspath)) {
        *err = -ENOENT;
        return 0;
    }
    ip = new_inode(abspath);
    if (!ip) {
        *err = -ENOSPC;
        return 0;
    }
    ip->ramfile = 1;
    ip->mode = S_IFREG | 0644;
    *err = 0;
    return ip;
}

int fs_mkdir(const char *abspath)
{
    if (fs_lookup(abspath) || fs_isdir(abspath))
        return -EEXIST;
    if (!parent_exists(abspath))
        return -ENOENT;
    struct inode *ip = new_inode(abspath);
    if (!ip)
        return -ENOSPC;
    ip->isdir = 1;
    ip->mode = S_IFDIR | 0755;
    return 0;
}

int fs_rmdir(const char *abspath)
{
    if (!fs_isdir(abspath))
        return -ENOTDIR;
    if (strcmp(abspath, "/") == 0)
        return -EBUSY;
    char name[64];
    int type;
    u64 ino;
    if (fs_dirent(abspath, 0, name, &type, &ino))
        return -ENOTEMPTY;
    struct inode *ip = fs_lookup(abspath);
    if (ip)
        ip->used = 0;
    return 0;
}

void fs_truncate(struct inode *ip, u64 size)
{
    if (!ip->ramfile) {
        /* an archive file: take a copy first if any of it is kept */
        u8 *old = ip->data;
        u64 keep = size < ip->size ? size : ip->size;
        ip->ramfile = 1;
        ip->size = 0;
        ip->data = 0;
        if (keep)
            fs_write(ip, 0, (const char *)old, (int)keep);
    }
    for (u64 pg = (size + PAGE - 1) / PAGE; pg < 512; pg++)
        if (ip->pages[pg]) {
            kfree(ip->pages[pg]);
            ip->pages[pg] = 0;
        }
    if (size % PAGE && ip->pages[size / PAGE])
        memset(ip->pages[size / PAGE] + size % PAGE, 0, PAGE - size % PAGE);
    ip->size = size;
    ip->mtime = realtime_seconds();
}

int fs_unlink(const char *abspath)
{
    struct inode *ip = fs_lookup(abspath);
    if (!ip)
        return -ENOENT;
    if (ip->isdir)
        return -EISDIR;
    if (ip->ramfile)
        fs_truncate(ip, 0);
    ip->used = 0;
    return 0;
}

int fs_rename(const char *from, const char *to)
{
    struct inode *ip = fs_lookup(from);
    if (!ip) {
        if (fs_isdir(from))
            return -EXDEV; /* implied directories cannot be renamed */
        return -ENOENT;
    }
    if (!parent_exists(to))
        return -ENOENT;
    struct inode *old = fs_lookup(to);
    if (old && old != ip) {
        if (old->isdir != ip->isdir)
            return ip->isdir ? -ENOTDIR : -EISDIR;
        fs_unlink(to);
    }
    u64 n = strlen(from);
    if (ip->isdir) {
        /* move everything below it */
        for (int i = 0; i < NINODE; i++) {
            struct inode *c = &inodes[i];
            if (c->used && strncmp(c->path, from, n) == 0 && c->path[n] == '/') {
                char np[PATHMAX];
                u64 tn = strlen(to);
                if (tn + strlen(c->path + n) >= PATHMAX)
                    return -ENAMETOOLONG;
                memcpy(np, to, tn);
                strncpy0(np + tn, c->path + n, PATHMAX - tn);
                memcpy(c->path, np, PATHMAX);
            }
        }
    }
    strncpy0(ip->path, to, sizeof(ip->path));
    return 0;
}

int fs_read(struct inode *ip, u64 off, char *dst, int n)
{
    if (off >= ip->size || n <= 0)
        return 0;
    if (off + n > ip->size)
        n = (int)(ip->size - off);
    if (!ip->ramfile) {
        memcpy(dst, ip->data + off, n);
        return n;
    }
    int done = 0;
    while (done < n) {
        u64 o = off + done, pg = o / PAGE, in = o % PAGE;
        int m = (int)(PAGE - in);
        if (m > n - done)
            m = n - done;
        if (ip->pages[pg])
            memcpy(dst + done, ip->pages[pg] + in, m);
        else
            memset(dst + done, 0, m);
        done += m;
    }
    return n;
}

int fs_write(struct inode *ip, u64 off, const char *src, int n)
{
    if (!ip->ramfile)
        fs_truncate(ip, ip->size);
    if (off + n > 512 * PAGE)
        return -EFBIG;
    int done = 0;
    while (done < n) {
        u64 o = off + done, pg = o / PAGE, in = o % PAGE;
        if (!ip->pages[pg] && !(ip->pages[pg] = kalloc()))
            return done ? done : -ENOSPC;
        int m = (int)(PAGE - in);
        if (m > n - done)
            m = n - done;
        memcpy(ip->pages[pg] + in, src + done, m);
        done += m;
    }
    if (off + n > ip->size)
        ip->size = off + n;
    ip->mtime = realtime_seconds();
    return n;
}

/* The index-th entry of a directory. type: 4 directory, 8 file, 2 device. */
int fs_dirent(const char *dir, u64 index, char *name, int *type, u64 *ino)
{
    u64 dn = strlen(dir);
    if (dn == 1)
        dn = 0; /* "/" */
    u64 found = 0;
    for (int i = 0; i < NINODE; i++) {
        if (!inodes[i].used)
            continue;
        const char *p = inodes[i].path;
        if (strncmp(p, dir, dn) != 0 || p[dn] != '/')
            continue;
        const char *c = p + dn + 1, *e = c;
        while (*e && *e != '/')
            e++;
        u64 len = e - c;
        if (len == 0 || len > 63)
            continue;
        /* the same child for an earlier entry? */
        int dup = 0;
        for (int j = 0; j < i && !dup; j++) {
            const char *q = inodes[j].path;
            if (inodes[j].used && strncmp(q, dir, dn) == 0 && q[dn] == '/' && strncmp(q + dn + 1, c, len) == 0 &&
                (q[dn + 1 + len] == '/' || q[dn + 1 + len] == 0))
                dup = 1;
        }
        if (dup)
            continue;
        if (found++ == index) {
            memcpy(name, c, len);
            name[len] = 0;
            int sub = *e == '/' || inodes[i].isdir;
            *type = sub ? 4 : inodes[i].dev ? 2 : 8;
            if (*e == '/') {
                char child[PATHMAX];
                memcpy(child, p, dn + 1 + len);
                child[dn + 1 + len] = 0;
                *ino = fs_dir_ino(child);
            } else {
                *ino = inodes[i].ino;
            }
            return 1;
        }
    }
    return 0;
}
