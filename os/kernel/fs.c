/*
 * A memory file system. It starts with the files of the boot archive
 * (packed by tools/mkfs.py into the kernel image, read in place) and keeps
 * new and changed files in kalloc'd pages. Directories are implied by the
 * paths of the files in them.
 */
#include "kernel.h"

#define NINODE 256

extern char initrd_start[], initrd_end[];

static struct inode inodes[NINODE];

struct archive_hdr {
    char name[56];
    u32 size;
    u32 flags;
};

void fs_init(void)
{
    char *p = initrd_start;
    int n = 0;
    while (p + sizeof(struct archive_hdr) <= initrd_end) {
        struct archive_hdr *h = (struct archive_hdr *)p;
        if (!h->name[0])
            break;
        struct inode *ip = &inodes[n++];
        ip->used = 1;
        ip->path[0] = '/';
        strncpy0(ip->path + 1, h->name, sizeof(ip->path) - 1);
        ip->size = h->size;
        ip->data = (u8 *)(p + sizeof(*h));
        if (h->flags & 1) {
            /* a link: the contents are the name of an earlier file */
            char target[64] = "/";
            memcpy(target + 1, ip->data, h->size < 62 ? h->size : 62);
            struct inode *t = fs_lookup(target);
            ip->data = t ? t->data : 0;
            ip->size = t ? t->size : 0;
        }
        p += sizeof(*h) + ((h->size + 7) & ~7u);
    }
    printf("lleix: %d files in the boot archive\n", n);
}

/* Join cwd and path and fold "." and ".." into an absolute path. */
int fs_resolve(const char *cwd, const char *path, char *out)
{
    char tmp[128];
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
            if (o > 1) {
                o--;
                while (o > 1 && out[o - 1] != '/')
                    o--;
            }
        } else {
            if (o + len + 1 >= 63)
                return -1;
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
    for (int i = 0; i < NINODE; i++)
        if (inodes[i].used && strncmp(inodes[i].path, abspath, n) == 0 && inodes[i].path[n] == '/')
            return 1;
    return 0;
}

struct inode *fs_create(const char *abspath)
{
    struct inode *ip = fs_lookup(abspath);
    if (ip)
        return ip;
    if (fs_isdir(abspath))
        return 0;
    /* The parent directory must exist. */
    char parent[64];
    strncpy0(parent, abspath, sizeof(parent));
    char *slash = parent;
    for (char *s = parent; *s; s++)
        if (*s == '/')
            slash = s;
    if (slash == parent)
        slash[1] = 0;
    else
        *slash = 0;
    if (!fs_isdir(parent))
        return 0;
    for (int i = 0; i < NINODE; i++)
        if (!inodes[i].used) {
            ip = &inodes[i];
            memset(ip, 0, sizeof(*ip));
            ip->used = 1;
            ip->ramfile = 1;
            strncpy0(ip->path, abspath, sizeof(ip->path));
            return ip;
        }
    return 0;
}

void fs_truncate(struct inode *ip)
{
    if (ip->ramfile)
        for (int i = 0; i < 256; i++)
            if (ip->pages[i]) {
                kfree(ip->pages[i]);
                ip->pages[i] = 0;
            }
    ip->ramfile = 1;
    ip->data = 0;
    ip->size = 0;
}

int fs_unlink(const char *abspath)
{
    struct inode *ip = fs_lookup(abspath);
    if (!ip)
        return -1;
    fs_truncate(ip);
    ip->used = 0;
    return 0;
}

int fs_read(struct inode *ip, u64 off, char *dst, int n)
{
    if (off >= ip->size)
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
    if (!ip->ramfile) {
        /* An archive file being changed: copy it into pages first. */
        u8 *old = ip->data;
        u64 size = ip->size;
        ip->ramfile = 1;
        ip->size = 0;
        ip->data = 0;
        if (size && fs_write(ip, 0, (const char *)old, (int)size) < 0)
            return -1;
    }
    if (off + n > 256 * PAGE)
        return -1;
    int done = 0;
    while (done < n) {
        u64 o = off + done, pg = o / PAGE, in = o % PAGE;
        if (!ip->pages[pg] && !(ip->pages[pg] = kalloc()))
            return done ? done : -1;
        int m = (int)(PAGE - in);
        if (m > n - done)
            m = n - done;
        memcpy(ip->pages[pg] + in, src + done, m);
        done += m;
    }
    if (off + n > ip->size)
        ip->size = off + n;
    return n;
}

/* The index-th entry of a directory: a file or a subdirectory. */
int fs_dirent(const char *dir, u64 index, char *name, u64 *size, int *isdir)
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
        /* Skip a subdirectory already reported for an earlier file. */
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
            *isdir = *e == '/';
            *size = *isdir ? 0 : inodes[i].size;
            return 1;
        }
    }
    return 0;
}
