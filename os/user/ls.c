#include "ulib.h"

static void list(const char *path, int many)
{
    struct stat st;
    if (stat(path, &st) < 0) {
        fprintf(2, "ls: %s: no such file or directory\n", path);
        return;
    }
    if (!st.isdir) {
        printf("%8lu  %s\n", st.size, path);
        return;
    }
    if (many)
        printf("%s:\n", path);
    int fd = open(path, O_RDONLY | O_DIRECTORY);
    static char buf[4096];
    int n;
    while ((n = getdents(fd, buf, sizeof(buf))) > 0) {
        for (int o = 0; o < n;) {
            struct dirent64 *d = (struct dirent64 *)(buf + o);
            o += d->reclen;
            if (d->name[0] == '.' && (!d->name[1] || (d->name[1] == '.' && !d->name[2])))
                continue;
            if (d->type == 4) {
                printf("%8s  %s/\n", "<dir>", d->name);
            } else {
                char full[256];
                struct stat fs;
                snprintf(full, sizeof(full), "%s/%s", path, d->name);
                fs.size = 0;
                stat(full, &fs);
                printf("%8lu  %s\n", fs.size, d->name);
            }
        }
    }
    close(fd);
}

int main(int argc, char **argv)
{
    if (argc < 2)
        list(".", 0);
    for (int i = 1; i < argc; i++)
        list(argv[i], argc > 2);
    return 0;
}
