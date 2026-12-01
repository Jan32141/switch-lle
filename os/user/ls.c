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
    int fd = open(path, O_RDONLY);
    struct dirent d;
    while (read(fd, &d, sizeof(d)) == sizeof(d)) {
        if (d.isdir)
            printf("%8s  %s/\n", "<dir>", d.name);
        else
            printf("%8lu  %s\n", d.size, d.name);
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
