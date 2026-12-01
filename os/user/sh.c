/* sh: the lleix shell. Pipelines (a | b), redirection (< > >>), quotes,
 * background jobs (&) and the built-ins cd, exit and help. */
#include "ulib.h"

#define MAXARGS 32
#define MAXCMDS 8

struct cmd {
    char *argv[MAXARGS + 1];
    int argc;
    char *in, *out;
    int append;
};

static char line[512];
static char words[1024];

static void help(void)
{
    printf("Built in: cd <dir>, exit, help\n"
           "Programs in /bin: ");
    int fd = open("/bin", O_RDONLY | O_DIRECTORY);
    static char buf[4096];
    int n;
    while (fd >= 0 && (n = getdents(fd, buf, sizeof(buf))) > 0)
        for (int o = 0; o < n;) {
            struct dirent64 *d = (struct dirent64 *)(buf + o);
            o += d->reclen;
            if (d->name[0] != '.')
                printf("%s ", d->name);
        }
    if (fd >= 0)
        close(fd);
    printf("\nPipes (ls | wc), redirection (echo hi > /tmp/f, cat < f, >> appends),\n"
           "background jobs (sleep 3 &). Ctrl+D ends input; 'poweroff' or 'reboot'.\n");
}

/* Split a line into commands; 0 commands on a syntax error. */
static int parse(char *s, struct cmd *cmds, int *bg)
{
    int n = 0;
    char *w = words;
    struct cmd *c = &cmds[0];
    memset(cmds, 0, sizeof(struct cmd) * MAXCMDS);
    *bg = 0;
    char **target = 0;
    for (;;) {
        while (*s == ' ' || *s == '\t')
            s++;
        if (!*s)
            break;
        if (*s == '|') {
            if (!c->argc || ++n >= MAXCMDS)
                return 0;
            c = &cmds[n];
            s++;
            continue;
        }
        if (*s == '&') {
            *bg = 1;
            s++;
            continue;
        }
        if (*s == '<' || *s == '>') {
            if (*s == '>' && s[1] == '>') {
                c->append = 1;
                s++;
            }
            target = *s == '<' ? &c->in : &c->out;
            s++;
            continue;
        }
        /* a word, with "..." or '...' quoting */
        char *start = w;
        while (*s && *s != ' ' && *s != '\t' && *s != '|' && *s != '<' && *s != '>' && *s != '&') {
            if (*s == '"' || *s == '\'') {
                char q = *s++;
                while (*s && *s != q)
                    *w++ = *s++;
                if (*s)
                    s++;
            } else {
                *w++ = *s++;
            }
        }
        *w++ = 0;
        if (target) {
            *target = start;
            target = 0;
        } else if (c->argc < MAXARGS) {
            c->argv[c->argc++] = start;
        }
    }
    if (target || (n > 0 && !c->argc))
        return 0;
    return c->argc ? n + 1 : (n == 0 ? -1 : 0);
}

static void run(struct cmd *c)
{
    if (c->in) {
        close(0);
        if (open(c->in, O_RDONLY) != 0) {
            fprintf(2, "sh: cannot open %s\n", c->in);
            exit(1);
        }
    }
    if (c->out) {
        close(1);
        if (open(c->out, O_WRONLY | O_CREAT | (c->append ? O_APPEND : O_TRUNC)) != 1) {
            fprintf(2, "sh: cannot create %s\n", c->out);
            exit(1);
        }
    }
    char path[128];
    if (strchr(c->argv[0], '/'))
        snprintf(path, sizeof(path), "%s", c->argv[0]);
    else
        snprintf(path, sizeof(path), "/bin/%s", c->argv[0]);
    exec(path, c->argv);
    fprintf(2, "sh: %s: command not found\n", c->argv[0]);
    exit(127);
}

int main(void)
{
    struct cmd cmds[MAXCMDS];
    for (;;) {
        char cwd[64];
        getcwd(cwd, sizeof(cwd));
        printf("lleix:%s$ ", cwd);
        if (getline_fd(0, line, sizeof(line)) < 0) {
            printf("\n");
            exit(0);
        }
        int bg;
        int n = parse(line, cmds, &bg);
        if (n < 0)
            continue;
        if (n == 0) {
            fprintf(2, "sh: syntax error\n");
            continue;
        }
        char **a = cmds[0].argv;
        if (n == 1 && strcmp(a[0], "cd") == 0) {
            if (chdir(cmds[0].argc > 1 ? a[1] : "/") < 0)
                fprintf(2, "cd: %s: no such directory\n", a[1]);
            continue;
        }
        if (n == 1 && strcmp(a[0], "exit") == 0)
            exit(cmds[0].argc > 1 ? atoi(a[1]) : 0);
        if (n == 1 && strcmp(a[0], "help") == 0) {
            help();
            continue;
        }
        /* Start the pipeline: each command reads the previous one's pipe. */
        int prev = -1, pids[MAXCMDS];
        for (int i = 0; i < n; i++) {
            int fds[2] = {-1, -1};
            if (i + 1 < n && pipe(fds) < 0) {
                fprintf(2, "sh: pipe failed\n");
                break;
            }
            int pid = fork();
            if (pid == 0) {
                if (prev >= 0) {
                    close(0);
                    dup(prev);
                    close(prev);
                }
                if (fds[1] >= 0) {
                    close(1);
                    dup(fds[1]);
                    close(fds[0]);
                    close(fds[1]);
                }
                run(&cmds[i]);
            }
            pids[i] = pid;
            if (prev >= 0)
                close(prev);
            if (fds[1] >= 0)
                close(fds[1]);
            prev = fds[0];
        }
        if (prev >= 0)
            close(prev);
        if (bg) {
            printf("[%d]\n", pids[n - 1]);
            continue;
        }
        /* Wait for this pipeline (background jobs finishing are collected too). */
        int left = n;
        while (left > 0) {
            int w = wait(0);
            if (w < 0)
                break;
            for (int i = 0; i < n; i++)
                if (pids[i] == w)
                    left--;
        }
    }
}
