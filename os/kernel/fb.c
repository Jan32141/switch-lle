/*
 * The display: a 1280x720 framebuffer (32-bit XRGB) that display
 * controller A scans out by column onto the Switch's portrait panel, a
 * text console on it (VT100 / ANSI escape sequences, as terminals do), and
 * /dev/fb0 for programs that draw themselves.
 */
#include "kernel.h"
#include "font.h"

#define DC 0x54200000u
#define DCR(word) REG32(DC + (word) * 4)

#define COLS (FB_W / FONT_W)
#define ROWS (FB_H / FONT_H)

static u32 *const fb = (u32 *)FB_ADDR;
int fbcon_enabled;

static const u32 palette[16] = {
    0x000000, 0xc0392b, 0x27ae60, 0xd4a017, 0x2f6fd6, 0x9b59b6, 0x16a5a5, 0xc8c8c8,
    0x6c6c6c, 0xff5c50, 0x5ce07c, 0xffd94a, 0x6ea0ff, 0xd08cf0, 0x4ae0e0, 0xffffff,
};

static struct {
    int col, row;
    int fg, bg;
    int bold, reverse;
    int cursor_on, wrap_pending;
    int top, bottom; /* scroll region */
    int saved_col, saved_row;
    int state; /* 0 normal, 1 ESC, 2 CSI */
    int params[8], nparams, private_mode;
    char cells[ROWS][COLS];
    u8 colors[ROWS][COLS]; /* fg | bg << 4 */
} con;

/* ------------------------------------------------------------ drawing */

static void draw_cell(int c, int r)
{
    if (fbcon_enabled != 1) /* off, or a program owns the screen */
        return;
    int ch = con.cells[r][c];
    u32 fg = palette[con.colors[r][c] & 15], bg = palette[con.colors[r][c] >> 4];
    if (con.cursor_on && c == con.col && r == con.row) {
        u32 t = fg;
        fg = bg;
        bg = t;
    }
    const u8 *g = ch > 32 && ch < 127 ? font_glyphs[ch - 32] : 0;
    u32 *p = fb + r * FONT_H * FB_W + c * FONT_W;
    for (int y = 0; y < FONT_H; y++, p += FB_W) {
        for (int x = 0; x < FONT_W; x++) {
            u32 a = g ? g[y * FONT_W + x] : 0;
            if (a == 0) {
                p[x] = bg;
            } else if (a == 255) {
                p[x] = fg;
            } else {
                u32 rr = (((fg >> 16) & 255) * a + ((bg >> 16) & 255) * (255 - a)) / 255;
                u32 gg = (((fg >> 8) & 255) * a + ((bg >> 8) & 255) * (255 - a)) / 255;
                u32 bb = ((fg & 255) * a + (bg & 255) * (255 - a)) / 255;
                p[x] = (rr << 16) | (gg << 8) | bb;
            }
        }
    }
}

static u8 cur_colors(void)
{
    int fg = con.fg + (con.bold && con.fg < 8 ? 8 : 0), bg = con.bg;
    if (con.reverse) {
        int t = fg;
        fg = bg;
        bg = t;
    }
    return (u8)(fg | bg << 4);
}

static void clear_cells(int r, int c0, int c1)
{
    u8 col = (u8)(con.bg << 4 | con.fg);
    for (int c = c0; c < c1; c++) {
        con.cells[r][c] = ' ';
        con.colors[r][c] = col;
        draw_cell(c, r);
    }
}

/* fast word copy for whole pixel rows */
static void move_rows(int to, int from, int n)
{
    if (fbcon_enabled != 1)
        return;
    u64 *d = (u64 *)(fb + to * FONT_H * FB_W), *s = (u64 *)(fb + from * FONT_H * FB_W);
    u64 words = (u64)n * FONT_H * FB_W / 2;
    if (d < s)
        for (u64 i = 0; i < words; i++)
            d[i] = s[i];
    else
        for (u64 i = words; i-- > 0;)
            d[i] = s[i];
}

/* scroll lines [top, bottom] up (n > 0) or down (n < 0) */
static void scroll(int top, int bottom, int n)
{
    int lines = bottom - top + 1;
    int k = n > 0 ? n : -n;
    if (k > lines)
        k = lines;
    if (n > 0) {
        if (k < lines)
            move_rows(top, top + k, lines - k);
        for (int r = top; r < top + lines - k; r++) {
            memcpy(con.cells[r], con.cells[r + k], COLS);
            memcpy(con.colors[r], con.colors[r + k], COLS);
        }
        for (int r = bottom - k + 1; r <= bottom; r++)
            clear_cells(r, 0, COLS);
    } else {
        if (k < lines)
            move_rows(top + k, top, lines - k);
        for (int r = bottom; r >= top + k; r--) {
            memcpy(con.cells[r], con.cells[r - k], COLS);
            memcpy(con.colors[r], con.colors[r - k], COLS);
        }
        for (int r = top; r < top + k; r++)
            clear_cells(r, 0, COLS);
    }
}

void fbcon_text_cells(int *cols, int *rows)
{
    if (fbcon_enabled)
        *cols = COLS, *rows = ROWS;
}

void fbcon_redraw(void)
{
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++)
            draw_cell(c, r);
}

/* ------------------------------------------------------------ terminal */

static void set_cursor(int c, int r)
{
    int oc = con.col, orow = con.row;
    con.col = c < 0 ? 0 : c >= COLS ? COLS - 1 : c;
    con.row = r < 0 ? 0 : r >= ROWS ? ROWS - 1 : r;
    con.wrap_pending = 0;
    if (con.cursor_on && (oc != con.col || orow != con.row)) {
        draw_cell(oc, orow);
        draw_cell(con.col, con.row);
    }
}

static void line_feed(void)
{
    if (con.row == con.bottom) {
        int on = con.cursor_on;
        con.cursor_on = 0;
        draw_cell(con.col, con.row);
        scroll(con.top, con.bottom, 1);
        con.cursor_on = on;
        draw_cell(con.col, con.row);
    } else {
        set_cursor(con.col, con.row + 1);
    }
}

static void put_char(char ch)
{
    if (con.wrap_pending) {
        con.wrap_pending = 0;
        set_cursor(0, con.row);
        line_feed();
    }
    con.cells[con.row][con.col] = ch;
    con.colors[con.row][con.col] = cur_colors();
    draw_cell(con.col, con.row);
    if (con.col == COLS - 1)
        con.wrap_pending = 1;
    else
        set_cursor(con.col + 1, con.row);
}

static int param(int i, int def)
{
    return i < con.nparams && con.params[i] > 0 ? con.params[i] : def;
}

static void sgr(void)
{
    if (con.nparams == 0)
        con.nparams = 1, con.params[0] = 0;
    for (int i = 0; i < con.nparams; i++) {
        int v = con.params[i];
        if (v == 0)
            con.fg = 7, con.bg = 0, con.bold = con.reverse = 0;
        else if (v == 1)
            con.bold = 1;
        else if (v == 22)
            con.bold = 0;
        else if (v == 7)
            con.reverse = 1;
        else if (v == 27)
            con.reverse = 0;
        else if (v >= 30 && v <= 37)
            con.fg = v - 30;
        else if (v == 39)
            con.fg = 7;
        else if (v >= 40 && v <= 47)
            con.bg = v - 40;
        else if (v == 49)
            con.bg = 0;
        else if (v >= 90 && v <= 97)
            con.fg = v - 90 + 8;
        else if (v >= 100 && v <= 107)
            con.bg = v - 100 + 8;
    }
}

static void csi(char f)
{
    int r = con.row, c = con.col;
    switch (f) {
    case 'A': set_cursor(c, r - param(0, 1)); break;
    case 'B': set_cursor(c, r + param(0, 1)); break;
    case 'C': set_cursor(c + param(0, 1), r); break;
    case 'D': set_cursor(c - param(0, 1), r); break;
    case 'E': set_cursor(0, r + param(0, 1)); break;
    case 'F': set_cursor(0, r - param(0, 1)); break;
    case 'G': set_cursor(param(0, 1) - 1, r); break;
    case 'd': set_cursor(c, param(0, 1) - 1); break;
    case 'H':
    case 'f': set_cursor(param(1, 1) - 1, param(0, 1) - 1); break;
    case 'J': {
        int m = param(0, 0);
        if (m == 0) {
            clear_cells(r, c, COLS);
            for (int i = r + 1; i < ROWS; i++)
                clear_cells(i, 0, COLS);
        } else if (m == 1) {
            for (int i = 0; i < r; i++)
                clear_cells(i, 0, COLS);
            clear_cells(r, 0, c + 1);
        } else {
            for (int i = 0; i < ROWS; i++)
                clear_cells(i, 0, COLS);
        }
        draw_cell(con.col, con.row);
        break;
    }
    case 'K': {
        int m = param(0, 0);
        clear_cells(r, m == 0 ? c : 0, m == 1 ? c + 1 : COLS);
        draw_cell(con.col, con.row);
        break;
    }
    case 'X': clear_cells(r, c, c + param(0, 1) < COLS ? c + param(0, 1) : COLS); draw_cell(c, r); break;
    case 'P': { /* delete characters */
        int n = param(0, 1);
        if (n > COLS - c)
            n = COLS - c;
        for (int i = c; i < COLS - n; i++) {
            con.cells[r][i] = con.cells[r][i + n];
            con.colors[r][i] = con.colors[r][i + n];
            draw_cell(i, r);
        }
        clear_cells(r, COLS - n, COLS);
        draw_cell(c, r);
        break;
    }
    case '@': { /* insert blanks */
        int n = param(0, 1);
        if (n > COLS - c)
            n = COLS - c;
        for (int i = COLS - 1; i >= c + n; i--) {
            con.cells[r][i] = con.cells[r][i - n];
            con.colors[r][i] = con.colors[r][i - n];
            draw_cell(i, r);
        }
        clear_cells(r, c, c + n);
        draw_cell(c, r);
        break;
    }
    case 'L': if (r >= con.top && r <= con.bottom) scroll(r, con.bottom, -param(0, 1)); draw_cell(c, r); break;
    case 'M': if (r >= con.top && r <= con.bottom) scroll(r, con.bottom, param(0, 1)); draw_cell(c, r); break;
    case 'S': scroll(con.top, con.bottom, param(0, 1)); break;
    case 'T': scroll(con.top, con.bottom, -param(0, 1)); break;
    case 'm': sgr(); break;
    case 'r': {
        int t = param(0, 1) - 1, b = param(1, ROWS) - 1;
        if (t < b && b < ROWS) {
            con.top = t;
            con.bottom = b;
        }
        set_cursor(0, 0);
        break;
    }
    case 's': con.saved_col = c, con.saved_row = r; break;
    case 'u': set_cursor(con.saved_col, con.saved_row); break;
    case 'n':
        if (param(0, 0) == 6) { /* where is the cursor? */
            char rep[24];
            int n = 0;
            rep[n++] = 0x1b, rep[n++] = '[';
            int vals[2] = {r + 1, c + 1};
            for (int k = 0; k < 2; k++) {
                char d[8];
                int nd = 0, v = vals[k];
                do d[nd++] = '0' + v % 10, v /= 10;
                while (v);
                while (nd)
                    rep[n++] = d[--nd];
                rep[n++] = k ? 'R' : ';';
            }
            console_inject(rep, n);
        }
        break;
    case 'h':
    case 'l':
        if (con.private_mode && param(0, 0) == 25) {
            con.cursor_on = f == 'h';
            draw_cell(c, r);
        }
        break;
    }
}

void fbcon_putc(char ch)
{
    if (!fbcon_enabled)
        return;
    u8 c = (u8)ch;
    if (con.state == 1) { /* after ESC */
        con.state = 0;
        if (c == '[') {
            con.state = 2;
            con.nparams = 0;
            con.private_mode = 0;
            for (int i = 0; i < 8; i++)
                con.params[i] = 0;
        } else if (c == '7') {
            con.saved_col = con.col, con.saved_row = con.row;
        } else if (c == '8') {
            set_cursor(con.saved_col, con.saved_row);
        } else if (c == 'M') { /* reverse index */
            if (con.row == con.top)
                scroll(con.top, con.bottom, -1);
            else
                set_cursor(con.col, con.row - 1);
        } else if (c == 'D') {
            line_feed();
        } else if (c == 'c') {
            fbcon_init();
        }
        return;
    }
    if (con.state == 2) { /* in a control sequence */
        if (c == '?') {
            con.private_mode = 1;
        } else if (c >= '0' && c <= '9') {
            if (con.nparams == 0)
                con.nparams = 1;
            int *p = &con.params[con.nparams - 1];
            *p = *p * 10 + (c - '0');
        } else if (c == ';') {
            if (con.nparams == 0)
                con.nparams = 1;
            if (con.nparams < 8)
                con.nparams++;
        } else if (c >= 0x40 && c <= 0x7e) {
            con.state = 0;
            csi((char)c);
        }
        return;
    }
    switch (c) {
    case 0x1b: con.state = 1; break;
    case '\r': set_cursor(0, con.row); break;
    case '\n': line_feed(); break;
    case '\b': set_cursor(con.col - 1, con.row); break;
    case '\t': set_cursor((con.col + 8) & ~7, con.row); break;
    case 7: break; /* bell */
    default:
        if (c >= 0x20 && c < 0x7f)
            put_char((char)c);
        else if (c >= 0xc0) /* a UTF-8 lead byte: one cell */
            put_char('?');
    }
}

/* ------------------------------------------------------------ hardware */

void fbcon_init(void)
{
    memset(&con, 0, sizeof(con));
    con.fg = 7;
    con.cursor_on = 1;
    con.bottom = ROWS - 1;
    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++)
            con.cells[r][c] = ' ', con.colors[r][c] = 7;
    fbcon_redraw();
}

void fb_init(void)
{
    /* Window A: the framebuffer, read column by column (the panel is
     * mounted portrait), 32-bit B8G8R8A8 pixels in pitch layout. */
    DCR(0x042) = 1 << 4;                    /* DISPLAY_WINDOW_HEADER: window A */
    DCR(0x703) = 12;                        /* WIN_COLOR_DEPTH: B8G8R8A8 */
    DCR(0x704) = 0;                         /* WIN_POSITION */
    DCR(0x705) = (FB_W << 16) | FB_H;       /* WIN_SIZE: panel 720 x 1280 */
    DCR(0x706) = (FB_W << 16) | (FB_H * 4); /* WIN_PRESCALED_SIZE */
    DCR(0x70a) = FB_W * 4;                  /* WIN_LINE_STRIDE */
    DCR(0x80b) = 0;                         /* WINBUF_SURFACE_KIND: pitch */
    DCR(0x800) = FB_ADDR;                   /* WINBUF_START_ADDR */
    DCR(0x40e) = (FB_W << 16) | FB_H;       /* DISP_ACTIVE */
    DCR(0x700) = (1u << 30) | (1 << 4) | (1 << 2); /* WIN_OPTIONS: on, scan column, V direction */
    DCR(0x041) = (1 << 1) | (1 << 9);       /* STATE_CONTROL: window A update + act request */
    fbcon_enabled = 1;
    fbcon_init();
}

/* ------------------------------------------------------------ /dev/fb0 */

struct fb_var {
    u32 xres, yres, xres_virtual, yres_virtual, xoffset, yoffset, bits_per_pixel, grayscale;
    u32 red[3], green[3], blue[3], transp[3];
    u32 nonstd, activate, height, width, accel_flags, pixclock, left_margin, right_margin, upper_margin,
        lower_margin, hsync_len, vsync_len, sync, vmode, rotate, colorspace, reserved[4];
};

long fb_ioctl(struct proc *p, u64 req, u64 arg)
{
    switch (req) {
    case 0x4600: /* FBIOGET_VSCREENINFO */
    case 0x4601: { /* FBIOPUT_VSCREENINFO: the mode cannot change; report it */
        struct fb_var v;
        memset(&v, 0, sizeof(v));
        v.xres = v.xres_virtual = FB_W;
        v.yres = v.yres_virtual = FB_H;
        v.bits_per_pixel = 32;
        v.red[0] = 16, v.red[1] = 8;
        v.green[0] = 8, v.green[1] = 8;
        v.blue[0] = 0, v.blue[1] = 8;
        v.height = 87, v.width = 155; /* mm: a 6.2 inch panel */
        v.pixclock = 15000;
        return copyout(p->l1, arg, &v, sizeof(v)) < 0 ? -EFAULT : 0;
    }
    case 0x4602: { /* FBIOGET_FSCREENINFO */
        u8 f[80];
        memset(f, 0, sizeof(f));
        memcpy(f, "lleix-tegrafb", 13);
        *(u64 *)(f + 16) = FB_ADDR;         /* smem_start */
        *(u32 *)(f + 24) = FB_W * FB_H * 4; /* smem_len */
        *(u32 *)(f + 36) = 2;               /* visual: TRUECOLOR */
        *(u32 *)(f + 48) = FB_W * 4;        /* line_length */
        return copyout(p->l1, arg, f, sizeof(f)) < 0 ? -EFAULT : 0;
    }
    case 0x4606: /* FBIOPAN_DISPLAY */
    case 0x4611: /* FBIOBLANK */
        return 0;
    default:
        return -EINVAL;
    }
}

long fb_rw(struct file *f, u64 uaddr, u64 n, int write)
{
    u64 size = (u64)FB_W * FB_H * 4;
    if (f->off >= size)
        return write ? -ENOSPC : 0;
    if (n > size - f->off)
        n = size - f->off;
    u8 *base = (u8 *)FB_ADDR + f->off;
    int r = write ? copyin(myproc()->l1, base, uaddr, n) : copyout(myproc()->l1, uaddr, base, n);
    if (r < 0)
        return -EFAULT;
    f->off += n;
    return (long)n;
}
