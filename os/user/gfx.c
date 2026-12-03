/* gfx: draws on /dev/fb0 (a test of the framebuffer device): a gradient
 * desktop with a few windows, until a key is pressed. */
#include "ulib.h"

#define FBIOGET_VSCREENINFO 0x4600
#define FBIOGET_FSCREENINFO 0x4602
#define KDSETMODE 0x4b3a
#define TCGETS 0x5401
#define TCSETS 0x5402

static unsigned *fb;
static int W, H, pitch; /* pitch in pixels */

static void rect(int x, int y, int w, int h, unsigned c)
{
    for (int j = y < 0 ? 0 : y; j < y + h && j < H; j++)
        for (int i = x < 0 ? 0 : x; i < x + w && i < W; i++)
            fb[j * pitch + i] = c;
}

/* blend c over the pixel with alpha a (0..255) */
static void shade(int x, int y, int w, int h, unsigned c, int a)
{
    for (int j = y < 0 ? 0 : y; j < y + h && j < H; j++)
        for (int i = x < 0 ? 0 : x; i < x + w && i < W; i++) {
            unsigned p = fb[j * pitch + i], o = 0;
            for (int s = 0; s < 24; s += 8) {
                unsigned a1 = (c >> s) & 255, b1 = (p >> s) & 255;
                o |= ((a1 * a + b1 * (255 - a)) / 255) << s;
            }
            fb[j * pitch + i] = o;
        }
}

static void window(int x, int y, int w, int h, unsigned title)
{
    shade(x + 8, y + 8, w, h, 0, 90); /* shadow */
    rect(x, y, w, h, 0xf0f0f0);
    rect(x, y, w, 32, title);
    rect(x + w - 28, y + 8, 16, 16, 0xe05050); /* close box */
    rect(x + w - 50, y + 8, 16, 16, 0xe0c050);
    for (int k = 0; k < 6; k++) /* some "text" */
        rect(x + 16, y + 52 + k * 22, (w - 40) * (6 - k % 3) / 6, 10, 0xb0b0b0);
}

int main(void)
{
    int fd = open("/dev/fb0", 2);
    if (fd < 0) {
        printf("gfx: no /dev/fb0\n");
        return 1;
    }
    unsigned var[40], fix[20];
    if (ioctl(fd, FBIOGET_VSCREENINFO, var) < 0 || ioctl(fd, FBIOGET_FSCREENINFO, fix) < 0) {
        printf("gfx: not a framebuffer\n");
        return 1;
    }
    W = var[0], H = var[1], pitch = fix[12] / 4;
    fb = mmap(0, (unsigned long)fix[12] * H, 3, 1 /* MAP_SHARED */, fd, 0);
    if (fb == (void *)-1) {
        printf("gfx: mmap failed\n");
        return 1;
    }
    printf("gfx: %dx%d, %d bits; press a key to return\n", W, H, var[6]);
    ioctl(0, KDSETMODE, (void *)1);

    for (int y = 0; y < H; y++) /* sky gradient */
        for (int x = 0; x < W; x++) {
            unsigned r = 20 + y * 40 / H, g = 60 + y * 80 / H + x * 30 / W, b = 120 + y * 100 / H;
            fb[y * pitch + x] = r << 16 | g << 8 | b;
        }
    rect(0, H - 40, W, 40, 0x202428); /* task bar */
    rect(8, H - 32, 90, 24, 0x3a7bd5);
    window(120, 90, 520, 320, 0x3a7bd5);
    window(560, 220, 560, 360, 0x2e9e6a);
    window(300, 330, 380, 240, 0x9b59b6);

    unsigned char t[64], raw[64];
    ioctl(0, TCGETS, t);
    memcpy(raw, t, sizeof(raw));
    raw[12] &= ~(0x2 | 0x8); /* lflag: no ICANON, no ECHO */
    ioctl(0, TCSETS, raw);
    char c;
    read(0, &c, 1);
    ioctl(0, TCSETS, t);
    ioctl(0, KDSETMODE, (void *)0);
    return 0;
}
