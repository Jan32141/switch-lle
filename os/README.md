# lleix

A small Unix-like operating system for the Tegra X1 (Nintendo Switch),
written for switch-lle. It boots as an RCM payload, runs on the Cortex-A57
at EL1 and gives you a shell on the screen and on the serial console
(UART-A).

```
make -C os                                   # needs clang, ld.lld, llvm-objcopy, make, python3
switch-lle rcm os/build/lleix.bin --serial   # type into the shell; Ctrl+C stops the emulator
switch-lle rcm os/build/lleix.bin --window --kbd   # the screen; type in the window
```

## What it has

* **Two system call interfaces.** Programs use the **Linux AArch64**
  interface (about 90 calls, -errno results), or, when branded FreeBSD
  (ELF OS/ABI 9), the **FreeBSD** one (`kernel/freebsd.c`: carry flag and
  FreeBSD errno, FreeBSD signal numbers, `stat`, `dirent`, `termios`,
  `sigaction`, `statfs`, `sysctl`, Capsicum calls accepted). Both run side
  by side: a FreeBSD shell can start Linux programs and the other way round.
* **Kernel** (`kernel/`): per-process address spaces (user space
  [0, 1 GiB) and [4 GiB, 512 GiB)), FP/SIMD and TLS registers per process,
  a preemptive scheduler (100 Hz), `fork` (copies memory), ELF `exec` with
  Linux / FreeBSD start stacks and auxiliary vectors, **dynamic linking**
  (`PT_INTERP`: e.g. Alpine's musl), signals with handlers and a sigreturn
  trampoline page, process groups and a terminal (termios, Ctrl+C), pipes,
  `poll` / `select`, `mmap`, a memory file system and `/proc`.
* **Display** (`kernel/fb.c`): a 1280x720 32-bit framebuffer that display
  controller A scans out sideways onto the portrait panel, a text console
  on it (106x30, VT100/ANSI escapes and colours, DejaVu Sans Mono), and
  `/dev/fb0` (Linux fbdev `ioctl`s, `read`/`write`, `mmap`) for programs
  that draw themselves; `KDSETMODE` hands the screen to them. Try `gfx`.
* **User space**: lleix's own small C library and programs (`user/`:
  init, sh, ls, cat, ps, ...), and whatever you load next to it.

## Loading more software

A second archive placed in DRAM at 0xa0000000 adds files (they win over
the built-in ones; lleix's init, ps, poweroff and reboot stay):

```
make -C os busybox BUSYBOX=/path/to/static/aarch64/busybox   # build/busybox.img
python3 os/tools/mkroot.py root.img <dir> [<dir>...] [--busybox-links bin/busybox]
switch-lle rcm os/build/lleix.bin --load root.img@0xa0000000 --serial
```

Tried: Ubuntu's static BusyBox (glibc), Alpine's dynamic BusyBox with
`/lib/ld-musl-aarch64.so.1` (musl), and FreeBSD 14's `/rescue` (sh, ls,
cat, head, expr, df, ...; `ps` needs FreeBSD's process sysctls, missing).

`cargo test --test lleix` builds it, boots it, types commands and checks the
answers.

## On a real console

The payload expects DRAM to be set up and the CPU cluster powered, which
hekate does: put `lleix.bin` in `bootloader/payloads/` and start it from
hekate's Payloads menu. Its console is UART-A (the debug UART pads), so you
need a serial adapter to see it. Not tried on hardware yet.

## Next

Input devices (`/dev/input`, touch, Joy-Con), Unix sockets and shared
memory towards an X server, the SD card (FAT), more cores, copy-on-write
fork.
