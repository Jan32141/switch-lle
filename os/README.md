# lleix

A small Unix-like operating system for the Tegra X1 (Nintendo Switch),
written for switch-lle. It boots as an RCM payload, runs on the Cortex-A57
at EL1 and gives you a shell on the serial console (UART-A).

```
make -C os                                   # needs clang, ld.lld, llvm-objcopy, make, python3
switch-lle rcm os/build/lleix.bin --serial   # type into the shell; Ctrl+C stops the emulator
```

## What it has

* **Kernel** (`kernel/`): a page allocator, an address space per process
  (4 KiB pages, user space at 0x1_0000_0000), a round-robin scheduler with a
  100 Hz timer (preemptive), `sleep`/`wakeup`, ELF64 `exec`, `fork` (copies
  memory), `exit`/`wait` with zombies and orphans going to init, a console
  with line editing (Backspace, Ctrl+U, Ctrl+D), pipes, and a memory file
  system: the boot archive's files plus new and changed files kept in RAM
  (gone at power off). Directories exist through the files in them.
* **System calls** (`kernel/syscall.h`, `svc #0`, number in x8): exit fork
  wait exec read write open close getpid sbrk dup pipe chdir getcwd uptime
  sleep kill unlink ps meminfo poweroff stat.
* **User space** (`user/`): a small C library (`ulib.c`: system calls,
  strings, malloc, printf), `init`, `sh` (pipelines, `<` `>` `>>`, quotes,
  `&`, built-ins cd/exit/help), and echo cat ls wc ps uname uptime free pwd
  rm sleep kill touch poweroff reboot.
* **Boot** (`boot/loader.c`): the BPMP copies the kernel to DRAM and starts
  CPU core 0 (one core for now).

`cargo test --test lleix` builds it, boots it, types commands and checks the
answers.

## On a real console

The payload expects DRAM to be set up and the CPU cluster powered, which
hekate does: put `lleix.bin` in `bootloader/payloads/` and start it from
hekate's Payloads menu. Its console is UART-A (the debug UART pads), so you
need a serial adapter to see it. Not tried on hardware yet.

## Next

The display and touch/Joy-Con as console, the SD card (FAT), more cores,
copy-on-write fork, signals.
