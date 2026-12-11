# switch-lle

A **low-level (hardware) emulator** for the Nintendo Switch's SoC, the NVIDIA
Tegra X1 (T210 "Erista", with the T210B01 "Mariko" ID selectable).

High-level emulators (yuzu, Ryujinx, …) re-implement the Horizon OS *services*
and run games on top of that. This project goes the other way. It emulates the
*hardware* (processors, buses and peripheral registers) so that the real boot
chain can run unmodified: the BootROM, RCM payloads, package1, the Secure
Monitor and the kernel.

```
$ make -C fw && cargo run --release -- rcm fw/build/demo.bin
[uartA] [bpmp] switch-lle demo payload
[uartA] [bpmp] chip id 21 rev 1 (T210/Erista)
[uartA] [bpmp] fuse SKU 83, security mode 1
[uartA] [bpmp] MAX77620 PMIC CID4 = 35
[uartA] [bpmp] SE SHA-256("abc") = ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad
[uartA] [bpmp] SE AES-128(FIPS-197) = 69c4e0d86a7b0430d8cdb78070b4c55a
[uartA] [bpmp] eMMC BOOT0 LBA0: 00000000000000000000000000000000
[uartA] [bpmp] slept 1000 us
[uartA] [bpmp] starting CCPLEX (5516 byte image)
[info ] CAR: CCPLEX core 0 released from reset
[info ] FLOW: BPMP halted (HALT_COP_EVENTS = 0x40000000)
[uartA] [a57] core 0 at EL3, MIDR 411fd071
[uartA] [a57] 3 timer interrupts in 57612 counter ticks
[uartA] [a57] core 1 online at EL3
[uartA] [a57] core 2 online at EL3
[uartA] [a57] core 3 online at EL3
[uartA] [a57] all 4 cores online
[uartA] [a57] MMU on, memcpy ok
[uartA] [a57] powering off via PMIC
---- stopped: PowerOff
```

## Sources and licensing

Most code was written from public documentation (below). Some device
behaviour is ported from GPL projects, credited in the code (notably SciresM's
[tegra_qemu](https://github.com/SciresM/tegra_qemu) fork for the GPU and APE).
The repository is public and ships no built binaries or firmware; any
distributed build inherits the GPL from the device models ported from
`tegra_qemu`.

### Documentation used

The design is based on publicly documented knowledge:

* the **NVIDIA Tegra X1 Technical Reference Manual** (register layouts of the
  CAR, PMC, flow controller, SE, SDMMC, I2C, GPIO, fuses, …),
* the **ARM Architecture Reference Manuals** (ARMv4T for the BPMP, ARMv8-A for
  the Cortex-A57) and the **GIC-400 / GICv2** specification,
* the **SD Host Controller**, **SD Physical Layer** and **JEDEC eMMC**
  specifications,
* **community research** documented on the switchbrew wiki and in public talks
  and write-ups: the memory map, the boot chain (BootROM → BCT/package1ldr on
  the BPMP → TrustZone Secure Monitor on the A57 → kernel), RCM and the
  payload entry state (payload at `0x40010000`, ARM state), how the BPMP
  starts the CCPLEX (`SB_AA64_RESET_LOW/HIGH` plus CAR reset release), the
  EVP exception vectors, the fuse-cache layout, and which board chips sit on
  which I2C bus (MAX77620 PMIC/RTC, MAX77621 regulators, MAX17050 fuel gauge,
  BQ24193 charger).

Atmosphère (fusée / Exosphère / Mesosphère) and hekate are well-documented
real-world consumers of this hardware. They define *what* the emulator has to
get right: the SE linked-list DMA, keyslots and RSA unit, SDMMC tuning and
DMA, I2C "normal mode" transfers, CCPLEX bring-up and so on. **No code from
them, from other emulators, or from Nintendo/NVIDIA is included.** The
emulator ships no firmware, keys or ROMs. Everything console-specific (the
BootROM, fuses, eMMC/SD images, keys) has to come from your own console.

There are no third-party crates. AES, SHA-1/224/256 and the RSA big-number
arithmetic are implemented in `src/crypto` and checked against FIPS/NIST
vectors.

## What is emulated

| Block | Status |
|---|---|
| **BPMP** (ARM7TDMI, ARMv4T) | Full ARM + Thumb ISA, banked modes, exceptions through the EVP vector registers, IRQ/FIQ from the legacy ICTLR |
| **CCPLEX** 4× Cortex-A57 (ARMv8-A AArch64) | EL0–EL3, sync exceptions/IRQ/FIQ routing (SCR_EL3/HCR_EL2), ERET, VMSAv8-64 stage-1 MMU (4 KiB granule, permissions, AF, faults) with a software TLB, exclusives, generic timers (phys/virt/hyp/secure), WFI/WFE/SEV, full integer ISA, loads/stores, most commonly used AdvSIMD and scalar FP, **AES / SHA-1 / SHA-256 / PMULL** crypto extension |
| Physical bus | IROM (BootROM), IRAM 256 KiB, sparse DRAM (default 4 GiB), MMIO routing, exclusive monitor |
| CAR (clock & reset) | Device reset/clock banks with SET/CLR aliases, PLL lock bits, CCPLEX per-core reset → starts cores at the AArch64 reset vector, BPMP reset |
| Flow controller | BPMP halt/stop, CPU halt requests |
| PMC + RTC | Power partitions (PWRGATE_TOGGLE/STATUS), MAIN_RST reboot, scratch registers, RTC counters |
| TMR | TIMERUS µs counter, TMR0–9, watchdog registers |
| SYSCTR0 | System counter (19.2 MHz) feeding CNTPCT |
| GIC-400 | Distributor + CPU interface, SGIs/PPIs/SPIs, banking, priorities, IAR/EOIR |
| ICTLR | BPMP interrupt controller |
| UART A–E | 16550-style; output printed on stdout |
| FUSE | Fuse cache (loadable from a dump), sense/read interface, SBK extraction |
| GPIO | All ports, masked writes, inputs (SD card detect, buttons idle) |
| I2C 1–6 | Normal and packet (FIFO) mode; MAX77620 PMIC (power off/reset), MAX77620 RTC (wall clock from the host), MAX77621, MAX17050, BQ24193, TMP451 |
| **Security Engine** (SE, SE2) | Linked-list DMA; AES-128/192/256 through the generic CRYPTO_CONFIG datapath (ECB/CBC/CTR/CBC-MAC/CMAC), decrypt-into-keyslot, keyslot read/write, SHA-1/224/256 with multi-part continuation, RSA-2048 exp-mod, RNG |
| **SDMMC 1–4** | SDHCI + Tegra vendor registers (auto-cal, DLL, tuning), PIO/SDMA/ADMA2 (32/64-bit); SD card and eMMC models (BOOT0/BOOT1/USER partitions, EXT_CSD, CMD6 partition switch, CMD23, tuning) backed by image files |
| MC / EMC | Storage plus status/self-clearing bits so DRAM training code runs |
| APB_MISC | HIDREV chip ID (Erista/Mariko), strapping, pinmux storage |
| Display controller | Windows A–D, banked registers, all colour depths Horizon uses, window position and blending (constant alpha / blend factors); the enabled windows are composited for `--window` and `--fb-dump` (rotated to landscape like the panel) |
| DSI + panel | Host-triggered packets, bus turn-around, DCS reads (panel ID) |
| VIC | High-level model of the composition boot software uses (1280×720 → 720×1280 rotation); the Falcon microcode is not executed |
| Touchscreen | STMFTS FTM4CD60D on I2C3: register space, reset, event FIFO, contact events |
| **GPU** (GM20B, host1x) | Channels, GPFIFOs, syncpoints, semaphores, GMMU/SMMU; **Maxwell 3D** (draws, render targets, textures, shaders compiled to GLSL or host code) and **Fermi 2D** blits, drawn on the host graphics card through OpenGL 4.3 with a software fallback |
| **Audio DSP** (ADSP, Cortex-A9) | Runs Nintendo's DSP firmware (with its own JIT); AHUB/APE, audio out to the host's sound card |
| Joy-Con | Both rail Joy-Cons over UART (wired protocol: handshake, pairing, input reports); buttons from the keyboard, attach/detach from the window's Settings menu |
| **Wi-Fi** (BCM4356 over PCIe) | The FullMAC firmware interface (msgbuf rings, ioctls, events), one open network "switch-lle", and a user-mode NAT to the host (DHCP, DNS, TCP/UDP) |
| Bluetooth | HCI controller on UART-D (bring-up, patch RAM); no radio |
| USB | XUDC device controller (enumerated as the PC would) and, with `SL_USB_LAN=1`, an xHCI host controller with an ASIX AX88179 Ethernet adapter; USB-C PD controller (BM92T) |
| PCIe | Root ports with the Wi-Fi chip, and the SDEV host bridge (FPGA) on development units (no PC behind it) |
| Game card | Lotus3 ASIC behind SDMMC2 (`--gamecard`); its handshake is not emulated yet |
| Everything else | Recorded by a catch-all stub; long polling loops are detected and broken (logged as warnings) so you can see which hardware still needs a model |

### Not yet emulated

* **USB RCM**: the payload is placed where the BootROM would put it.
* **The PC side of a development unit**: the SDEV host bridge has no PC
  behind it, so Target Manager / SystemUpdateSdev cannot connect.
* NVDEC/NVENC, HDMI output, the VIC's Falcon microcode (VIC is a
  high-level model).
* **AArch32 lower ELs** (32-bit userland processes).
* SE context save/restore (sleep), deep sleep (SC7).
* Cycle accuracy. The scheduler interleaves processors in time slices, and
  time is derived from executed instructions (`--ticks-per-us`, default 408 =
  the BPMP's clock in MHz).

## Current status (Horizon boot)

Retail and development NANDs boot to the **HOME menu** on screen, from a
rawnand dump or partition files (`--nand`), through three paths:

* **`switch-lle rcm fusee.bin ...`**: fusée / Atmosphère or hekate as the
  RCM payload (as on a real console held into RCM);
* **`switch-lle bootrom builtin ...`**: a cold boot through switch-lle's
  own BootROM (`fw/bootrom/`, see Boot modes), with no payload, no dump of
  Nintendo's ROM and the BCT and bootloader signatures checked against
  the console's fuses, as on a console being switched on;
* **`switch-lle bootrom bootrom.bin ...`**: your own BootROM dump.

The initial setup, System Settings, DevMenu and applications run and are
drawn by the host GPU; touch, Joy-Con buttons and sound work. Most pixel
shaders are translated to GLSL and run on the host GPU; the remainder
(uncommon instructions) fall back to the software renderer.

Known problems:

* **Wi-Fi on development firmware** stops after the link comes up: the
  console never sends its first packet (retail firmware connects; a USB
  Ethernet adapter works, see Network).
* Closing an application with X and confirming loops without closing it.
* DevKitUpdater (Sdev) refuses to run from HOME ("card boot"): it wants
  the arguments a PC launch gives it. With `SL_PROGRAM_ARGS` and one
  `switch-lle-tm hb launch` first it runs the update (see
  `docs/tma-protocol.md`).

### Console data and saved writes

Everything the emulated console writes goes to journals next to your dumps,
never into them: `<rawnand>.saved_writes.bin` (or `<nand dir>/saved_writes.bin`)
and `BOOT0.saved_writes.bin` / `BOOT1.saved_writes.bin`. A journal only applies
to the dump it was made for. `--fresh` starts (and stays) without them,
`--writable` writes to the images instead (copies only), `--sd-writable`
lets the SD card image change.

A typical run of a development unit:

```
switch-lle rcm fusee.bin --sd sd.img --sd-writable --boot0 BOOT0 --boot1 BOOT1 \
  --rawnand rawnand.bin --keys dev.keys --dev --window
```

### Network

The console reaches the network through the host (a user-mode NAT, no
drivers or admin rights needed). With `SL_NO_INTERNET=1` it stays offline:
only the local network exists, and Nintendo's connection test (also the
development environments' `ctest.*` names) is answered locally, so the
console still counts as connected.

| Variable | Effect |
|---|---|
| `SL_NO_INTERNET=1` | offline: no connections leave the host |
| `SL_NET_TRACE=1` | log DNS queries and the console's new connections |
| `SL_NET_PORTSCAN=1` | 20 s after DHCP, list the console's open TCP ports |
| `SL_WIFI_LOG=1` | Wi-Fi firmware interface log |
| `SL_WIFI_JOIN_EVENTS=1,3,0,7,87,88,16` | the events (and order) a join reports |
| `SL_TM_PORT=<port>` | the PC end of a dev kit's USB target manager link (`tma`, with `SL_SETTING='bsp0!tm_transport=usb'` and a PC cable, `SL_USB_AT=40000:1`) as a TCP server on 127.0.0.1; `switch-lle-tm` talks to it (`SL_TM_LOG=1` logs the bytes) |
| `SL_UART_PORT=<port>` | the console's serial ports (UART A–E) over TCP on 127.0.0.1: `switch-lle-tm --port <port> uart [A-E]` shows what that port sends and types what you enter (Enter sends a carriage return) |
| `SL_HB_PORT=<port>` | play the PC on an SDEV's PCIe host bridge (tma's default transport there): the card answers tma's handshake and passes its messages to a TCP client on 127.0.0.1 (`switch-lle-tm hb watch`; `SL_HB_LOG=1` logs registers and messages) |
| `SL_USB_LAN=1` | USB Ethernet adapter on the USB-C port (`SL_XHCI_LOG=1`, `SL_PD_LOG=1` to trace); it is plugged in (a plug event, as a cable would) 3 s after the system's USB service first commands the USB-C controller (at the latest at 40 s); `SL_USB_LAN_AT=<ms>` plugs it in at that emulated time instead, `0` from power-on |

**Wired LAN works** on development firmware: with `SL_USB_LAN=1` the
adapter is plugged in as soon as the system's USB service runs, the
system brings up its USB host, and System Settings → Internet shows a
wired connection with an address from the emulator (`10.13.37.x`).

### Old workarounds

These stopgaps were needed during bring-up (addresses are for the
firmware they were found with). Current boots run without them.

```
SL_VSYNC_EXTRA=5                         # increment syncpoint 5 at vblank
SL_ALLOC_HACK=0x10d59c5ea0,0x10d59c5ec0  # overlayDisp: grow heap via svcSetHeapSize when its allocator returns NULL
SL_RET_IF_NEG=0x10d5893120,0x3f0066a0f0  # NVN present (overlayDisp, starter): return at once for texture -1
```

### switch-lle-tm

`switch-lle-tm` (built next to `switch-lle`) is a companion tool for
development units and the dumps behind them. No console or emulator needs
to be running for the offline commands:

* `nand-programs <rawnand> <keys>`: list every system program installed on
  the NAND with its id and name;
* `nand-npdm <rawnand> <keys> [id..]`: a system program's debug
  permissions (main.npdm);
* `npdm <file.nsp> <keys> [dir]`: the same for an NSP, optionally
  unpacking its ExeFS files;
* `sd-ls <sd.img> [dir]`: list what's installed on an SD card image.

With the emulator running as a development unit, `switch-lle-tm` talks to
its target manager agent (`tma`) over the virtual USB link
(`SL_TM_PORT=<port>`) or the SDEV PCIe host bridge (`SL_HB_PORT=<port>`):
`watch`, `send`, `packet`, `hello`, `services`, `uart [A-E]`, and under
`hb` the full link handshake (`start`, `probe`), reading and writing
system settings (`hb get` / `hb set`), and launching a program on the
console as a PC would (`hb launch`). `switch-lle-tm --help` lists every
subcommand.

### Tracing Horizon

* `--trace-svc` / `--trace-svc-asid <asid>`: every SVC with its return. IPC
  requests are named after the service and command (`[vi:s#1#100#3 ...]`);
  nvdrv ioctls and vi binder parcels dump their in/out buffers, `fatal:u`
  requests dump the CPU context, untimed waits print a backtrace.
* `--trace-from <n>`: start tracing (and debug logging) after n instructions;
  combine with `--log info` or `--log debug`.
* `--log-a64 <pc>`: log registers (and an EL0 backtrace) when a core reaches
  pc; works with the JIT. `SL_TP_DEREF=1` also dumps what x0..x4 point to.
* `--profile`: hottest guest PCs.

Lighter-weight watches through environment variables:

| Variable | Effect |
|---|---|
| `SL_IPC_ERR=1` | every failed IPC request: process, service, command, result code (file system requests with their path, settings requests with the setting's name, `sm:GetService` with the service) |
| `SL_IPC_ALL=<name or 0xasid>[,...]` | with `SL_IPC_ERR`: those processes' successful requests too |
| `SL_SVC_STATE=1` | remember each thread's last system call (process names in the IPC lines; report on exit) |
| `SL_SYSLOG=1` | the console's own log output in one stream: `SL_LM_LOG`, `SL_DEBUG_OUT` and process names together |
| `SL_LM_LOG=1` | what programs write to the log service (`[lm] process: text`), as Target Manager would show it |
| `SL_DEBUG_OUT=1` | what programs pass to `svcOutputDebugString` (`[dbg] process: text`), as a debugger would show it |
| `SL_DC_FLIP_LOG=1` | each shown frame's layers and how much of them is lit |
| `SL_LOG_MOD=<process>:<offset>[,...][;...]` | tracepoints (as `--log-a64`) at offsets in a process's module, wherever this run placed it (with `SL_SVC_STATE=1` or `SL_SYSLOG=1`) |
| `SL_QUEST_FLAG=0/1` | what `set:sys` GetQuestFlag (in-store demo mode) answers |
| `SL_SETTING=<name>!<key>=<value>[,...]` | what `set:sys` GetSettingsItemValue answers for those settings (`u8!0x1`, `u32!..`, `str!text` or plain text) |
| `SL_GAME_RECORDING=1` | let applications be recorded (grc's continuous recording). Off by default (the emulator answers `am.debug!force_disable_continuous_recording` = 1): the video encoder is a stub, and closing an application from HOME hung while grc waited for frames |
| `SL_PROGRAM_ARGS=<id>=<args>[;...]` | the loader gets these arguments for that program whenever a process sets some (ldr SetProgramArgument), e.g. `01000000000020d4=DevKitUpdater --spmariobootpc`: dmnt sets a tma launch's arguments, then clears them when it cannot attach |
| `SL_RNG_SEED=<n>` | a fixed SE random number seed (default: new each start) |

## Building and running

```
cargo build --release
```

### Windows

The emulator also builds natively on 64-bit Windows (install Rust from
rustup.rs; the default MSVC toolchain or `x86_64-pc-windows-gnu`):

```
cargo build --profile dist
target\dist\switch-lle.exe rcm fusee.bin --sd sd.img ... --window
```

The JITs run there too (generated code and its helpers use the System V
calling convention on every host: `extern "sysv64"`). The window is a
plain Win32 window (`src/window/win32.rs`) with the same keys as under X11.
Sound plays through WinMM, the host GPU is reached through WGL (an
OpenGL 4.3 core context, as EGL gives on Linux). Not on Windows:
`SL_HOST_PROFILE`.

### Android (arm64, Termux)

The emulator builds and runs natively on 64-bit ARM Android inside
[Termux](https://termux.dev) (F-Droid or GitHub build), as a command-line
program:

```
pkg install rust git x11-repo
pkg install termux-x11-nightly pulseaudio   # window and sound (optional)
cargo build --release
termux-x11 :0 &                             # with the Termux:X11 app installed
DISPLAY=:0 ./target/release/switch-lle rcm fusee.bin --sd sd.img ... --window
```

`termux-setup-storage` gives access to the phone's storage
(`~/storage/shared/...`) for the dumps. Limits on ARM hosts:

* **The CPU cores have a JIT** (`src/jit/arm64`): integer instructions are
  copied with their registers renamed, branches are native, the rest goes
  to the interpreter one instruction at a time. The BPMP and the audio DSP
  are interpreted. `SL_A64_JIT=0` turns it off (to compare).
* **Graphics**: the host GPU path needs desktop OpenGL 4.3 through EGL,
  which Android drivers do not offer (GLES only); without it the GPU is
  drawn in software.
* `--nand <dir>` loads partition files into RAM; on a phone a rawnand dump
  (`--rawnand`, read from storage as needed) is the better choice.

### Android app (APK)

`android/` builds switch-lle as an app, `switch-lle.apk` (64-bit ARM,
Android 8.0+): a NativeActivity with no Java code that runs the same
emulator, drawing into the app's own window (letterboxed, landscape) with
the touchscreen as the Switch's touchscreen and the menu bar, and a
hardware or Bluetooth keyboard as keys. Build it on Linux:

```
rustup target add aarch64-linux-android
ANDROID_NDK=<ndk> BUILD_TOOLS=<sdk>/build-tools/34.0.0 ANDROID_JAR=<sdk>/platforms/android-34/android.jar android/build.sh
adb install android/switch-lle.apk
```

The app opens with a setup screen: retail or dev unit (SDEV / EDEV),
Erista or Mariko, RCM payload or BootROM, and the files (boot file, keys,
fuses, BOOT0/1, rawnand, SD image), each picked with a file chooser from
the app's folder (`Android/data/org.switchlle/files/`), the phone's
storage or a memory card. To read files outside the app's folder, tap
"Phone storage" and allow "Access to all files". "lleix demo" boots the
bundled lleix. The choices are kept in `machine.cfg` and the emulator's
output goes to `log.txt`, both in the app's folder. In the emulator the
"Keyboard" button shows an on-screen keyboard that types on the serial
console (the "Keyboard types on the serial console" switch, `--kbd`); the
back key hides it. Closing the emulator closes the app.

### Boot modes

Run a payload the way RCM would (fusée, hekate, your own code):

```
switch-lle rcm payload.bin --sd sd.img --fuses fuse_cached.bin
```

Cold boot with switch-lle's own BootROM (`fw/bootrom/`, written from
switchbrew's BCT, memory layout and fuse pages and NVIDIA's cbootimage
headers; nothing of the real ROM): it reads a BCT from BOOT0, checks its RSA
key against `FUSE_PUBLIC_KEY` (without `--fuses`, the hash of that key is
fused, as on the console the NAND came from) and its RSA-PSS signature,
loads the bootloader the BCT names and checks its signature, puts the SBK
in SE slot 14, writes the Boot Information Table and starts the bootloader.
A BCT or bootloader that does not verify is not run. Erista only for now.

```
switch-lle bootrom builtin --boot0 BOOT0 --boot1 BOOT1 --rawnand rawnand.bin --keys dev.keys --dev --window
```

Its messages go to UART-A (`[uartA] [rom] ...`); `fw/bootrom/test/run.sh`
checks it with a BOOT0 signed by a test key (and tampered copies). A real
BootROM dump works too: `switch-lle bootrom bootrom.bin ...`.

Run AArch64 code directly on core 0 at EL3 (Secure Monitor / kernel
bring-up):

```
switch-lle a64 image.bin --addr 0x40030000 --entry 0x40030000
```

Useful debugging options: `--log debug`, `--trace-bpmp`, `--trace-a64`,
`--trace-mmio`, `--break-bpmp <addr>`, `--break-a64 <addr>`,
`--stop-on-undef`, `--fb-dump out.ppm`, `--dump-iram iram.bin`,
`--keyslot 14=<hex>`, `--load file@addr`, `--mariko`. Run
`switch-lle --help` for the full list.

### Machine manager

`switch-lle-launcher` (built next to `switch-lle`) manages several consoles
like a virtual machine manager: add machines with a name, console type
(retail or development unit), boot payload, eMMC dumps, keys and SD card,
change their settings, and start or stop each one in its own window (the
output goes to the machine's `log.txt`). An existing command line can be
pasted under Settings → Advanced → Import command. Machines are kept in
`%APPDATA%\switch-lle\machines` on Windows and
`~/.config/switch-lle/machines` elsewhere (`SL_LAUNCHER_DIR` picks another
folder); removing a machine never touches the files it points to.

### Speed

Code is translated to x86-64 by block JITs (`src/jit/`) on x86-64 hosts
(Linux, other Unix, Windows): the BPMP's, the four Cortex-A57 cores' and the
audio DSP's. A Horizon boot runs at about 50–150 million A64 instructions per
second and reaches the HOME menu about as fast as a real Switch boots.
Translated BPMP code produces exactly the same state and device timing as the
interpreter (`--jit-verify` runs both side by side and stops at the first
difference). `--no-jit` uses the interpreter only. Each BPMP register access
costs `--mmio-latency` extra ticks (default 40, about 100 ns), since
peripheral registers are much slower than plain instructions on the real
chip. Busy-waits on the microsecond timer are fast-forwarded
(`--no-timer-skip` turns that off).

By default the guest cannot write to the storage images. Pass `--writable` to
let it, but only ever on copies of your dumps.

## Running hekate

hekate (CTCaer) runs as an RCM payload. Put the contents of the release zip
(`bootloader/`) on a FAT32 partition of an MBR-partitioned SD image:

```
truncate -s 1G sd.img
# one FAT32 (0x0C) partition starting at sector 2048, then:
mkfs.vfat -F 32 --offset 2048 sd.img <size-in-KiB>
mcopy -s -i sd.img@@1M bootloader ::/
switch-lle rcm hekate_ctcaer_X.Y.Z.bin --sd sd.img --writable --fb-dump screen.ppm --fb-every 2000
```

Current state: hekate initialises the hardware, trains DRAM, mounts the SD
card, loads Minerva and Nyx, and **Nyx's GUI comes up** (about 4 seconds
after start on a typical desktop, and the GUI then runs at about real-time
speed) with the real time from the PMIC RTC, the SoC
temperature and battery state, and it can be operated through the emulated
touchscreen: with `--window` the left mouse button is your finger, and
`--tap x,y@ms` scripts touches for headless runs.

## Source layout

```
src/
  cpu/arm7/      BPMP: ARMv4T ARM + Thumb interpreter
  cpu/a64/       Cortex-A57: AArch64 interpreter
    mmu.rs         stage-1 translation + TLB
    sysregs.rs     system registers, generic timer
    exec_*.rs      instruction groups (dp, branch, ldst, simd/fp/crypto, system)
  cpu/a9/        audio DSP (Cortex-A9) interpreter
  jit/           block JITs: BPMP, A57, audio DSP, plus arm64/ for ARM hosts
  soc/           Tegra X1 peripherals (one file per block, map.rs = memory map)
  soc/shader/    Maxwell pixel-shader interpreter and GLSL translator
  crypto/        AES, SHA, big-number modexp (clean-room)
  bus.rs         physical address space + MMIO routing
  machine.rs     BPMP + 4 cores + scheduler, reset/interrupt plumbing
  loader.rs      boot modes (BootROM / RCM / AArch64)
  nand.rs        eMMC user area built from partition files (--nand)
  launcher.rs    the machine manager (bin/launcher.rs)
  touchui.rs     touch-driven setup and on-screen keyboard (Android app)
  window/        X11, Win32 and app-surface (Android) windows
  bin/tm/        switch-lle-tm (see above)
fw/
  bpmp/, a57/    demo firmware in C (RCM payload + A57 image), built with clang
  bootrom/      switch-lle's own BootROM (`bootrom builtin`), see Boot modes
os/              lleix, a small Unix-like OS for the Tegra X1 (see os/README.md)
android/         Android app (NativeActivity), see Android app (APK)
tests/           end-to-end test booting the demo firmware
```

## lleix: a Unix-like system of our own

`os/` holds lleix, a small Unix-like operating system for the Tegra X1
(kernel, shell and tools, see `os/README.md`). It boots as an RCM payload;
`--serial` makes UART-A this terminal, so you can use its shell:

```
make -C os
switch-lle rcm os/build/lleix.bin --serial
```

## Tests

```
cargo test
```

The CPU tests assemble real ARM, Thumb and A64 code with the host's
`clang`/`ld.lld`/`llvm-objcopy` and run it on the emulated machine. They cover
the ALU and flags, memory ops, exclusives, exception levels, MMU faults,
SIMD/FP, and AES/SHA-256 instructions checked against FIPS vectors. They also
cover GIC timer interrupts with WFI and the BPMP→CCPLEX hand-off. The SE,
SDMMC and GIC models have register-level unit tests. `tests/demo_firmware.rs`
builds `fw/` and boots it end to end. The JIT is tested differentially: the
BPMP tests and hundreds of random ARM/Thumb programs run on both the
interpreter and the JIT, and the final states must match. Tests that need the toolchain skip
themselves if it is missing.

## Roadmap

1. Wi-Fi on development firmware past link-up (wired LAN is the workaround
   and connects to the internet today; see Network).
2. Making the SDEV host bridge's PC side work with the vendor SDK tools
   (Target Manager, log output, system updates), beyond the subset
   `switch-lle-tm` already drives.
3. Performance. The current largest items in the profile are the GPU
   copy-back from the host graphics card into emulated RAM and the
   remaining shader instructions that still fall back to the software
   renderer; translating more A64 instructions in the JIT comes after
   those.
4. Mariko-only firmware paths (the BootROM, SE differences); Erista works
   end to end.
5. The open bugs above (closing applications).
