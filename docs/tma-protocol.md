# The development units' target manager agent (tma), as seen from outside

Notes for `switch-lle-tm` and the emulator's TM links: protocol facts
learned from what goes over the wire and from where the console's own tma
(TMA 12.1.3.0 on firmware 12.0.0, an SDEV) checks and builds its packets.
No code from tma is part of this repository.

## Transports

`tma` reads `bsp0!tm_transport` at boot: `usb`, `hb` (the SDEV's PCIe host
bridge, the default there) or `plainchannel`. The emulator can answer it
with `SL_SETTING='bsp0!tm_transport=usb'`.

### USB

The console enumerates as `057e:3000` "Nintendo" "NintendoSdkDebugger"
with one vendor interface "tmagent usb" (class ff/ff/ff): bulk IN 0x81 and
bulk OUT 0x01, 512 bytes each. In the emulator: `SL_USB_AT=1:1` (a PC
cable from power-on) and `SL_TM_PORT=<port>` (the PC end as a TCP server).

Over USB tma handles only connection control itself and passes nothing
else on (packets to services are dropped). It does send its own traffic
(e.g. HTCS) to the PC.

| service id | meaning |
|---|---|
| `0xcd5ed1b8` | hello: answered with the same packet and a text about the target (`Spec`, `TMA`, `TMIPC`, `Conn`, `HW`, `SN`, `BCID`, `PS`, `PMS`, `FW`, `CD`) |
| `0x4d4a6c24` | host information: a `key: value` text (up to 0xffc bytes); tma reads `BCID` and `PS` from it |
| `0x3a8ddd94` | a 4-byte value (a state change) |
| `0xf97fe6b9` | resets the connected state (disconnect) |

### Host bridge (TICS)

The services' traffic runs over TICS: a TCP server inside tma's own small
TCP/IP stack (segments of 1448 bytes), on the port from
`BridgeSettings!port`, reached through the SDEV's PCIe host bridge (Xilinx
FPGA 10ee:7021, one 2 MiB memory BAR).

What tma does with the bridge card so far:

* registers 0x3c, 0x40, 0x44, 0x48: one per DMA channel (0..3); tma writes
  3 to channel 0's at start-up;
* register 0x4: written 0 (several times; a reset or acknowledgement);
* it reads no registers while no PC is there: it waits on one event per
  channel (the card's interrupts), one second at a time;
* data moves through DMA buffers in memory.

Set-up through the system's pcie service: the card's function is acquired
by vendor/device id (10ee:7021), 8 MSI vectors are enabled (one event
each), and a 2 MiB buffer is mapped for DMA (its bus address goes to the
card). The buffer is laid out as:

```
0x0000 .. 0x1000        control page
0x1000 .. 0x1000+S/2    queue A
0x1000+S/2 .. 0x1000+S  queue B            S = (2 MiB - 4 KiB) & ~0x1fff
```

Each queue is a linked list of slots in shared memory: a 4 KiB header,
then `(size - 4 KiB) / (payload + 4 KiB)` equal slots of (payload + 4 KiB).

* Queue header: u32 at +0 is the peer's position, u32 at +4 the own one
  (both offsets from the queue's start). A reader follows the slots' next
  offsets from its position until it reaches the peer's.
* Slot: u32 +0 the next slot's offset (0 when freed); u32 +4 length and
  flags (bit 31: no data, a control slot; bit 29: a total length follows
  at +8; the low bits the length); u32 +8 the total length of a packet in
  several slots; the payload at +0x1000.
* Queue A (the first half) is tma's sending queue: it posts filled slots
  and takes back those the card has finished with. Queue B (the second)
  is the receiving one: tma reads slots the card filled (the length and
  flags at +4, the payload at +0x1000).

Still to learn: what the control page holds, how tma tells the card about
new slots (a register or the control page), and which MSI vector the card
raises for what.

## Packets

Every packet is a 32-byte header and a body:

| offset | size | field |
|---|---|---|
| 0x00 | u32 | service id |
| 0x04 | u32 | task id |
| 0x08 | s16 | command |
| 0x0a | u8 | (flags) |
| 0x0c | u32 | body size (at most 0xe000) |
| 0x10 | 16 | (rest) |

Service ids are a hash of the service's name: start with the first byte,
then `h = h * 1000003 ^ byte` for every byte, and xor the length at the end
(32-bit). Services: HTCSService `0xb644d830`, HostIOService `0x5fae4d7e`,
HostDirectoryIOService `0xb04489f2`, DebugService `0xddde6636`,
CoredumpService `0x50bf64e6`, EnvService `0xc191dac9`, SettingsService
`0x8a4f6b62`, PowerManagementService `0xcc11bcfd`, ControllerService
`0x0955e925`, TMADiagnosticsService `0xce69fb16`, BenchmarkService
`0xba2c1174`, BenchmarkReportService `0x378d2db4`,
PerformanceMonitor::Service `0xa148f3a6`.

TMADiagnosticsService takes command 69 only, with a 4-byte sub-command in
the body, and answers with a 4-byte result.

After the hello, tma forwards HTCS requests from programs on the console
(command 26, a new task id each, body `ff ff ff ff`).
