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

Set-up through the system's pcie service: the card's function is acquired
by vendor/device id (10ee:7021), 8 MSI vectors are enabled (one event
each), and a 2 MiB buffer is mapped for DMA. tma reaches the card's
registers (BAR0, 32-bit) through the pcie service.

| reg | use |
|---|---|
| 0x000 | magic: tma writes 0xabcdabcd (0xbcdebcde in one mode) and reads it back |
| 0x004 | the PC's ready word: tma clears it and waits for 0xef05ef05 |
| 0x00c | written 0x10001 during set-up |
| 0x014 | protocol version: the upper half must be 1 (else tma gives up) |
| 0x03c, 0x040, 0x044, 0x048 | doorbells of channels 0..3: 1 = the queues changed, 3 = reset |
| 0x104, 0x108 | written 0xff and 0x88 during set-up |
| 0x10c | a connection nonce (random ^ 0xbeef, plus 1) |
| 0x110 | nonzero once the PC accepted the connection |
| 0x118 (64-bit) | the bus address of a 2 MiB buffer in the console's memory, a mirror of the BAR for payloads |

Handshake, retried every 100 ms for up to five seconds: write 0 to 0x4;
wait until the function is acquired; write the buffer address, 0x10001 to
0xc, 0xff to 0x104, 0x88 to 0x108; read 0x0. If it is not the magic,
write the magic there and start over; else read 0x4 (wants 0xef05ef05)
and 0x14 (version 1.x). Then tma resets its queues, writes the nonce to
0x10c, rings doorbell 0 (1) and waits for MSI vector 0 and a nonzero
0x110.

Once connected, tma rings doorbell 0 (writes 1 to 0x3c) after every slot
it posts or frees, and waits for MSI vector 0, five seconds at a time. On
a timeout it posts a ping; without an answer by the next timeout it
drops the link. On a failure it writes 3 to 0x3c.

The queues are in the card's own 2 MiB BAR (tma reads and writes them
there directly), laid out as:

```
0x0000 .. 0x1000        control page (the registers)
0x1000 .. 0x1000+S/2    queue A (tma sends)
0x1000+S/2 .. 0x1000+S  queue B (tma receives)        S = (2 MiB - 4 KiB) & ~0x1fff
```

Each queue is a 4 KiB header and 14 slots of 4 KiB + 64 KiB (the payload
size the driver uses). Both directions work alike:

* Queue header: u32 +0 is the consumer's position, u32 +4 the producer's
  (offsets from the queue's start). Both start at the first slot, a dummy
  that counts as consumed.
* Slot: u32 +0 the next slot's offset, u32 +4 the length and flags
  (bit 31: a control slot, the whole word a negative code; bit 29: a
  header follows), u32 +8 the header's length, the header from +0xc, the
  payload from +0x1000.
* Payloads are split: their 16-byte-aligned part (length & ~0xf) is in
  the console's buffer (register 0x118) at the same offset as in the
  BAR, the rest in the BAR. The card writes and reads that part by DMA.
* The producer fills a slot, writes its offset into the next field of the
  slot at its position and moves its position there. The consumer follows
  the next fields from its position; once done with a slot it clears the
  slot's length word and moves its position to it. Slots behind the
  consumer's position are free again. A position above 0xfffefcf0 marks
  a closed queue.

Control codes: -2 ping (answered with -4), -4 pong, -1 close, -3 reset,
-5 the peer went away.

tma's first message after connecting opens channel 1: header
`fd ff ff ff 01 00 08 00` (kind -3, channel 1, header size 8), one
payload byte 0.

Messages carry a header of at least 8 bytes: i32 total size (header and
payload; negative: channel control, -1/-2 close, -3 open), u16 channel at
+4 (tma has two: 1 "Control" and 0x100 "tma_hb"), u8 header size (8, or
12 with a u32 argument at +8), 0, and the payload. A channel is up once
both sides opened it; a second open from the PC makes tma flush the
channel and open it again.

The Control channel is a byte stream of messages: u32 type, u32 total
length, body, padded to a multiple of 4. tma reads the 8-byte header first, then
exactly the rest; bytes that arrive before it asks are kept for the next
read. tma handles types 4-9, 16, 17, 18 and 20 from the PC and
ignores others (tma packets, as over USB, are not understood there).
Bodies use fields of a 12-byte descriptor (u32 length first), the data,
and padding to 4 bytes. tma itself sends type 3 (16 bytes: two u32) and
type 7 (a u32 and data) requests; type 4 answers a type 3 request, type
18 (0x12) a type 7 one.

Type 16 names channels: u32 type 16, u32 length, u32 status (bit 31
set, or tma ignores it), u32 count, then per entry the 12-byte
descriptor (u32 name length first), the name with its zero byte (tma
copies it as a C string) padded to 4 bytes, u16
channel, u8 flags (bit 0: on) and 7 more bytes. For the name `tma_hb`
tma creates its channel 0x100 and opens it; once both sides opened it,
tma starts its `nn.tma.TICS_SESSION` thread, which reads tma packets
(the 32-byte header and body, as over USB) from it. The session handles
two ids itself: `0x30eb2f3a` is its hello (a u32 body; tma answers with
its text about the target, connection type "HBX", and marks the session
connected) and `0xf8da3cd6` a host text (at most 0xffc bytes); every
other packet goes to the services. Seen on an emulated SDEV: the hello's
answer is the 0x30eb2f3a packet with the text (`Spec: NX`, `TMA:
12.1.3.0`, `TMIPC: 4`, `Conn: HBX`, `HW`, `SN`, `BCID`, `PS`, `PMS`,
`FW`, `CD`); right after it tma forwards the console's HTCS requests
(HTCSService, command 26, a new task id each, body `ff ff ff ff`), as
over USB.

So a PC brings tma up over the bridge with: open channel 1, Control
type 9, Control type 16 naming `tma_hb` = 0x100, open channel 0x100,
then the session hello. `switch-lle-tm hb start` does exactly that.
This works after a type 9, which installs what creates named channels;
tma answers type 9 with a type 16 of its own (status 0x80000000, an
empty list). Type 17 makes tma close the bridge connection (it posts the
end marker 0xfffefcf3 and connects again); type 18 with no body makes
tma reopen channel 1 (payload `R`).

The emulator plays the PC with `SL_HB_PORT=<port>`: the card answers the
handshake and pings itself and passes the messages to a TCP client
(`switch-lle-tm hb watch|send|control`), framed as u32 header length,
u32 payload length, header, payload (a header length of 0xffffffff sends
a control code instead). `SL_HB_LOG=1` logs the traffic.

## Packets

Every packet is a 32-byte header and a body:

| offset | size | field |
|---|---|---|
| 0x00 | u32 | service id |
| 0x04 | u32 | task id |
| 0x08 | s16 | command |
| 0x0a | u8 | 1: a request (tma starts a task for it), 0: an answer to a task |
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

SettingsService (any command) takes a body of u32 op (2: get, 1: set),
the settings name and key as zero-terminated strings (at most 64 bytes
each) and for a set a 64-byte value; it gets the value with
GetSettingsItemValue (set:sys) and sets it with set:fd
SetSettingsItemValue (size 64), then reads it back. It answers u32 op,
u8 success and for a get the 64-byte value. A check before (through the
settings service) can refuse both.

DebugService: commands 65 and 94 have their own handlers; for any other
command the body is u32 op, u64, then per op. Op 1 (LoadExe) takes the
program's path and its arguments as C strings (at most 1024 bytes each)
and has the debug monitor (`dmnt:-`) load it; the answer (u32 7, ...)
carries the new process id. Op 0x20 is a variant answering 16 bytes,
op 0x1a attaches to a process when it starts.

LoadExe goes through dmnt: it gives the loader the arguments
(ldr:dmnt SetProgramArgument), launches the program through ns:dev and
attaches with svcDebugActiveProcess. The kernel only allows that when the
program's DebugFlags capability has AllowDebug or the debugger's has
ForceDebug; DevKitUpdater and dmnt have neither, so the attach fails
(0xfa01, InvalidState), dmnt terminates the program, sets its arguments
again (empty) and answers result 0x71 (2013-0002, from 0x40d).

DevKitUpdater (Sdev) decides by its arguments: exactly two, the second
`--spmariobootpc`, is "PC boot" (no user interface, updates from its own
content and does not reboot); anything else is "card boot", which the
Sdev variant refuses. `SL_PROGRAM_ARGS=01000000000020d4=DevKitUpdater
--spmariobootpc` makes the loader keep those arguments through dmnt's
attempt above, so starting the installed updater from HOME afterwards
runs the update.

HostIOService works the other way round: tma asks the PC, one task per
operation (header byte 0x0a 1), and the PC answers with the same
service id, task id and command (byte 0x0a 0). Fields are u64/u32 little
endian and zero-terminated paths. Seen first when dmnt loads a program
from the PC: command 15 with u64 -1 and the path `C:\`. Layouts as tma
builds and parses them (meanings partly inferred):

| cmd | request | answer | |
|---|---|---|---|
| 15 (0x4f) | u64, path | u64, u32 result, u64 | entry type |
| 1 (0x4d) | u64 -1, path, u32 mode (1 read), u32 1 | u64 handle, u32 result, u64 (more optional) | open file |
| 5 (0x49) | u64, path | u64, u32 result, u64 | open |
| 2 | handle | u64, u32 result, u64 size | size (asked right after open) |
| 6 | handle, u64 offset, u64 size | size / 0xdff8 + 1 answers: u32 length, u32 status, data | read |
| 7 | handle, u64, u32, u8, data | u32, u32 | write |
| 0xb | handle | u64, u32 result, u64 | close |
| 3, 8 | handle | u64, u32 result, u64 | |
| 9 | handle, u32 | u64, u32, u64 | |
| 0xa | handle | u64, u32, 3 x u64 | |
| 0xc, 0xd, 0x2b | u64, path | u64, u32, u64 | |
| 0xe | u64, path, path | u64, u32, u64 | |
| 0x59 | path | u32, string | |

Result 0x202 is the file system's "path not found", which tma checks.
The number in brackets is used instead when the PC side declares support
for it. `switch-lle-tm hb launch` answers these from the PC's files, read
only.

TMADiagnosticsService takes command 69 only, with a 4-byte sub-command in
the body, and answers with a 4-byte result.

After the hello, tma forwards HTCS requests from programs on the console
(command 26, a new task id each, body `ff ff ff ff`).
