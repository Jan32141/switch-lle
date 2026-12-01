#!/usr/bin/env python3
"""Pack a static AArch64 BusyBox into a second lleix archive.

usage: mkbusybox.py <busybox> <out.img>

The archive (loaded at 0xa0000000, e.g. switch-lle --load out.img@0xa0000000)
holds /bin/busybox, a link per applet in /bin, and a few files for the
shell. lleix's own init, ps, poweroff and reboot stay in charge.
"""
import re
import struct
import sys

KEEP_OWN = {"init", "linuxrc", "ps", "poweroff", "reboot", "halt"}

bb, out = sys.argv[1], sys.argv[2]
data = open(bb, "rb").read()
if data[:4] != b"\x7fELF" or data[18:20] != b"\xb7\x00":
    sys.exit("mkbusybox: not an AArch64 ELF: " + bb)
# The applet names: a sorted, NUL-separated list starting with "[" and "[[".
i = data.find(b"[\x00[[\x00")
if i < 0:
    sys.exit("mkbusybox: no applet list found in " + bb)
applets = []
for s in data[i:i + 16384].split(b"\x00"):
    if not s or not re.fullmatch(rb"[a-z0-9_.\-\[\]]+", s):
        break
    applets.append(s.decode())

profile = b"""export PS1='lleix:\\w# '
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
alias ll='ls -l'
"""

entries = []
def add(name, body, flags=0):
    entries.append(struct.pack("<56sII", name.encode(), len(body), flags) + body + b"\0" * (-len(body) % 8))

add("bin/busybox", data)
for a in applets:
    if a not in KEEP_OWN and a != "busybox":
        add("bin/" + a, b"bin/busybox", 1)
add("etc/profile", profile)
add("root", b"", 2)
add("home", b"", 2)
add("usr", b"", 2)
open(out, "wb").write(b"LLXFS001" + b"".join(entries) + b"\0" * 64)
print("mkbusybox: %d applets, %d bytes" % (len(applets), sum(map(len, entries))))
