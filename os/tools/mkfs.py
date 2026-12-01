#!/usr/bin/env python3
"""Pack files into a lleix boot archive.

usage: mkfs.py out.img <path-in-fs>=<host file> ...

Each file: a 64-byte header (name[56] without the leading '/', u32 size,
u32 flags), then the contents padded to 8 bytes. An empty name ends it.
A host file given again is stored once: later names get flags 1 and the
first name as their contents (a link).
"""
import struct
import sys

out = sys.argv[1]
data = b""
first = {}
for spec in sys.argv[2:]:
    name, src = spec.split("=", 1)
    name = name.lstrip("/").encode()
    if len(name) >= 56:
        sys.exit("mkfs: name too long: " + spec)
    flags = 0
    if src in first:
        body, flags = first[src], 1
    else:
        first[src] = name
        body = open(src, "rb").read()
    data += struct.pack("<56sII", name, len(body), flags) + body + b"\0" * (-len(body) % 8)
data += b"\0" * 64
open(out, "wb").write(data)
