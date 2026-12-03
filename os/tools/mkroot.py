#!/usr/bin/env python3
"""Pack directory trees into a lleix archive (loaded with
switch-lle --load out.img@0xa0000000).

usage: mkroot.py out.img <dir> [<dir> ...] [--busybox-links bin/busybox]

Directories, regular files and symbolic links (to files, resolved inside
the tree) are stored; the first tree to have a path wins. With
--busybox-links, every applet of that BusyBox gets a link in /bin.
"""
import os
import re
import struct
import sys

args = sys.argv[1:]
links_of = None
if "--busybox-links" in args:
    i = args.index("--busybox-links")
    links_of = args[i + 1]
    del args[i:i + 2]
out, trees = args[0], args[1:]

dirs, files, links = {}, {}, {}  # name -> host path / target name
inodes = {}  # (dev, ino) of a stored file -> its name: hard links become links
for tree in trees:
    tree = os.path.abspath(tree)
    for root, dnames, fnames in os.walk(tree):
        rel = os.path.relpath(root, tree)
        for d in dnames:
            name = os.path.normpath(os.path.join(rel, d))
            host = os.path.join(root, d)
            if os.path.islink(host):
                fnames.append(d)
                continue
            dirs.setdefault(name, True)
        for f in fnames:
            name = os.path.normpath(os.path.join(rel, f))
            host = os.path.join(root, f)
            if name in files or name in links or name.startswith("."):
                continue
            if os.path.islink(host):
                target = os.readlink(host)
                full = os.path.normpath(os.path.join(os.path.dirname(name), target)) if not target.startswith("/") else target.lstrip("/")
                if os.path.isfile(os.path.join(tree, full)):
                    links[name] = full
            elif os.path.isfile(host):
                st = os.stat(host)
                key = (st.st_dev, st.st_ino)
                if st.st_nlink > 1 and key in inodes:
                    links[name] = inodes[key]
                else:
                    inodes[key] = name
                    files[name] = host

if links_of:
    data = open(files[links_of], "rb").read()
    i = data.find(b"[\x00[[\x00")
    for s in data[i:i + 16384].split(b"\x00"):
        if not s or not re.fullmatch(rb"[a-z0-9_.\-\[\]]+", s):
            break
        name = "bin/" + s.decode()
        if s.decode() in ("init", "linuxrc", "ps", "poweroff", "reboot", "halt"):
            continue  # lleix's own stay in charge
        if name not in files and name not in links and s != b"busybox":
            links[name] = links_of

entries = []
def add(name, body, flags):
    b = name.encode()
    if len(b) >= 56:
        print("mkroot: skipping long name", name, file=sys.stderr)
        return
    entries.append(struct.pack("<56sII", b, len(body), flags) + body + b"\0" * (-len(body) % 8))

for d in sorted(dirs):
    add(d, b"", 2)
for f in sorted(files):
    add(f, open(files[f], "rb").read(), 0)
# links after their targets; a link to a link is followed
for l in sorted(links):
    t = links[l]
    seen = set()
    while t in links and t not in seen:
        seen.add(t)
        t = links[t]
    if t in files:
        add(l, t.encode(), 1)
open(out, "wb").write(b"LLXFS001" + b"".join(entries) + b"\0" * 64)
print("mkroot: %d directories, %d files, %d links, %d bytes" % (len(dirs), len(files), len(links), sum(map(len, entries))))
