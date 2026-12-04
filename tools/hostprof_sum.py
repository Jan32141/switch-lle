#!/usr/bin/env python3
"""Sum hostprof.txt (SL_HOST_PROFILE=1) by function.

    python3 tools/hostprof_sum.py target/dist/switch-lle [hostprof.txt] [top]

Uses `nm` (binutils) for the executable's symbols; prints the functions
with the most samples, then the samples outside the executable.
"""
import bisect
import subprocess
import sys

exe = sys.argv[1]
prof = sys.argv[2] if len(sys.argv) > 2 else "hostprof.txt"
top = int(sys.argv[3]) if len(sys.argv) > 3 else 40

syms = []
out = subprocess.run(["nm", "-C", "--defined-only", "-n", exe], capture_output=True, text=True).stdout
for line in out.splitlines():
    parts = line.split(" ", 2)
    if len(parts) == 3 and parts[1] in "tTwW":
        syms.append((int(parts[0], 16), parts[2]))
addrs = [a for a, _ in syms]

total = 0
outside = []
by_fn = {}
for line in open(prof):
    if line.startswith("#"):
        outside.append(line[2:].rstrip())
        continue
    a, c = line.split()
    a, c = int(a, 16), int(c)
    total += c
    i = bisect.bisect_right(addrs, a) - 1
    name = syms[i][1] if i >= 0 else "?"
    # Rust symbols: drop the hash suffix.
    if "::h" in name:
        name = name[: name.rindex("::h")]
    by_fn[name] = by_fn.get(name, 0) + c

first = outside[0] if outside else ""
print(first)
for name, c in sorted(by_fn.items(), key=lambda x: -x[1])[:top]:
    print(f"{c * 100 / max(total, 1):5.1f}%  {name[:150]}")
print("outside the executable:")
for l in outside[1:15]:
    print("   ", l)
