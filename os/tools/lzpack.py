#!/usr/bin/env python3
"""Compress the kernel for the RCM payload (which must fit in 192 KiB of
IRAM). The format is LZ4's block format; boot/loader.c unpacks it.

usage: lzpack.py <in> <out>
"""
import sys

MIN_MATCH = 4
MAX_OFFSET = 65535


def ext(n, out):
    while n >= 255:
        out.append(255)
        n -= 255
    out.append(n)


def compress(data):
    out = bytearray()
    heads = {}
    i = anchor = 0
    end = len(data)
    while i + MIN_MATCH <= end - 5:  # LZ4: the last 5 bytes are literals
        key = data[i:i + MIN_MATCH]
        cands = heads.setdefault(key, [])
        best_len = best_off = 0
        for j in reversed(cands[-24:]):
            off = i - j
            if off > MAX_OFFSET:
                break
            n = MIN_MATCH
            while i + n < end - 5 and data[j + n] == data[i + n]:
                n += 1
            if n > best_len:
                best_len, best_off = n, off
        cands.append(i)
        if best_len < MIN_MATCH:
            i += 1
            continue
        lit = i - anchor
        ml = best_len - MIN_MATCH
        out.append((min(lit, 15) << 4) | min(ml, 15))
        if lit >= 15:
            ext(lit - 15, out)
        out += data[anchor:i]
        out += best_off.to_bytes(2, "little")
        if ml >= 15:
            ext(ml - 15, out)
        for k in range(i + 1, i + best_len):
            if k + MIN_MATCH <= end:
                heads.setdefault(data[k:k + MIN_MATCH], []).append(k)
        i += best_len
        anchor = i
    lit = end - anchor
    out.append(min(lit, 15) << 4)
    if lit >= 15:
        ext(lit - 15, out)
    out += data[anchor:]
    return bytes(out)


def decompress(src):
    out = bytearray()
    i = 0
    while i < len(src):
        t = src[i]
        i += 1
        lit = t >> 4
        if lit == 15:
            while True:
                b = src[i]
                i += 1
                lit += b
                if b != 255:
                    break
        out += src[i:i + lit]
        i += lit
        if i >= len(src):
            break
        off = src[i] | src[i + 1] << 8
        i += 2
        ml = t & 15
        if ml == 15:
            while True:
                b = src[i]
                i += 1
                ml += b
                if b != 255:
                    break
        for _ in range(ml + MIN_MATCH):
            out.append(out[-off])
    return bytes(out)


if __name__ == "__main__":
    data = open(sys.argv[1], "rb").read()
    packed = compress(data)
    assert decompress(packed) == data
    open(sys.argv[2], "wb").write(packed)
    print(f"lzpack: {len(data)} -> {len(packed)} bytes")
