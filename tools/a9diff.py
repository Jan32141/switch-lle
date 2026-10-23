#!/usr/bin/env python3
"""Differential test of the ADSP Cortex-A9 core (target/release/a9run)
against Unicorn's Cortex-A9.

  a9diff.py asm [--arm] FILE   assemble FILE with llvm-mc, run, compare
  a9diff.py fuzz [--arm] N     N random single instructions

Registers, NZCVQ/GE/T, the VFP/NEON registers and a data area are
compared. Encodings Unicorn rejects or faults on are skipped.
"""
import os, random, subprocess, sys, tempfile
from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_ARM, UC_MODE_THUMB
from unicorn import arm_const as A

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
A9RUN = os.path.join(ROOT, "target/release/a9run")
CODE, DATA, DATA_LEN, RAM = 0x1000, 0x8000, 0x1000, 0x20000
FLAG_MASK = 0xf80f0020  # NZCVQ, GE, T
REGS = [getattr(A, f"UC_ARM_REG_R{i}") for i in range(13)] + [A.UC_ARM_REG_SP, A.UC_ARM_REG_LR, A.UC_ARM_REG_PC]
DREGS = [getattr(A, f"UC_ARM_REG_D{i}") for i in range(32)]


def run_unicorn(code, thumb, regs, cpsr, dregs, steps):
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB if thumb else UC_MODE_ARM)
    mu.ctl_set_cpu_model(A.UC_CPU_ARM_CORTEX_A9)
    mu.mem_map(0, RAM)
    mu.mem_write(CODE, code)
    mu.mem_write(DATA, bytes((i * 37 + 11) & 0xff for i in range(DATA_LEN)))
    mu.reg_write(A.UC_ARM_REG_C1_C0_2, 0xf << 20)
    mu.reg_write(A.UC_ARM_REG_FPEXC, 1 << 30)
    mu.reg_write(A.UC_ARM_REG_CPSR, cpsr)
    for r, v in zip(REGS[:15], regs[:15]):
        mu.reg_write(r, v)
    for r, v in zip(DREGS, dregs):
        mu.reg_write(r, v)
    mu.emu_start(CODE | thumb, 0xffffffff, count=steps)
    out = [mu.reg_read(r) for r in REGS]
    return out, mu.reg_read(A.UC_ARM_REG_CPSR), [mu.reg_read(r) for r in DREGS], bytes(mu.mem_read(DATA, DATA_LEN))


def run_a9(code, thumb, regs, cpsr, dregs, steps):
    lines = [f"mem {CODE:x} {code.hex()}",
             f"mem {DATA:x} {bytes((i * 37 + 11) & 0xff for i in range(DATA_LEN)).hex()}",
             f"cpsr {cpsr:x}", f"r f {CODE:x}", f"steps {steps:x}", f"dump {DATA:x} {DATA_LEN:x}"]
    lines += [f"r {i:x} {v:x}" for i, v in enumerate(regs[:15])]
    lines += [f"d {i:x} {v:x}" for i, v in enumerate(dregs)]
    p = subprocess.run([A9RUN], input="\n".join(lines), capture_output=True, text=True)
    if p.returncode != 0:
        raise RuntimeError(p.stderr.strip().splitlines()[-1] if p.stderr.strip() else f"exit {p.returncode}")
    out = p.stdout
    vals = {}
    for l in out.splitlines():
        k, *v = l.split()
        vals[k] = v
    r = [int(vals[f"r{i}"][0], 16) for i in range(16)]
    d = [int(vals[f"d{i}"][0], 16) for i in range(32)]
    return r, int(vals["cpsr"][0], 16), d, bytes.fromhex(vals["mem"][1])


def compare(code, thumb, regs, cpsr, dregs, steps, label):
    try:
        u = run_unicorn(code, thumb, regs, cpsr, dregs, steps)
    except UcError:
        return None
    try:
        a = run_a9(code, thumb, regs, cpsr, dregs, steps)
    except RuntimeError as e:
        print(f"CRASH {label}: {e}")
        return False
    diffs = []
    for i in range(16):
        ui = u[0][i] & ~1 if i == 15 else u[0][i]
        if ui != a[0][i]:
            diffs.append(f"r{i}: unicorn {ui:08x} a9 {a[0][i]:08x}")
    if (u[1] & FLAG_MASK) != (a[1] & FLAG_MASK):
        diffs.append(f"cpsr: unicorn {u[1]:08x} a9 {a[1]:08x}")
    for i in range(32):
        if u[2][i] != a[2][i]:
            diffs.append(f"d{i}: unicorn {u[2][i]:016x} a9 {a[2][i]:016x}")
    if u[3] != a[3]:
        off = next(i for i in range(DATA_LEN) if u[3][i] != a[3][i])
        diffs.append(f"mem {DATA + off:x}: unicorn {u[3][off:off+8].hex()} a9 {a[3][off:off+8].hex()}")
    if diffs:
        print(f"MISMATCH {label}")
        for d in diffs:
            print("   ", d)
        return False
    return True


def random_regs(rng):
    regs = []
    for i in range(15):
        if i == 13 or rng.random() < 0.5:
            regs.append(DATA + 0x400 + rng.randrange(0, 0x400) * 4 if i != 13 else DATA + 0x800)
        else:
            regs.append(rng.choice([0, 1, 2, 0x7fffffff, 0x80000000, 0xffffffff, rng.getrandbits(32), rng.randrange(0, 64)]))
    return regs


def assemble(path, thumb):
    triple = "thumbv7a" if thumb else "armv7a"
    with tempfile.TemporaryDirectory() as t:
        obj, binf = os.path.join(t, "a.o"), os.path.join(t, "a.bin")
        subprocess.run(["llvm-mc", f"--triple={triple}", "-mcpu=cortex-a9", "-mattr=+neon,+vfp3",
                        "--filetype=obj", "-o", obj, path], check=True)
        subprocess.run(["llvm-objcopy", "-O", "binary", "--only-section=.text", obj, binf], check=True)
        return open(binf, "rb").read()


def main():
    args = sys.argv[1:]
    thumb = 0 if "--arm" in args else 1
    args = [a for a in args if a not in ("--arm", "--simd", "--vfp")]
    cpsr = 0x1d3 | (0x20 if thumb else 0)
    rng = random.Random(1)
    if args[0] == "asm":
        code = assemble(args[1], thumb)
        steps = len(code) // (2 if thumb else 4)
        bad = 0
        for trial in range(20):
            regs = random_regs(rng)
            dregs = [rng.getrandbits(64) for _ in range(32)]
            ok = compare(code, thumb, regs, cpsr ^ (rng.getrandbits(4) << 28), dregs, steps, f"{args[1]} trial {trial}")
            bad += ok is False
        print(f"{args[1]}: {'FAIL' if bad else 'ok'} ({bad} mismatching trials)")
        sys.exit(1 if bad else 0)
    n = int(args[1])
    seed = int(args[2]) if len(args) > 2 else 1
    rng = random.Random(seed)
    tested = bad = 0
    for _ in range(n):
        if thumb:
            if rng.random() < 0.3:
                hw = rng.getrandbits(16)
                if hw >> 11 >= 0x1d or hw & 0xff00 == 0xbf00:
                    continue  # 32-bit prefix, or IT (Unicorn steps it with the block)
                code = hw.to_bytes(2, "little") + b"\x00\xbf\x00\xbf"
            elif "--vfp" in sys.argv:
                hw1 = 0xec00 | rng.getrandbits(9) if rng.random() < 0.4 else 0xee00 | rng.getrandbits(8)
                hw2 = rng.getrandbits(16) & ~0x0e00 | 0x0a00
                code = hw1.to_bytes(2, "little") + hw2.to_bytes(2, "little") + b"\x00\xbf"
            else:
                hw1 = rng.getrandbits(16) | 0xe800
                top = hw1 >> 8
                neon = top in (0xef, 0xff, 0xf9) or (top >> 4 == 0xe and top & 0xe == 0xc) or top == 0xee
                if neon != ("--simd" in sys.argv):
                    continue
                code = hw1.to_bytes(2, "little") + rng.getrandbits(16).to_bytes(2, "little") + b"\x00\xbf"
        elif "--simd" in sys.argv:
            top = rng.choice([0xf2, 0xf3, 0xf4])
            code = (top << 24 | rng.getrandbits(24)).to_bytes(4, "little")
        else:
            code = (rng.getrandbits(28) | 0xe0000000).to_bytes(4, "little")
        regs = random_regs(rng)
        dregs = [rng.getrandbits(64) for _ in range(32)]
        r = compare(code, thumb, regs, cpsr ^ (rng.getrandbits(4) << 28), dregs, 1, code.hex())
        if r is not None:
            tested += 1
            bad += r is False
    print(f"fuzz: {tested} executed, {bad} mismatches")


if __name__ == "__main__":
    main()
