#!/bin/sh
# Check switch-lle's BootROM with a BOOT0 signed by a fresh test key:
# both byte orders boot, a tampered BCT / bootloader / fuse hash stops.
# Needs clang, ld.lld, llvm-objcopy and python3 with "cryptography";
# run from the repository after building target/dist/switch-lle.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
emu=${EMU:-$here/../../../target/dist/switch-lle}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
clang --target=armv4t-none-eabi -marm -c "$here/bl.S" -o bl.o
ld.lld -Ttext=0x40010000 bl.o -o bl.elf
llvm-objcopy -O binary bl.elf bl.bin
fail=0
check() {  # name, image, expected text, [extra options]
    name=$1 img=$2 want=$3
    shift 3
    if timeout 120 "$emu" bootrom builtin --boot0 "$img" --max-instr 300000000 "$@" 2>&1 | grep -q "$want"; then
        echo "ok   $name"
    else
        echo "FAIL $name (wanted: $want)"
        fail=1
    fi
}
for v in "be none" "le none" "be bct" "be bl"; do
    set -- $v
    python3 -I "$here/mk.py" "$1" "$2" "boot0_$1_$2.bin"
done
check "big-endian boots" boot0_be_none.bin "TEST BOOTLOADER RUNNING"
check "little-endian boots" boot0_le_none.bin "TEST BOOTLOADER RUNNING"
check "tampered BCT stops" boot0_be_bct.bin "no valid BCT"
check "tampered bootloader stops" boot0_be_bl.bin "no valid bootloader"
check "wrong fuse hash stops" boot0_be_none.bin "does not match FUSE_PUBLIC_KEY" --fuse 0x164=0x12345678
exit $fail
