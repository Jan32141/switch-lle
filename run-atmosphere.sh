#!/bin/sh
# Build (release) and boot Atmosphère from this directory.
# Put your own files in local/: BOOT0.bin, BOOT1.bin, prod.keys,
# fusee.bin and sd.img (SD card image), and either
#   - a rawnand dump: local/rawnand.bin, or hekate's split rawnand.bin.00,
#     .01, ... (in local/ or in a local/rawnand/ folder), or
#   - nand/ + firmware/ (the .nca folder) to build a virtual eMMC.
# Optional: local/fuse_cached.bin (hekate's fuse dump) for the console's
# real fuses, needed for non-retail (dev) units; without it the emulator
# uses retail Erista fuses. Keys: local/prod.keys, or local/dev.keys on a
# dev unit.
# Extra arguments are passed on, e.g. ./run-atmosphere.sh --stop-on-fatal --trace-svc
cd "$(dirname "$0")" || exit 1
cargo build --release || exit 1
if [ -e local/rawnand.bin ]; then
  emmc="--rawnand local/rawnand.bin"
elif [ -e local/rawnand.bin.00 ]; then
  emmc="--rawnand local/rawnand.bin.00"
elif [ -d local/rawnand ]; then
  emmc="--rawnand local/rawnand"
else
  emmc="--nand local/nand --firmware local/firmware"
fi
keys=local/prod.keys
[ -e "$keys" ] || keys=local/dev.keys
fuses=""
[ -e local/fuse_cached.bin ] && fuses="--fuses local/fuse_cached.bin"
# Dev keys without a fuse dump: tell the emulator it is a dev unit.
[ -z "$fuses" ] && [ "$keys" = local/dev.keys ] && fuses="--dev"
# shellcheck disable=SC2086
exec target/release/switch-lle rcm local/fusee.bin --sd local/sd.img \
  --boot0 local/BOOT0.bin --boot1 local/BOOT1.bin $emmc $fuses \
  --keys "$keys" --window --fb-dump screen.png "$@"
