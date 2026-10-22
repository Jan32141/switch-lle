#!/bin/sh
# Build (release) and boot Atmosphère from this directory.
# Put your own files in local/: BOOT0.bin, BOOT1.bin, prod.keys,
# firmware/ (the .nca folder), fusee.bin and sd.img (SD card image).
# Extra arguments are passed on, e.g. ./run-atmosphere.sh --stop-on-fatal --trace-svc
cd "$(dirname "$0")" || exit 1
cargo build --release || exit 1
exec target/release/switch-lle rcm local/fusee.bin --sd local/sd.img \
  --boot0 local/BOOT0.bin --boot1 local/BOOT1.bin \
  --nand local/nand --firmware local/firmware --keys local/prod.keys \
  --window --fb-dump screen.png "$@"
