# Demo firmware for switch-lle. Needs clang + ld.lld + llvm-objcopy.
#   make            -> build/demo.bin (RCM payload for `switch-lle rcm`)

CC      := clang
LD      := ld.lld
OBJCOPY := llvm-objcopy
BUILD   := build

COMMON_CFLAGS := -Os -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -std=c11 -I.
BPMP_CFLAGS   := --target=armv4t-none-eabi -marm -mfloat-abi=soft $(COMMON_CFLAGS)
A57_CFLAGS    := --target=aarch64-none-elf -march=armv8-a -mgeneral-regs-only -mstrict-align $(COMMON_CFLAGS)

all: $(BUILD)/demo.bin $(BUILD)/bootrom.bin

# switch-lle's own BootROM (bootrom/): `switch-lle bootrom build/bootrom.bin`
bootrom: $(BUILD)/bootrom.bin

# Benchmark: build/bench.bin (see bench/)
bench: $(BUILD)/bench.bin
# make bench BENCH_FLAGS=-DPHASES=0x20: only phase 6 (rebuild with -B)

$(BUILD):
	mkdir -p $@

$(BUILD)/a57-%.o: a57/%.c common/regs.h | $(BUILD)
	$(CC) $(A57_CFLAGS) -c -o $@ $<
$(BUILD)/a57-start.o: a57/start.S | $(BUILD)
	$(CC) $(A57_CFLAGS) -c -o $@ $<
$(BUILD)/a57-lib.o: common/lib.c common/regs.h | $(BUILD)
	$(CC) $(A57_CFLAGS) -c -o $@ $<
$(BUILD)/a57.bin: $(BUILD)/a57-start.o $(BUILD)/a57-main.o $(BUILD)/a57-lib.o a57/link.ld
	$(LD) -T a57/link.ld -o $(BUILD)/a57.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(BUILD)/a57.elf $@

$(BUILD)/bpmp-%.o: bpmp/%.c common/regs.h | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -c -o $@ $<
$(BUILD)/bpmp-lib.o: common/lib.c common/regs.h | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -c -o $@ $<
$(BUILD)/bpmp-start.o: bpmp/start.S $(BUILD)/a57.bin | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -DA57_BLOB='"$(BUILD)/a57.bin"' -c -o $@ $<
$(BUILD)/demo.bin: $(BUILD)/bpmp-start.o $(BUILD)/bpmp-main.o $(BUILD)/bpmp-lib.o bpmp/link.ld
	$(LD) -T bpmp/link.ld -o $(BUILD)/demo.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(BUILD)/demo.elf $@

# The benchmark's A57 image: kernel at EL1, workload at EL0 (with SIMD).
$(BUILD)/bench-start.o: bench/start.S | $(BUILD)
	$(CC) $(A57_CFLAGS) -c -o $@ $<
$(BUILD)/bench-kernel.o: bench/kernel.c common/regs.h | $(BUILD)
	$(CC) $(A57_CFLAGS) -c -o $@ $<
$(BUILD)/bench-user.o: bench/user.c | $(BUILD)
	$(CC) --target=aarch64-none-elf -march=armv8-a -O2 -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -std=c11 $(BENCH_FLAGS) -c -o $@ $<
$(BUILD)/bench-a57.bin: $(BUILD)/bench-start.o $(BUILD)/bench-kernel.o $(BUILD)/bench-user.o $(BUILD)/a57-lib.o bench/link.ld
	$(LD) -T bench/link.ld -o $(BUILD)/bench-a57.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(BUILD)/bench-a57.elf $@
$(BUILD)/bpmp-start-bench.o: bpmp/start.S $(BUILD)/bench-a57.bin | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -DA57_BLOB='"$(BUILD)/bench-a57.bin"' -c -o $@ $<
$(BUILD)/bench.bin: $(BUILD)/bpmp-start-bench.o $(BUILD)/bpmp-main.o $(BUILD)/bpmp-lib.o bpmp/link.ld
	$(LD) -T bpmp/link.ld -o $(BUILD)/bench.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(BUILD)/bench.elf $@

clean:
	rm -rf $(BUILD)

.PHONY: bench all clean

$(BUILD)/rom-%.o: bootrom/%.c common/regs.h | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -c -o $@ $<
$(BUILD)/rom-start.o: bootrom/start.S | $(BUILD)
	$(CC) $(BPMP_CFLAGS) -c -o $@ $<
$(BUILD)/bootrom.bin: $(BUILD)/rom-start.o $(BUILD)/rom-main.o $(BUILD)/rom-rcm.o $(BUILD)/bpmp-lib.o bootrom/link.ld
	$(LD) -T bootrom/link.ld -o $(BUILD)/bootrom.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary -j .text -j .rodata $(BUILD)/bootrom.elf $@
	cp $@ bootrom/bootrom.bin   # embedded in the emulator (bootrom builtin)
