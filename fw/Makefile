# Demo firmware for switch-lle. Needs clang + ld.lld + llvm-objcopy.
#   make            -> build/demo.bin (RCM payload for `switch-lle rcm`)

CC      := clang
LD      := ld.lld
OBJCOPY := llvm-objcopy
BUILD   := build

COMMON_CFLAGS := -Os -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -std=c11 -I.
BPMP_CFLAGS   := --target=armv4t-none-eabi -marm -mfloat-abi=soft $(COMMON_CFLAGS)
A57_CFLAGS    := --target=aarch64-none-elf -march=armv8-a -mgeneral-regs-only -mstrict-align $(COMMON_CFLAGS)

all: $(BUILD)/demo.bin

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

clean:
	rm -rf $(BUILD)

.PHONY: all clean
