# lleix: a small Unix-like system for the Tegra X1. Needs clang, ld.lld,
# llvm-objcopy and python3.
#   make        -> build/lleix.bin (RCM payload: switch-lle rcm build/lleix.bin --serial)

CC      := clang
LD      := ld.lld
OBJCOPY := llvm-objcopy
B       := build

COMMON := -O2 -ffreestanding -fno-builtin -nostdlib -Wall -Wextra -std=c11 -fno-stack-protector
A64    := --target=aarch64-none-elf -march=armv8-a -mgeneral-regs-only -mstrict-align $(COMMON)
BPMP   := --target=armv4t-none-eabi -marm -mfloat-abi=soft -Os -ffreestanding -fno-builtin -nostdlib -Wall -std=c11

KOBJS := start main mm klib proc exec trap console fs file syscall procfs freebsd fb
UPROGS := init sh echo cat ls wc ps gfx misc
MISC := uname uptime free pwd rm sleep kill poweroff reboot touch

all: $(B)/lleix.bin

$(B) $(B)/user $(B)/kernel:
	mkdir -p $@

# ---- user programs
$(B)/user/%.o: user/%.c user/ulib.h kernel/syscall.h | $(B)/user
	$(CC) $(A64) -c -o $@ $<
$(B)/user/crt0.o: user/crt0.S | $(B)/user
	$(CC) $(A64) -c -o $@ $<
$(B)/user/%.elf: $(B)/user/crt0.o $(B)/user/%.o $(B)/user/ulib.o user/user.ld
	$(LD) -T user/user.ld -z max-page-size=4096 -s -o $@ $(B)/user/crt0.o $(B)/user/$*.o $(B)/user/ulib.o

$(B)/initrd.img: tools/mkfs.py $(foreach p,$(UPROGS),$(B)/user/$(p).elf) files/etc/motd files/etc/hostname
	python3 tools/mkfs.py $@ \
		$(foreach p,$(filter-out misc,$(UPROGS)),bin/$(p)=$(B)/user/$(p).elf) \
		$(foreach p,$(MISC),bin/$(p)=$(B)/user/misc.elf) \
		etc/motd=files/etc/motd etc/hostname=files/etc/hostname tmp/.keep=files/tmp.keep

# ---- kernel
$(B)/kernel/%.o: kernel/%.c kernel/kernel.h kernel/syscall.h | $(B)/kernel
	$(CC) $(A64) -c -o $@ $<
$(B)/kernel/start.o: kernel/start.S | $(B)/kernel
	$(CC) $(A64) -c -o $@ $<
$(B)/kernel/lib.o: ../fw/common/lib.c ../fw/common/regs.h | $(B)/kernel
	$(CC) $(A64) -c -o $@ $<
$(B)/kernel/initrd.o: kernel/initrd.S $(B)/initrd.img | $(B)/kernel
	$(CC) $(A64) -DINITRD='"$(B)/initrd.img"' -c -o $@ $<
$(B)/kernel.bin: $(foreach o,$(KOBJS) lib initrd,$(B)/kernel/$(o).o) kernel/kernel.ld
	$(LD) -T kernel/kernel.ld -o $(B)/kernel.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(B)/kernel.elf $@
$(B)/kernel.lz: $(B)/kernel.bin tools/lzpack.py
	python3 tools/lzpack.py $< $@

# ---- BPMP stage (the RCM payload)
$(B)/boot-start.o: ../fw/bpmp/start.S $(B)/kernel.lz | $(B)
	$(CC) $(BPMP) -DA57_BLOB='"$(B)/kernel.lz"' -c -o $@ $<
$(B)/boot-loader.o: boot/loader.c ../fw/common/regs.h | $(B)
	$(CC) $(BPMP) -c -o $@ $<
$(B)/boot-lib.o: ../fw/common/lib.c ../fw/common/regs.h | $(B)
	$(CC) $(BPMP) -c -o $@ $<
$(B)/lleix.bin: $(B)/boot-start.o $(B)/boot-loader.o $(B)/boot-lib.o ../fw/bpmp/link.ld
	$(LD) -T ../fw/bpmp/link.ld -o $(B)/lleix.elf $(filter %.o,$^)
	$(OBJCOPY) -O binary $(B)/lleix.elf $@

# A second archive with BusyBox (a static AArch64 binary you provide):
#   make busybox BUSYBOX=/path/to/busybox
#   switch-lle rcm build/lleix.bin --load build/busybox.img@0xa0000000 --serial
busybox: $(B)/busybox.img
$(B)/busybox.img: tools/mkbusybox.py $(BUSYBOX) | $(B)
	@test -n "$(BUSYBOX)" || { echo "set BUSYBOX=/path/to/a/static/aarch64/busybox"; exit 1; }
	python3 tools/mkbusybox.py $(BUSYBOX) $@

clean:
	rm -rf $(B)

.PHONY: all clean busybox
