# µBL.  make BOARD=f303-node | make all-boards | make test | make sizes | make regcheck
# A board kept outside boards/ (in the application's repository): BOARD names it, BOARD_DIR points
# at its board.h and board.mk.
BOARD ?= f303-node
BOARD_DIR ?= boards/$(BOARD)
-include $(BOARD_DIR)/board.mk
ifeq ($(FAMILY),sg2002)
# RISC-V (RV64).  Any riscv*-elf GCC that can target rv64 will do; Espressif's (rv32 libraries
# only) does, as µBL needs no library.
TOOLCHAIN ?= $(wildcard $(CURDIR)/../toolchains/riscv32-esp-elf-15.2.0_20251204-aarch64-apple-darwin/bin)
CROSS ?= $(if $(TOOLCHAIN),$(TOOLCHAIN)/riscv32-esp-elf-,riscv64-unknown-elf-)
else
TOOLCHAIN ?= $(wildcard $(CURDIR)/../toolchains/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin)
CROSS ?= $(if $(TOOLCHAIN),$(TOOLCHAIN)/,)arm-none-eabi-
endif
CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size
PYTHON ?= python3
BUILD ?= build/$(BOARD)

CAN_FD ?= 0
FRAME := $(if $(filter 1,$(CAN_FD)),fd,classic)
CPU_gd32e230 := cortex-m23
CPU_f0 := cortex-m0
CPU_f3 := cortex-m4
CPU_f4 := cortex-m4
CPU_g4 := cortex-m4
CPU_h7 := cortex-m7
CPU := $(CPU_$(FAMILY))

ifeq ($(FAMILY),sg2002)
HAL := sg2002
# No gp-relative addressing (-mno-relax, no small data): nothing sets gp, and µBL's two entry
# points run before anything could.
ARCH := -march=rv64imac_zicsr_zifencei -mabi=lp64 -mcmodel=medany -mno-relax -msmall-data-limit=0
ARCH_CFLAGS := -fno-asynchronous-unwind-tables -fno-unwind-tables
LIBGCC :=
HAL_SRCS := src/hal/sg2002/start.S src/hal/sg2002/system.c src/hal/sg2002/park.c \
	src/hal/sg2002/clock.c src/hal/sg2002/flash.c
OUTPUTS := $(BUILD)/fip.bin
else
HAL := stm32
ARCH := -mcpu=$(CPU) -mthumb -mfloat-abi=soft
ARCH_CFLAGS :=
LIBGCC := -lgcc
HAL_SRCS := src/hal/stm32/system.c src/hal/stm32/clock.c src/hal/stm32/gpio.c src/hal/stm32/flash.c \
	src/hal/stm32/bxcan.c src/hal/stm32/fdcan.c src/hal/stm32/uart.c src/hal/stm32/divide.c src/hal/stm32/crc_hw.c
OUTPUTS :=
endif
# The GD32E230 is an Arm part with a HAL of its own and the serial link alone (no USB, no CAN).
ifeq ($(FAMILY),gd32e230)
HAL := gd32e230
HAL_SRCS := src/hal/gd32e230/system.c src/hal/gd32e230/flash.c src/hal/gd32e230/uart.c
LINK_SRCS :=
else
LINK_SRCS := src/hal/usb/usb_cdc.c src/hal/usb/usb_fs.c src/hal/usb/usb_otg.c src/dronecan/$(FRAME)/dronecan.c
endif

INCLUDES := -I$(BOARD_DIR) -Isrc -Isrc/hal/$(HAL) -Isrc/dronecan/$(FRAME) -Iapp
LTO ?= -flto
CFLAGS := $(ARCH) $(ARCH_CFLAGS) -Os -g $(LTO) -std=c11 -ffreestanding -fno-common \
	-ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns -fstack-usage \
	-Wall -Wextra -Wshadow -Wundef -Werror -MMD -MP $(INCLUDES) $(EXTRA_CFLAGS) $(if $(CALLGRAPH),-fcallgraph-info=su)
LDFLAGS := $(ARCH) -Os $(LTO) -nostdlib -nostartfiles -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
	-Wl,-Map=$(BUILD)/mubl.map -T $(BUILD)/mubl.ld

SRCS := src/main.c src/update.c src/image.c src/handoff.c src/crc.c src/util.c src/uart_mux.c \
	src/proto_dronecan.c src/proto_serial.c src/proto_srxl2.c $(HAL_SRCS) $(LINK_SRCS)
OBJS := $(patsubst %.S,$(BUILD)/%.o,$(patsubst %.c,$(BUILD)/%.o,$(SRCS)))

.PHONY: all clean all-boards test test-fast sizes regcheck FORCE

all: $(BUILD)/mubl.bin $(BUILD)/mubl.hex $(OUTPUTS)
	@$(SIZE) $(BUILD)/mubl.elf

# The board directory $(BUILD) was built for. The .d files name the previous board's board.h, so
# when BOARD_DIR changes for the same BUILD this file changes and everything is rebuilt.
$(BUILD)/board-dir: FORCE
	@mkdir -p $(@D)
	@echo '$(abspath $(BOARD_DIR))' | cmp -s - $@ || echo '$(abspath $(BOARD_DIR))' > $@

$(OBJS): $(BUILD)/board-dir

$(BUILD)/mubl.ld: ld/mubl.ld.S $(BOARD_DIR)/board.h src/mubl_config.h src/mubl_defs.h $(BUILD)/board-dir
	@mkdir -p $(@D)
	@$(CC) -E -P -x c -I$(BOARD_DIR) -Isrc $(EXTRA_CFLAGS) $< -o $@

# Each object depends on the headers it includes (the compiler's .d files: board.h, the selected
# frame's generated dronecan.h, ...); before the first build there are none and everything compiles.
$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	@echo "CC $<"
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.S
	@mkdir -p $(@D)
	@echo "AS $<"
	@$(CC) $(CFLAGS) -c $< -o $@

-include $(OBJS:.o=.d)

$(BUILD)/mubl.elf: $(OBJS) $(BUILD)/mubl.ld
	@echo "LD $@"
	@$(CC) $(LDFLAGS) $(OBJS) $(LIBGCC) -o $@

$(BUILD)/mubl.bin: $(BUILD)/mubl.elf
	@$(OBJCOPY) -O binary $< $@

$(BUILD)/mubl.hex: $(BUILD)/mubl.elf
	@$(OBJCOPY) -O ihex $< $@

# SG2002: what the boot ROM loads (from an SD card's fip.bin, or over USB: tools/sg2002_usb_boot.py).
$(BUILD)/fip.bin: $(BUILD)/mubl.bin tools/sg2002_fip.py
	@$(PYTHON) tools/sg2002_fip.py make -o $@ --bl2 $<

BOARDS := $(patsubst boards/%/board.mk,%,$(wildcard boards/*/board.mk))
all-boards:
	@for b in $(BOARDS); do $(MAKE) --no-print-directory BOARD=$$b || exit 1; done
	@$(MAKE) --no-print-directory BOARD=gd32e230-test BOARD_DIR=tests/gd32e230

# Host simulation tests (Python 3, a C compiler; tests/README.md lists what each needs).
test:
	cd tests && $(PYTHON) -m unittest discover -v

sizes:
	$(PYTHON) tools/sizes.py

regcheck:
	$(PYTHON) tests/regcheck/run.py --cc $(CC)

# make -s print-SIZE: a variable's value for this board (tools/sizes.py asks for its size tool).
print-%:
	@echo $($*)

clean:
	rm -rf build
