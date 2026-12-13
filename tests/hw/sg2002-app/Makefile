# Test application for the SG2002 bootloader board: it runs on the small C906 from the board's
# application region (the DDR on the LicheeRV Nano), brings up
# USB with µBL's own driver (product "mubl test app"), measures both cores' clocks and runs jobs on
# the big core through µBL's park block.
#   make [BOARD=licheervnano] [APP_VERSION=n]  -> build/<board>-v<n>/app.{bin,apj}
ROOT := ../../..
BOARD ?= licheervnano
TOOLCHAIN ?= $(wildcard $(ROOT)/../toolchains/riscv32-esp-elf-15.2.0_20251204-aarch64-apple-darwin/bin)
CROSS ?= $(if $(TOOLCHAIN),$(TOOLCHAIN)/riscv32-esp-elf-,riscv64-unknown-elf-)
APP_VERSION ?= 1
GIT_HASH ?= 0x$(shell git -C $(ROOT) rev-parse --short=8 HEAD 2>/dev/null || echo 00000000)
BUILD := build/$(BOARD)-v$(APP_VERSION)
DEFS := -DMUBL_TEST_BOARD='"$(ROOT)/boards/$(BOARD)/board.h"' -DAPP_VERSION=$(APP_VERSION) -DGIT_HASH=$(GIT_HASH)
INCLUDES := -I. -I$(ROOT)/src -I$(ROOT)/src/hal/sg2002 -I$(ROOT)/src/dronecan/classic -I$(ROOT)/app
SRCS := start.S app.c $(ROOT)/src/hal/usb/usb_cdc.c $(ROOT)/src/hal/usb/usb_otg.c $(ROOT)/src/hal/usb/usb_fs.c \
	$(ROOT)/src/hal/sg2002/system.c $(ROOT)/src/util.c
ARCH := -march=rv64imac_zicsr_zifencei -mabi=lp64 -mcmodel=medany -mno-relax -msmall-data-limit=0
CFLAGS := $(ARCH) -Os -g -std=c11 -ffreestanding -fno-tree-loop-distribute-patterns -fno-asynchronous-unwind-tables \
	-ffunction-sections -fdata-sections -Wall -Wextra -Werror $(INCLUDES) $(DEFS)
BOARD_ID = $(shell printf 'MUBL_BOARD_ID\n' | $(CROSS)gcc -E -P -x c $(INCLUDES) $(DEFS) -include board.h \
	-include mubl_config.h - | tail -1)

all: $(BUILD)/app.apj

$(BUILD)/app.ld: app.ld.S board.h
	@mkdir -p $(BUILD)
	$(CROSS)gcc -E -P -x c $(INCLUDES) $(DEFS) $< -o $@

$(BUILD)/app.elf: $(SRCS) $(BUILD)/app.ld board.h $(ROOT)/app/mubl_app.h $(ROOT)/app/mubl_sg2002.h $(ROOT)/boards/$(BOARD)/board.h
	$(CROSS)gcc $(CFLAGS) -nostdlib -nostartfiles -Wl,--gc-sections -Wl,--no-warn-rwx-segments -T $(BUILD)/app.ld $(SRCS) -o $@

$(BUILD)/app.bin: $(BUILD)/app.elf
	$(CROSS)objcopy -O binary $< $@
	python3 $(ROOT)/tools/mubl_image.py stamp $@

$(BUILD)/app.apj: $(BUILD)/app.bin
	python3 $(ROOT)/tools/mubl_image.py apj $< --board-id $(BOARD_ID) -o $@

clean:
	rm -rf build
