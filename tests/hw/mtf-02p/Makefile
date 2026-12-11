# Build the MTF-02P SRAM test ELF for mtf load. No application or flash driver is linked.
ROOT := ../../..
TOOLCHAIN ?= $(wildcard $(ROOT)/../toolchains/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin)
CROSS ?= $(if $(TOOLCHAIN),$(TOOLCHAIN)/,)arm-none-eabi-
BOARD := $(ROOT)/boards/mtf-02p
SRC := $(ROOT)/src
HAL := $(SRC)/hal/gd32e230
SRCS := main.c $(HAL)/system.c $(HAL)/uart.c
HEADERS := $(BOARD)/board.h $(HAL)/gd32e230.h $(SRC)/hal/hal.h $(SRC)/mubl.h $(SRC)/mubl_config.h $(SRC)/mubl_defs.h
CFLAGS := -mcpu=cortex-m23 -mthumb -mfloat-abi=soft -Os -g -std=c11 -ffreestanding \
          -ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns -Wall -Wextra -Werror

.PHONY: all clean
all: build/smoke.elf

build/smoke.elf: $(SRCS) $(HEADERS) sram.ld Makefile
	@mkdir -p build
	$(CROSS)gcc $(CFLAGS) -I$(BOARD) -I$(SRC) -nostdlib -Wl,--gc-sections -T sram.ld $(SRCS) -lgcc -o $@

clean:
	rm -rf build
