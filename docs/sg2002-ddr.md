# SG2002 cold DDR bring-up

This is a freestanding C11 implementation for the C906 µBL port. The LicheeRV Nano build selects CV181x, fixed DDR3-1866 x16 and expects 256 MiB at `0x80000000`. The implementation has passed simulated transaction and linked-image tests. Physical board validation is pending.

**Cold boot only.** The BIST engine and alias probe overwrite DRAM. Do not call the driver from a running application, from a DRAM-loaded stage or on a retention or resume path. A stuck status poll or either final BIST failure can stop boot before USB starts. Keep a DDR-disabled image available for recovery.

## Build and boot

In the µBL root, use GNU Make, Python 3 and an RV64-capable bare-metal GCC and binutils. Override `CROSS` with a tool prefix if necessary. No vendor objects, generated build directories or external CSV files are needed for the firmware build.

```sh
make -j4 BOARD=licheervnano
python3 tools/sg2002_fip.py info build/licheervnano/fip.bin
make -j4 BOARD=licheervnano BUILD=build/licheervnano-sram DDR_CFG=none
```

The boot ROM loads `fip.bin`. Use the RISC-V big-core boot setting. For temporary USB download with no bootable card, start with the SRAM-only build, power-cycle back to the ROM for the next image and repeat with DDR enabled.

```sh
python3 tools/sg2002_usb_boot.py build/licheervnano-sram/fip.bin
python3 tools/sg2002_usb_boot.py build/licheervnano/fip.bin
```

Both of those images contain µBL alone. The WIP keeps the application slot at `0x0C008000`, the initial stack and handoff in SRAM, and the big core parked after startup. A small-core reset restarts µBL without training again. No DDR parameter image, Linux loader, change to the image format or application relocation is involved.

### Diagnostic application

The optional diagnostic build includes the WIP SRAM test application. A separate build directory isolates its `MUBL_USB_STAY=0` policy so that an idle USB connection permits automatic application launch. Run these commands in the µBL root.

```sh
make -j4 BOARD=licheervnano BUILD=build/licheervnano-diag EXTRA_CFLAGS=-DMUBL_USB_STAY=0
make -C tests/hw/sg2002-app BOARD=licheervnano GIT_HASH=0
python3 tools/sg2002_fip.py make --bl2 build/licheervnano-diag/mubl.bin \
    --app tests/hw/sg2002-app/build/licheervnano-v1/app.bin -o build/licheervnano-diag/diagnostic.bin
python3 tools/sg2002_fip.py info build/licheervnano-diag/diagnostic.bin
python3 tools/sg2002_usb_boot.py build/licheervnano-diag/diagnostic.bin
```

Wait for the application to enumerate as **mubl test app**. Open its USB CDC port and send single lowercase characters. USB enumeration alone does not show whether DDR passed.

| Key | Action |
| --- | --- |
| `i` | Show the DDR status, usable MiB, raw size exponent, build, PLL rate, vendor, strap words and chip ID. For a matching Nano expect status 1, 256 MiB, exponent 8, build 1866 and rate 1866. |
| `d` | With DDR ready and the big core free, write two complementary address-dependent patterns at the base, power-of-two word offsets and final word. Check readback and restore saved words. The 256 MiB test samples 28 words. Use only with disposable DRAM contents. A fault or alias can defeat restoration. |
| `r` | Restart the small core and recheck the report. No destructive reinitialization runs on this path. |
| `w` | Request a whole-chip reset to return through the ROM. Use a power cycle for a true cold boot. |

### Board configuration

The [Sipeed C906 board configuration](https://github.com/sipeed/LicheeRV-Nano-Build/blob/a4d8622406de75bc35c4e01207f23e9497bff5f0/build/boards/sg200x/sg2002_licheervnano_sd/sg2002_licheervnano_sd_defconfig#L1-L4) selects fixed DDR3-1866. The [board memory map](https://github.com/sipeed/LicheeRV-Nano-Build/blob/a4d8622406de75bc35c4e01207f23e9497bff5f0/build/boards/sg200x/sg2002_licheervnano_sd/memmap.py#L12-L13) specifies the base and capacity. Verify the actual silicon, pins, memory part, operating point and board revision before booting. The 128 MiB worked example in the handoff is a synthetic case.

Set `DDR_PLATFORM` and `DDR_CFG` in the board's `board.mk`. For a custom board, set `MUBL_SG2002_DDR_EXPECTED_MIB` in its `board.h` to enforce the board's capacity. An SG2002 board with no configuration defaults to DDR off. Changing the DDR selection in the same build directory triggers recompilation. Use separate build directories for other flag changes.

| DDR_CFG | DDR_BUILD | Family | Selection |
| --- | ---: | --- | --- |
| `none` or empty | 0 | both | No DDR MMIO |
| `ddr_auto_x16` | 1 | both | DDR2-1333 or DDR3-1866 based on decoded vendor |
| `ddr2_1333_x16` | 1333 | both | Fixed DDR2 |
| `ddr3_1600_x16` | 1600 | cv181x | Fixed DDR3 |
| `ddr3_1866_x16` | 1866 | both | Fixed DDR3, Nano default |
| `ddr3_2133_x16` | 2133 | both | Fixed DDR3 |

The family values are `cv180x` and `cv181x`, compiled as `DDR_FAMILY=180` and `181`. Other profiles are provided for the handoff tests and board ports. The Nano clock, ROM, reset and pin integration is specific to SG2002. A successful software test of another profile does not qualify it on this board. Auto cannot distinguish external DDR2 on package J. Select a matching fixed build for that device.

## Integration and failure behavior

1. `src/hal/sg2002/start.S` enters `sg2002_big_main` on the park stack. With D-cache disabled, the big core asserts small-core reset, clears the park record and calls `sg2002_ddr_boot` before `sg2002_clock_init`. The design assumes the normal ROM power, reset, pad and reference-clock state, a 25 MHz time CSR and no concurrent DRAM clients. Custom boot paths must quiesce other masters.
2. `ddr/init.c` reads the straps and eFuse, resolves external packages, publishes the chip ID and keeps the PLL rate separate from the compiled timing profile. It handles both locks, DFI, calibration and reset holds. `ddr/internal.h` uses volatile 32-bit device accesses, RISC-V fences and wrap-safe timer samples. The second lock requests a zero-tick delay even on its final read.
3. `ddr/vectors.c` applies the ordered controller and PHY data in `vectors.inc`, including reset and QoS boundaries, pin overrides and patches. The compiler selects the relevant vectors from the 46 source sequences. The full-mask patches still read the target. The Etron addition uses the live word and wraps at 32 bits.
4. `ddr/train.c` implements the test engine, power and port transitions, CA parking, MR and MPR operations, write leveling, read gate, DQ+DM, DQ, DM, read leveling and the descending read-valid sweep. Both lanes take the lane 0 template. The five intermediate PRBS failures drain the error registers and continue. The first failed sweep trial determines the final tap.
5. `ddr/finish.c` runs the DDR3 alias probe or selects the DDR2 fixed capacity, publishes the exponent, updates timing and mapping, toggles refresh, gates clocks and checks final PRBS then SRAM. Either final failure disables BIST and loops permanently. Only successful tests allow AXI monitor startup. All polls are unbounded. The optional indeterminate FASTBOOT0 variant, spread spectrum and interactive scans are outside the specified baseline.
6. The big core records the result, configures system PLLs and releases the small core. A rejected type or size leaves the loader and SRAM application usable. A terminal wait never releases the small core. The WIP watchdog on the small core cannot recover an earlier hang.

The checked board entry uses caller-owned SRAM for `sg2002_ddr_info_t`. Unknown vendors and generation conflicts stop immediately after the two reads and chip ID write. A completed sequence with invalid width fields, a non-x16 result or an exponent outside 6 through 10 yields a geometry error. The driver guards reserved shifts, skips undefined timing rows and keeps the refresh toggle. The board then enforces its own capacity. These rules prevent unsupported results, including the no-alias probe limit, from becoming application memory.

For exact offline comparisons, `sg2002_ddr_init()` runs the same engine without the board checks. It follows the synthetic mismatch and unknown cases and returns zero on ordinary completion and stub builds. Keep these cases offline. The Nano calls the checked entry. Its build discards the unused comparison entry at link time.

## Use DDR from an application

The existing first 88 bytes of the job and fault record are unchanged. A versioned `DDR1` extension at offset 88 holds status, raw inputs, chip ID, vendor, build, effective rate and size word. The full record occupies 128 bytes of the 4 KiB park block. Keep this block and the µBL code reserved. Read the record with caches off, or keep it uncached.

| Status | Application behavior |
| ---: | --- |
| 0 | DDR disabled. Stay in SRAM. |
| 1 | Both final tests passed and the device met the board checks. Use the reported size. |
| 2 | Vendor unknown or incompatible with the build. Stay in SRAM. |
| 3 | Unsupported geometry or unexpected board capacity. Stay in SRAM. |

Include the board header before `mubl_sg2002.h`. Use the size helper before the first access. A missing record or any unavailable state returns zero. The raw size register alone cannot establish readiness.

```c
#include "board.h"
#include "mubl_sg2002.h"

bool ddr_range(uintptr_t* base, uint64_t* length)
{
    *length = mubl_sg2002_ddr_size();
    *base = *length ? (uintptr_t)MUBL_SG2002_DDR_BASE : 0;
    return *length != 0;
}
```

Keep startup, the initial stack, zero-initialized objects and the descriptor in SRAM until the status has been checked. Reserve any application, DMA or shared regions before passing the remaining range to an allocator. If an application enables D-cache, it must manage inter-core and DMA coherency. The bootloader does not set up an MMU, allocator or a DRAM-linked application.

## Reproduce the tests

Place the extracted handoff in `../DDR-handoff` or supply its location. Python 3.8+ and a native C compiler suffice for the first test.

```sh
make test-ddr DDR_HANDOFF=../DDR-handoff
python3 tests/sg2002-ddr/run.py ../DDR-handoff 181-auto-v03 --opt s --capture build/ddr
python3 ../DDR-handoff/check_trace.py compare ../DDR-handoff/traces/181-auto-v03.csv build/ddr/Os/181-auto-v03.csv
```

The host driver receives only ordered read pairs. The harness compares every read and write, validates delay samples including counter wrap, checks return versus permanent halt under an external deadline, and exercises a stuck PLL and both stubs. It also checks the board entry separately. Firmware never reads a trace.

The checked-in tables are reproducible. To regenerate deliberately, run `python3 tools/sg2002_ddr_vectors.py ../DDR-handoff/vectors`. Add `--check` to compare without writing. The generator checks the index, operation kinds, masks, sizes and alignment.

For linked-image execution, use the RISC-V toolchain plus Python packages `unicorn` and `pyelftools` (tested with 2.1.4 and 0.33). Run just the default build or the complete software matrix.

```sh
python3 tests/sg2002-ddr/rv64.py build/licheervnano ../DDR-handoff
sh tests/sg2002-ddr/matrix.sh ../DDR-handoff
```

Unicorn executes the linked big-core instructions with a simulated time CSR, mocked register responses and hooks for the T-Head cache operations. It maps only the bootloader, park block and device regions and checks 32-bit transactions, terminal failures, status publication and small-core release. This is a software test.

## Hardware acceptance

Before relying on DDR, record the exact board revision, reset source, rail state, clock source, decoded device and measured size. Compare a cold start with a trusted boot on that board. Check the 200 µs and 20 µs holds, lock and DFI transitions, port restoration and first use of DRAM. Differences in poll counts between physical runs are possible. Compare software using the same read responses. Keep any capture in SRAM or on external equipment.

Repeat cold power cycles and small-core resets. Run full-range address and data-pattern tests from independent SRAM code on disposable memory, including the upper address boundary and representative voltage and temperature corners. The USB sparse check is a first check only.
