# SG2002 DDR Training

On a cold boot, µBL initializes and trains DDR memory on the SG2002 and publishes the result to
the application through the park block. On the Sipeed LicheeRV Nano, this configures the 256 MiB
in-package DDR3 at `0x80000000` for 1866 MT/s. The DDR driver resides in `src/hal/sg2002/ddr/`,
and bootloader integration is in `src/hal/sg2002/park.c`.

## Provenance and Register Scope

`src/hal/sg2002/ddr/` implements the register initialization and training sequence corresponding to
Sophgo's FSBL (`5a80c127cf614dea7f534d5b5352886a1c720d37` on `sg200x-dev`), written from an
external register-behavior specification and register tables rather than from the FSBL source.
`src/hal/sg2002/ddr/vectors.inc` is generated from the reference CSV tables by
`tools/sg2002_ddr_vectors.py`. Those register tables and the external reference traces retain their
original provenance and must be reviewed for redistribution rights before public release. Reference
traces are not checked into this repository.

The driver does not write any eFuses. It reads one eFuse shadow register (`0x03050108`, memory
configuration) and the bootstrap register (`0x03000004`). Outside the DDR register space
(`0x08000000`–`0x08010FFF`), it writes only:

- `0x0300008C` and `0x03000088`: scratch registers recording chip ID and delay ticks.
- `0x030001D8` and `0x030001DC`: DDR QoS configuration.
- `0x03002950`–`0x0300295C`: DDR PLL synthesizer registers.

## Cold-Boot Sequence

The boot ROM loads µBL into TPU SRAM and starts execution on the big C906 (`start.S`,
`sg2002_big_main` in `park.c`):

1. Disables the big core's data cache and initializes system PLLs and dividers (`sg2002_clock_init`).
2. Clears the park block and marks the DDR status as `TRAINING` (or `OFF` when `DDR_CFG=none`).
3. Releases the small C906 from reset so µBL starts executing on it.
4. Executes DDR initialization and training (`sg2002_ddr_boot`) and writes the outcome to the park
   block. If the application region is in DDR and an application is staged in SRAM, copies the
   staged image to DDR before setting status to `READY`.
5. Enters the big-core job dispatch loop (`app/mubl_sg2002.h`).

Small-core startup proceeds concurrently with DDR training. Unrecognized memory types, geometry
mismatches, and BIST failures are recorded in the park block. Hardware status polls inside the
driver give up after 10 million reads (`DDR_POLL_LIMIT`) and training carries on, so the size probe
and the final BIST decide the outcome; a final BIST that does not finish counts as failed. Until
then the big core remains in `TRAINING` and does not accept jobs, while µBL remains responsive on
the small core. Subsequent small-core resets (`hal_reset`) bypass this cold-boot sequence and
preserve DDR contents and the park-block record.

The bootloader integration departs from the FSBL reference sequence in three ways:

- **Status polls are bounded.** The reference polls without a limit.
- **System clocks are configured before DDR training.** Setting system PLLs first allows the small
  C906 to start immediately. DDR uses its own PLL, whose synthesizer `sg2002_clock_init` does not
  modify; only CPU and bus clocks differ during training.
- **Final BIST failures return an error status.** Whereas `sg2002_ddr_init` (used for trace
  verification) halts permanently on a failed final PRBS or SRAM BIST, `sg2002_ddr_boot` disables
  BIST, skips starting the AXI monitors, and returns `SG2002_DDR_TEST_FAILED` so µBL can report the
  failure and park the big core.

## Application Interface

`app/mubl_sg2002.h` defines the DDR record immediately after the job and fault fields of
`mubl_sg2002_park_t` (bytes 88–127 of the park block).

| Value | Constant | Meaning |
| ---: | --- | --- |
| 0 | `MUBL_SG2002_DDR_OFF` | Built without DDR support (`DDR_CFG=none`) |
| 1 | `MUBL_SG2002_DDR_READY` | Trained, final BIST passed, and size matches board configuration |
| 2 | `MUBL_SG2002_DDR_TYPE_ERROR` | eFuse/strap memory type is incompatible with the selected build profile |
| 3 | `MUBL_SG2002_DDR_SIZE_ERROR` | No valid x16 geometry, or probed size does not match `MUBL_SG2002_DDR_EXPECTED_MIB` |
| 4 | `MUBL_SG2002_DDR_TRAINING` | Big core is currently executing DDR training |
| 5 | `MUBL_SG2002_DDR_TEST_ERROR` | Final PRBS or SRAM BIST failed or did not finish |
| 6 | `MUBL_SG2002_DDR_TRAPPED` | Big core took an exception during training (`mcause`, `mepc`, `mtval` populated) |

Define `MUBL_SG2002_PARK_ADDR` (from `board.h`) before including `app/mubl_sg2002.h`. Use
`mubl_sg2002_ddr_status()` to query status and `mubl_sg2002_ddr_size()` to retrieve usable DDR size
in bytes at `MUBL_SG2002_DDR_BASE` (returns 0 unless status is `READY`). Once status leaves
`TRAINING`, the remaining fields are immutable: raw strap and eFuse words, decoded vendor and chip
ID, build profile (`ddr_build`), trained PLL rate in MT/s, probed size exponent (`log2 MiB`), and
training duration (`ddr_ticks` at 25 MHz).

On boards where the application executes from SRAM and starts before training finishes, poll the
status with a timeout:

```c
#include "board.h" /* MUBL_SG2002_PARK_ADDR */
#include "mubl_sg2002.h"

uint32_t s;
const uint32_t start = now_ms();
while ((s = mubl_sg2002_ddr_status()) == MUBL_SG2002_DDR_TRAINING && now_ms() - start < 100) {
}
const uint64_t bytes = mubl_sg2002_ddr_size();
```

On the LicheeRV Nano (`boards/licheervnano/board.h`), the application executes from DDR, so µBL
waits for training to finish (up to 200 ms) before checking or starting the application. Both cores
leave their data caches disabled; any application that enables caching or assigns DDR buffers to a
DMA engine must manage cache coherency explicitly.

## Build Configuration

Set `DDR_PLATFORM` (`cv180x` or `cv181x`; SG2002 is `cv181x`) and `DDR_CFG` in `board.mk`. The
LicheeRV Nano defaults to `cv181x` and `ddr3_1866_x16`.

```sh
make BOARD=licheervnano                                              # DDR3-1866
make BOARD=licheervnano BUILD=build/licheervnano-sram DDR_CFG=none   # DDR disabled
```

| `DDR_CFG` | `DDR_BUILD` | Families | Profile |
| --- | ---: | --- | --- |
| `none` or empty | 0 | both | DDR disabled; no DDR registers accessed |
| `ddr_auto_x16` | 1 | both | DDR2-1333 or DDR3-1866 selected from eFuse vendor |
| `ddr2_1333_x16` | 1333 | both | DDR2-1333 |
| `ddr3_1600_x16` | 1600 | `cv181x` only | DDR3-1600 |
| `ddr3_1866_x16` | 1866 | both | DDR3-1866 (LicheeRV Nano) |
| `ddr3_2133_x16` | 2133 | both | DDR3-2133 |

Only `cv181x` with `ddr3_1866_x16` has been verified on hardware; all other profiles are verified
against host reference traces and emulation only. `ddr_auto_x16` cannot distinguish external DDR2
on package J from DDR3; use an explicit profile on such boards. Set `MUBL_SG2002_DDR_EXPECTED_MIB`
in `board.h` to enforce an exact size check, or omit it to accept any valid probed size. Changing
`DDR_CFG` triggers a rebuild of all objects in the build directory.

With DDR enabled on `licheervnano`, `mubl.bin` is 19,832 bytes versus 10,960 bytes with
`DDR_CFG=none` (an ~8.7 KiB increase within the 32 KiB BL2 budget). The DDR driver uses no `.data`
or `.bss` sections (allowing the small core to initialize `.data`/`.bss` concurrently) and requires
at most 224 bytes of big-core stack (measured via GCC stack-usage output without LTO).

## Verification

- **Host trace comparison.** `make test-ddr DDR_HANDOFF=/path/to/DDR-handoff` verifies
  `vectors.inc` against the reference CSVs (`tools/sg2002_ddr_vectors.py --check`) and runs
  `tests/sg2002-ddr/run.py` at `-O0` and `-Os`. Every read, write, access width, 32-bit timer-wrap
  delay, disabled stub, and `sg2002_ddr_boot` status code is compared against all 218 reference
  traces (220,279 bus events: 156 successes, 57 unsupported types, 3 geometry errors, and 2 failed
  final tests). Traces edited to stall the PLL lock or a final BIST check that polls give up and
  that an unfinished BIST is a failure.
- **RV64 emulation.** `tests/sg2002-ddr/rv64.py <build_dir> <handoff_dir>` executes the linked BL2
  image in Unicorn (`unicorn >= 2.1`, `pyelftools`) to verify clock setup, small-core release,
  ordered DDR MMIO accesses, park-block publication, and conditional staged-application copying.
  `tests/sg2002-ddr/matrix.sh` runs all 11 platform/profile builds (218 emulated boots, 166,891
  DDR accesses). Note that Unicorn's JIT requires execution outside restrictive macOS sandboxes.
- **Hardware testing.** `tests/hw/sg2002-app` displays the DDR record (`i`) and provides sparse
  address/data verification (`d`), full big-core address/complement write-and-readback (`D`), and
  read-only pattern verification (`V`). On a Sipeed LicheeRV Nano (`DDR_CFG=ddr3_1866_x16`), cold
  boots from power-on and watchdog resets trained 256 MiB DDR3-1866 (eFuse vendor 2, chip ID
  `0x1812C`) in ~6 ms, full 256 MiB read-back passed without error (~86 MiB/s uncached), small-core
  restarts preserved DDR contents without retraining, and chip resets retrained DDR.

Untested configurations: other boards and memory parts, temperature/voltage corners, and hardware
memory-failure paths.
