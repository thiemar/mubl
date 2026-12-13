# µBL

A small, freestanding C bootloader for STM32, GD32E230 and the Sophgo SG2002. STM32F0, F3, F4, G4 and H7 boards
offer **USB**, **serial**, **DroneCAN**, and **Spektrum SRXL2** according to their board configuration.
The GD32E230 port provides serial updates over USART0, and the SG2002 port (RISC-V, running from SRAM
and training the DDR: see [SG2002](#sg2002)) updates over USB. µBL descends from [thiemar/bootloader](https://github.com/thiemar/bootloader) and uses
[sfwa-dronecan](https://github.com/sfwa/dronecan)'s bootloader profile for the standard DroneCAN wire format.

Serial and USB use the **PX4/ArduPilot serial bootloader protocol** so existing tools can be used without modification.

The host simulation covers the bootloader above the register level, including
ArduPilot's `uploader.py` over a UART and over simulated USB, sfwa-dronecan's `FirmwareUpdater`,
Spektrum's reference SRXL2 code, µCAN's USB driver tests, power loss injected at every flash
operation of an update, and sanitizer-checked fuzzing of all four links. The STM32 code builds for every example board and its register definitions are
checked against ST's CMSIS headers. USB updates have run on the
STM32H735G-DK (`h735g-dk`), a TBS Lucid H7 (`tbs-lucid-h7`, which boots stock ArduCopter), a
Mateksys mR24-30 (`matek-mr24-30`) and a Sipeed LicheeRV Nano (`licheervnano`, SG2002). See
[Hardware tests](#hardware-tests) for coverage on each board.

## Contents

- [How it boots](#how-it-boots)
- [Links: detection and priority](#links-detection-and-priority)
- [Updating safely](#updating-safely)
- [DroneCAN](#dronecan) · [Serial](#serial) · [USB](#usb) · [SRXL2](#srxl2)
- [Images](#images) · [Handoff](#handoff)
- [Boards and configuration](#boards-and-configuration) · [Adding a part](#adding-a-part) · [SG2002](#sg2002)
- [Building](#building) · [Bring-up](#bring-up-on-a-new-board) · [Size](#size) · [Testing](#testing) · [Limitations](#limitations)

## How it boots

After reset µBL reads the handoff the application may have left, checks the application, starts
its links and polls them.  It starts the application `MUBL_BOOT_DELAY_MS` (default 1 s) after reset unless:

| Stays because | |
| --- | --- |
| no valid application | first word erased; initial SP not in this board's RAM or reset vector not Thumb code in the application region; or a descriptor that fails (size, CRC, board ID, reset vector outside the image it describes) |
| the application asked | handoff request: native, AP_Periph's, or PX4's (below) |
| hold pin | `MUBL_HOLD_PIN` asserted at reset |
| a host started using a link | serial `GET_SYNC` + identify, any SRXL2 update packet, DroneCAN BeginFirmwareUpdate (and GetNodeInfo with `MUBL_DC_HOLD_ON_GETNODEINFO`) |
| boot loop | the application did not confirm `MUBL_MAX_BOOT_ATTEMPTS` boots in a row |
| a USB host is connected | start-of-frame packets within the boot delay (`MUBL_USB_STAY`, on by default); until the host goes away (`MUBL_USB_GONE_MS` without frames: unplugged or suspended), `BOOT` or a reset |

Traffic alone never holds the bootloader: on an aircraft the CAN bus and the SRXL2 receiver are
always talking, and a valid application must still start on time.  An update in progress always
holds it.

Leaving: links stop, peripherals and the GPIO ports used are reset, clocks return to the reset
configuration, the handoff block is written, then VTOR (or on Cortex-M0, a copy of the vectors to
SRAM mapped at address 0), MSP and a jump.  See [app/README.md](app/README.md) for what the
application can rely on.

## Links: detection and priority

A board lists its links in `MUBL_LINK_PRIORITY`, highest first.  At start every link receives at
once.  The serial driver transmits nothing until a host has synced; SRXL2 announces itself only as the
specification requires; DroneCAN transmits nothing until it knows the bitrate (configured, handed
off, or detected from traffic it has received since boot).

| Link | Detected when |
| --- | --- |
| DroneCAN | a frame is received.  Without a configured or handed-off bitrate the controller listens silently (no ACKs) at 1M, 500k, 250k, 125k in turn, moving on at the first protocol error or after `MUBL_CAN_AUTOBAUD_DWELL_MS` of silence |
| serial | a well-formed `GET_SYNC` arrives |
| SRXL2 | a packet with a valid CRC arrives |
| USB | the host sends start-of-frame packets (it has reset the bus after the device attached) |

Priority decides:

- **who transmits first on a shared UART.**  Serial and SRXL2 may share one port (typically the
  single-wire SRXL2 line of an ESC or servo, also used for bench flashing).  Both parsers see every
  byte until one decodes a valid frame and claims the port.  Before that only the higher-priority
  protocol may transmit: with SRXL2 first the device announces itself; with serial first it stays
  silent until polled.  If the two use different baud rates the port alternates between them every
  `MUBL_UART_SLICE_MS` (250 ms), in priority order.
- **which links survive detection** with `MUBL_LINK_EXCLUSIVE`: the first link to find a peer stops
  every link of lower priority (higher ones keep listening).  Without it every link stays up and
  the first to start an update owns it; the others answer "busy" until it ends.
- **start-up order** and poll order.

`MUBL_DETECT_EXTEND_MS` optionally lengthens the boot delay once when a link is first detected.
An application can also name a specific link in its handoff request, which then runs exclusively with the
parameters given (e.g. bitrate, node ID, baud rate, SRXL2 device ID).

## Updating safely

All links drive one update engine (`src/update.c`):

- **Sequential writes, erase on demand.**  Each sector is erased when the first byte for it arrives
  (blank sectors are skipped), so links keep running between erases and small images do not pay for
  a whole-region erase.  The first sector is erased when the update begins, which makes the old
  application unbootable immediately.
- **First block last.**  The first `max(8, programming unit)` bytes (initial SP and reset vector)
  are held in RAM.  When the image is complete, sectors after it that are not blank are erased, the
  image is validated with the held bytes substituted, and only then are they programmed, last unit
  first, so the initial SP is the last thing written.  Every programmed unit is read back.
- **Programming granule** per family: half-words (F0/F3), words (F4), 64-bit ECC double words (G4), 256-bit ECC flash words (H7).
- **ECC.**  On G4 and H7 an interrupted erase or program can leave flash that faults when read (NMI on G4, bus fault on H7).  Image
  checks and CRCs run under `hal_guarded`, which turns that fault into "invalid image" instead of
  a reset loop.

The simulation cuts power at each flash operation of an update over a previous image, leaving the
operation half done (random bits, ECC damage): every one of 12,936 operations on the F0 geometry,
11,255 on F4 and 1,408 on H7 (`MUBL_EXHAUSTIVE=1`; the default run takes 400 per geometry).  In
every case the bootloader afterwards either stays or starts a byte-identical complete image, never
reads damaged flash outside `hal_guarded`, and a fresh update succeeds.

## DroneCAN

Built on sfwa-dronecan's bootloader profile (`dc_tiny`: one reassembly at a time, no queue, no C
library), generated into `src/dronecan/{classic,fd}` by `tools/gen_dronecan.sh`.

- **Node ID**: from the handoff, else `MUBL_CAN_NODE_ID`, else dynamic allocation following rules
  A–E of `uavcan.protocol.dynamic_node_id.Allocation` (randomised request period and follow-up
  delay, preferred ID `MUBL_CAN_PREFERRED_NODE_ID`).
- **Services**: NodeStatus at 1 Hz (MAINTENANCE, SOFTWARE_UPDATE while updating; health WARNING
  without an application, ERROR after a failed update; vendor status = application check result |
  stay reason << 8), GetNodeInfo (version, VCS commit and image CRC from the descriptor; hardware
  version from the board ID; 16-byte unique ID), RestartNode, BeginFirmwareUpdate.
- **Update**: `uavcan.protocol.file.Read`, 256 bytes at a time, one request outstanding, 1 s timeout,
  5 retries; a short read ends the file.  The node boots the image if it validates, otherwise stays
  with health ERROR.  Optional LogMessage on start, success and failure (`MUBL_DC_LOG`).
- **CAN FD** on G4 and H7 (`MUBL_CAN_FD`, optional bit-rate switching with `MUBL_CAN_FD_DATA_BITRATE`, with
  transmitter delay compensation).  FDCAN recovers from bus-off itself; bxCAN uses automatic bus-off
  recovery.
- One interface; hardware filters pass only service frames addressed to the node once it has an ID.

Interoperability: tested against sfwa-dronecan's pydronecan-compatible `CentralizedServer`,
`NodeMonitor`, `FileServer` and `FirmwareUpdater` on its virtual bus.

## Serial

The PX4/ArduPilot bootloader protocol, revision 5, as `uploader.py`, QGroundControl and Mission
Planner use it: `GET_SYNC`, `GET_DEVICE` (BL_REV 5, BOARD_ID, BOARD_REV, FW_SIZE, VEC_AREA,
EXTF_SIZE 0), `CHIP_ERASE`, `PROG_MULTI` (≤ 252 bytes), `GET_CRC`, `GET_OTP`, `GET_SN`, `GET_CHIP`,
`GET_CHIP_DES`, `GET_VERSION`, `SET_BAUD`, `BOOT`.  Erase and program need sync and identify first.
`GET_CRC` covers the region as it will be after `BOOT`; `BOOT` validates the image and answers
FAILED if it does not pass.  ArduPilot's `uploader.py` runs against it unmodified (on a dedicated
port and on a port shared with SRXL2).

## USB

The serial protocol over USB CDC-ACM (`MUBL_USB`, link `MUBL_LINK_USB`): a second instance of the
same protocol, so `uploader.py`, QGroundControl and Mission Planner work through the USB port as
through a UART.  `SET_BAUD` is acknowledged and ignored.  Only one link owns an update at a time.

- **Attach and stay.**  The device attaches when the link starts.  A host that enumerates it within
  the boot delay (hosts reset the bus about 100 ms after attach) keeps the bootloader running while
  it is there; on a charger nothing happens and the application starts on time.  There is no VBUS
  sensing: a host that suspends the bus counts as gone.
- **Leaving.**  `BOOT` is answered, the reply flushed, then the device detaches for
  `MUBL_USB_DETACH_MS` before the application starts, so the host sees a new device; the application
  enumerates its own USB afresh.  An application asks for the bootloader over USB with the handoff
  (link 4), then resets; only USB then runs.
- **Drivers.**  `src/hal/usb/usb_cdc.c` holds the descriptors and requests; `usb_fs.c` drives the
  F0/F3/G4 USB peripheral (ported from µCAN's driver), `usb_otg.c` the OTG core of F4 and H7.  Both are
  polled; the USB interrupt is not used.  Received data is taken only as fast as the protocol
  consumes it, so the host is held off (NAK) while flash is busy.
- **Clocks.**  F0: the crystal's PLL, or HSI48 trimmed by the CRS against the host's frames.  F3, F4:
  the crystal only (USB stays off the bus if it fails).  G4: HSI48 with the CRS.  H7: HSI48 with the CRS, and VDD33USB.
- **IDs.**  `MUBL_USB_VID`/`PID` default to ST's virtual COM port (0483:5740, as µCAN); the
  product string is the board name, the serial number the unique ID.

| Family | Peripheral | Board settings |
| --- | --- | --- |
| F0 (F04x/F07x/F09x) | USB, internal D+ pull-up | none (PA11/PA12 are dedicated) |
| F3 (F302/F303) | USB, no internal pull-up | `MUBL_USB_DM_PIN`/`DP_PIN` (AF14); `MUBL_USB_PULLUP_PIN` for a switched pull-up, otherwise D+ is driven low to detach; `MUBL_F3_USB_PMA_16BIT` on xD/xE |
| F4 | OTG_FS | `MUBL_USB_DM_PIN`/`DP_PIN` (AF10); `MUBL_F4_OTG_VBDEN` on F446/F412-class cores; a system clock whose VCO is a multiple of 48 MHz |
| G4 | USB, internal D+ pull-up | none (PA11/PA12 are dedicated analog USB pads); HSI48 trimmed by the CRS against USB SOF |
| H7 | OTG_HS or OTG_FS, embedded FS PHY | `MUBL_USB_OTG_INSTANCE` (1: OTG_HS, 2: OTG_FS), its pins (AF10 on PA11/PA12, AF12 on PB14/PB15) |

## SRXL2

As a slave device per the Spektrum SRXL2 specification (Rev K): 115200 baud single-wire
half-duplex, listen 50 ms after start, announce with a Handshake every 50 ms for 200 ms if the unit
ID nibble is 0, answer Handshakes addressed to the device, switch to 400000 baud on the master's
broadcast Handshake, return to 115200 and handshake again after 50 ms of master silence.  Replies
wait `MUBL_SRXL2_REPLY_DELAY_US` (two character times).  The device ID is `MUBL_SRXL2_DEVICE_ID` or
from the handoff.

The specification has no firmware-update packet, so µBL adds one (packet type
`MUBL_SRXL2_DFU_TYPE`, 0xB0), master-driven like everything on the bus:

```
master -> device:  A6 B0 len  dest src op seq  data...            CRC16 (XMODEM, big endian)
device -> master:  A6 B0 len  master device op|0x80 seq  status data...  CRC16
op 1 INFO                  -> protocol, app status/format, board ID, region size, versions, VCS, size, UID
op 2 BEGIN  size:4         erases the first sector (without the size: bad request, nothing erased)
op 3 WRITE  offset:4 data  (1-64 bytes) -> next offset:4
op 4 FINISH size:4 crc:4   zlib CRC-32 of the image; validate, make bootable -> app status
op 5 BOOT
```

A request repeating the previous `src, op, seq` gets the previous reply without being executed
again.  `tools/mubl_srxl2.py` is the host side (bus master over a USB-serial adapter wired for
half duplex).

The handshake is checked differentially against Spektrum's reference implementation (which is
public only for slaves): both receive the same master traffic in lockstep and must answer it
byte-for-byte alike.  They differ only where the reference's behaviour depends on how often its host
calls `srxlRun`: it keeps announcing until polled (µBL stops after 200 ms, as the spec allows), and
it answers a master's first poll only on the second.

## Images

`tools/mubl_image.py stamp` fills a descriptor's size and CRCs; `apj` makes a `.apj` for
`uploader.py`.  `MUBL_IMAGE_FORMATS` chooses what boots:

| Format | Signature | Check |
| --- | --- | --- |
| `MUBL_IMG_AP` | `40 a2 e4 f1 64 68 91 06` | ArduPilot/PX4 unsigned: CRC-32 up to the signature and from `version_major` to the end, `board_id == MUBL_BOARD_ID` |
| `MUBL_IMG_LEGACY` | `APDesc00` | thiemar/early PX4: CRC-64-WE of the whole image with the CRC field zero |
| `MUBL_IMG_RAW` | none | initial SP and reset vector only |

Every format also needs the initial SP inside RAM the board has: its own `MUBL_RAM_BASE`/`SIZE` or
a bank listed in `MUBL_STACK_RAM` (CCM, AXI SRAM, SRAM1-4; the example boards list theirs).  With
a descriptor the reset vector must also lie inside the image it describes, not just the region.

The default is `MUBL_IMG_AP | MUBL_IMG_LEGACY`.  `MUBL_RAW_IMAGES=1` adds `MUBL_IMG_RAW`, for
applications built without a descriptor: stock ArduPilot vehicle firmware (it carries one only in
AP_Periph and Remote ID builds) and Betaflight.  An image with a descriptor is still judged by it, so
a bad CRC or another board's ID is rejected rather than booted as raw.  A raw image has no CRC: a
corrupted one is not caught, but an interrupted update still never boots, because the first block
(the vectors) is written last.  `tbs-lucid-h7` sets `MUBL_RAW_IMAGES` by default.

CRCs, by the instruction counts of the generated loops (not measured):

| | CRC-32 | CRC-64 (legacy format, PX4 handoff) |
| --- | --- | --- |
| F3, G4, H7 | CRC unit (`MUBL_HW_CRC32`): words fed with each byte's bits reversed, result reversed; about 3 cycles a byte | 16-entry table |
| F4 | software, 16-entry table (its CRC unit cannot do the reflected CRC-32) | 16-entry table |
| GD32E230 | software, 16-entry table | 16-entry table |
| F0 | software, bit by bit: about 90 cycles a byte, so about 45 ms for a 24 KB image at 48 MHz | bit by bit |

F0 trades boot time for size: no tables (`MUBL_CRC32_TABLE`, `MUBL_CRC64_TABLE`) and no CRC-unit
driver, which there would cost more than the 50-byte loop it replaces.  `MUBL_HW_CRC32` turns the
driver on for an F0 board that wants the faster check.

The descriptor is found by scanning from offset 8, word aligned; its size is bounded by the
application region before anything is read.  A raw image is protected against interrupted updates
only by the first word being written last: on a part that programs a word or more at a time a power
failure during that one write could, in principle, leave a plausible but wrong stack pointer.  Use a
descriptor where that matters.  Signed images are not supported.

## Handoff

`MUBL_HANDOFF_SIZE` (256) bytes of RAM at `MUBL_HANDOFF_ADDR`, CRC-protected with a magic for each
direction and cleared as soon as it is read, so a later reset cannot replay it.

- **Application → bootloader**: stay; use one link; CAN node ID, bitrate, file server and path
  (DroneCAN then starts reading immediately); UART baud rate; SRXL2 device ID.
- **Bootloader → application**: the link used, CAN node ID and bitrate, baud rate, SRXL2 ID and the
  number of unconfirmed boots.  The application confirms a good boot by clearing the magic.
- **AP_Periph** (`MUBL_COMPAT_AP_PERIPH`): `app_bootloader_comms` at the start of RAM is honoured.
- **PX4/thiemar** (`MUBL_COMPAT_PX4_CAN`, bxCAN): the shared structure in CAN1 filter banks 2-4
  (signature, bus speed, node ID, CRC-64) is read at start and written for the application.

`app/mubl_app.h` is the application side.

## Boards and configuration

A board is `boards/<name>/board.h` (C macros) and `board.mk` (`FAMILY := f0|f3|f4|g4|h7|gd32e230|sg2002`, optionally `CAN_FD := 1`).

| Board | Part | Links | Notes |
| --- | --- | --- | --- |
| `f042-can` | STM32F042K6 | DroneCAN | 8 KiB bootloader |
| `f042-node` | STM32F042K6 | DroneCAN, SRXL2 + serial on one wire | 12 KiB |
| `f042-usb` | STM32F042C6 (µCAN) | USB (DroneCAN with `-DMUBL_DRONECAN=1`) | 8 KiB (13 KiB with DroneCAN); no crystal |
| `f303-node` | STM32F303CC | DroneCAN, serial, SRXL2 | PX4 handoff |
| `f303-usb` | STM32F303CC | USB, serial, SRXL2 | fixed D+ pull-up; no CAN (shared packet memory) |
| `f405-node` | STM32F405RG | USB, serial, DroneCAN, SRXL2 | sector 0 (16 KiB, 156 B free); AP_Periph and PX4 handoff |
| `matek-mr24-30` | STM32G431KB (Mateksys mR24-30) | USB, serial | 16 KiB bootloader, 108 KiB app, top 4 KiB config kept; PA/LNA/fan held off |
| `g474-node` | STM32G474RE | USB, DroneCAN (CAN FD), serial, SRXL2 | dual-bank 512 KiB flash, 24 MHz crystal |
| `h743-node` | STM32H743ZI (Nucleo) | USB (OTG_FS), DroneCAN (FDCAN1), serial (VCP), SRXL2 | LDO supply, HSE bypass |
| `h735-node` | STM32H735 | USB (OTG_HS), DroneCAN over CAN FD, serial | direct SMPS; check against your board |
| `h735g-dk` | STM32H735IG (ST STM32H735G-DK) | USB (OTG_HS) | direct SMPS; LED1, user button |
| `licheervnano` | Sophgo SG2002 (Sipeed LicheeRV Nano) | USB | runs from SRAM on the small C906 (32 KiB); the application runs from the DDR (1 MiB image, 255 MiB RAM); builds `fip.bin` ([SG2002](#sg2002)) |
| `tbs-lucid-h7` | STM32H743 (TBS Lucid H7) | USB (OTG_FS), DroneCAN (FDCAN1), serial (UART7) | ArduPilot layout and board ID (variants by `MUBL_BOARD_ID`); parameter sectors kept; boots images without a descriptor (`MUBL_RAW_IMAGES`) |

The settings and their defaults are in [src/mubl_config.h](src/mubl_config.h).  The ones every
board sets: `MUBL_FAMILY`, `MUBL_BL_SIZE`, `MUBL_APP_SIZE`, `MUBL_RAM_BASE`, `MUBL_RAM_SIZE`,
`MUBL_HSE_HZ`, the links (`MUBL_DRONECAN`, `MUBL_SERIAL`, `MUBL_SRXL2`, `MUBL_USB`, `MUBL_LINK_PRIORITY`) and
their pins: `MUBL_CAN_RX_PIN`/`TX_PIN`, `MUBL_UARTn_INSTANCE`/`TX_PIN`/`RX_PIN` (no RX pin makes a
single-wire half-duplex port), `MUBL_SERIAL_PORT`, `MUBL_SRXL2_PORT`.  H7 boards must also set
`MUBL_H7_PWR_CR3` to the supply their hardware is wired for.  Boards with RAM besides
`MUBL_RAM_BASE`/`SIZE` list it in `MUBL_STACK_RAM` if an application may put its stack there.  Pins are `MUBL_PIN('A', 11, 4)`:
port, number, alternate function.  Optional pins: `MUBL_LED_PIN`, `MUBL_HOLD_PIN`, and
`MUBL_OUTPUT_PINS`, outputs held at a level while the bootloader runs (chip selects, power
switches: `tbs-lucid-h7` keeps its VTX supplies off, as ArduPilot's bootloader does), and
`MUBL_CAN_TX_OPEN_DRAIN` for a CAN TX pin that must not be driven high.

A board can also live in the application's repository: `make BOARD=<name> BOARD_DIR=<dir>`
builds the `board.h` and `board.mk` in `<dir>` (into `build/<name>`, or `BUILD=`).

### GD32E230

Keep the board configuration in the device firmware project. Set `FAMILY := gd32e230` in
`board.mk`. In `board.h`, select `MUBL_FAMILY_GD32E230`, specify the fitted part's flash
and SRAM layout, and choose the bootloader reservation in whole 1 KiB flash pages. Set
`MUBL_SERIAL` to 1 and supply both USART0 pins and alternate functions with
`MUBL_UART0_TX_PIN` and `MUBL_UART0_RX_PIN`. The port uses IRC8M at 8 MHz and TIMER2 for
boot and transfer timeouts. [GD32E230 datasheet](https://www.gd32mcu.com/data/documents/datasheet/GD32E230xx%20Datasheet_Rev3.1.pdf)
· [GD32E23x user manual](https://www.gd32mcu.com/data/documents/userManual/GD32E23x_User_Manual_Rev2.6.pdf)

## Adding a part

A part whose peripherals match a supported family (most STM32F0/F3/F4/G4/H74x/H72x/H73x) needs only a
board file: flash and RAM sizes, pins, clock, and for F0 parts with 2 KiB pages `MUBL_FLASH_PAGE`.
A new family needs `src/hal/stm32/family_<x>.h` (base addresses and enable bits), its clock set-up in
`clock.c`, and its flash routine in `flash.c` if the controller differs (G0/L4, like G4, program 64-bit
double words with ECC; H7A3/B0 use 128-bit words and 8 KiB sectors).  bxCAN, FDCAN, USART v1/v2 and
GPIO are shared.  Add the part to `tests/regcheck/run.py` so its registers are checked against ST's
header.  Another vendor needs its own `src/hal/<vendor>` implementing `src/hal/hal.h`.

## SG2002

The Sophgo SG2002 (`boards/licheervnano`, `src/hal/sg2002`) has two RISC-V C906 cores and no
flash.  µBL and its applications run from the 256 KiB TPU SRAM.  At a cold start µBL also trains the
DDR (256 MiB in the LicheeRV Nano's SG2002), on the big core while µBL itself starts on the small
one, and leaves the result for the application.

- **Boot.**  µBL is BL2 of `fip.bin` (`build/<board>/fip.bin`, made by `tools/sg2002_fip.py`).  The
  boot ROM loads it into SRAM at 0x0C000000 from the micro-SD card, or, with no card, over USB:
  the ROM's download mode enumerates as 3346:1000 ("USB Com Port"), and
  `tools/sg2002_usb_boot.py build/licheervnano/fip.bin` feeds it.  µBL starts on the big C906, sets
  the clocks (Sophgo's normal-drive point: big C906 850 MHz, small C906 594 MHz, both measured),
  starts the small C906 and runs there; the big core trains the DDR and then waits in µBL's park
  block for jobs an application can give it (`app/mubl_sg2002.h`).  µBL writes no eFuses (Sophgo's FSBL, which it
  replaces as BL2, does on every boot: `lock_efuse_chipsn`).
- **Memory.**  In the TPU SRAM: 32 KiB µBL at 0x0C000000, a 160 KiB staging window at 0x0C008000
  (an application that travels in `fip.bin`), 60 KiB RAM at 0x0C030000 (handoff block, then µBL's
  data and stack), 4 KiB park block at 0x0C03F000 (the big core's job queue and stack, and the DDR
  record).  In the DDR: the 1 MiB application image at 0x80000000 and 255 MiB of application RAM
  at 0x80100000 (`MUBL_STACK_RAM`).  The SRAM is also the TPU's local memory: an application that
  runs the TPU takes it over, and puts µBL and the park block back before it restarts µBL.
- **DDR.**  `src/hal/sg2002/ddr` ([docs/sg2002-ddr.md](docs/sg2002-ddr.md)) trains the DDR3 in the
  SG2002's package: 256 MiB at 0x80000000, 1866 MT/s (`DDR_CFG` in `board.mk`; `DDR_CFG=none`
  builds µBL without it, which on the Nano leaves no application region).  It runs on the big
  core after the small core has started µBL; µBL waits for the result (up to 200 ms) before it
  first looks at the application.  The result goes to the park block's DDR record: `mubl_sg2002_ddr_status()`
  (training, ready, or why not) and `mubl_sg2002_ddr_size()`.  Training takes 6 ms (measured).
  Only a cold start trains: a restart of µBL or the application keeps the DDR and what is in it.
  A memory that fails, or never answers, leaves µBL without an application region: it reads as a
  flash error, so µBL finds no application and refuses to store one.
- **The "flash" is the DDR.**  An erase fills with 0xFF and programming stores 8 bytes at a time
  (the small core's data cache is off, so they reach the memory at once).  An application survives
  a restart of µBL (`hal_reset` resets the small core alone) but not a chip reset, after which the
  ROM loads `fip.bin` again and the DDR is trained again; to keep one, put it in `fip.bin` after
  µBL (`tools/sg2002_fip.py make -o fip.bin --bl2 mubl.bin --app app.bin`, or µcore's
  `COMBINED_IMAGE`): the ROM loads it into the staging window, and the big core copies it to the
  DDR at a cold start once training has passed, before it reports the DDR ready.  A board can keep
  the application region in SRAM instead (`MUBL_APP_BASE` after µBL, no staging window).
- **Images.**  The first two words are the initial stack pointer and the entry address, then the
  descriptor at offset 8; µBL checks that both point into the application's RAM (µBL's or the
  DDR's) and image.  The application starts on the small core in machine mode with interrupts off,
  the instruction cache on and the data cache off (so memory shared with the big core needs no
  cache maintenance).
- **USB.**  The SoC's DWC2 OTG core (4.20a, its own PHY), polled, through `usb_otg.c`; 0483:5740
  with the board's product string, as on the STM32 boards, and the same stay rule: with a host
  attached µBL stays after any reset until the host sends BOOT.  `uploader.py` identifies the board
  as 2002 with 1024 KiB.
- **Watchdog.**  Watchdog 0 with `TOP_SYS_CTRL` bit 2 set resets the whole chip on a timeout: the
  ROM starts again and loads `fip.bin` (measured).
- **C906 stores.**  A store can stay in its core's store buffer indefinitely (measured: 0.2 s and
  more), so every store the other core must see is followed by a fence, not only preceded by one.

To bring one up: with no card in, plug the board in and run
`python3 tools/sg2002_usb_boot.py build/licheervnano/fip.bin`; µBL enumerates as "LicheeRV Nano
muBL" and stays, and `uploader.py --port <port> app.apj` loads and starts an application.  The ROM
reads `fip.bin` from the card's FAT boot partition, as on Sipeed's card; booting µBL that way has
not been tried.

## Building

```
make BOARD=f303-node          # build/f303-node/mubl.{elf,bin,hex}
make BOARD=licheervnano       # build/licheervnano/mubl.{elf,bin} and fip.bin (SG2002)
make BOARD=my-board BOARD_DIR=../my-firmware/boards/my-board/mubl
make all-boards
make test                     # host simulation tests
make test-ddr DDR_HANDOFF=…   # SG2002 DDR training against the handoff's traces (docs/sg2002-ddr.md)
make regcheck                 # register definitions against ST CMSIS headers
make sizes                    # flash, RAM and stack per board
```

The Makefile uses the Arm GNU Toolchain in `../toolchains` if present, else `arm-none-eabi-gcc` on
the PATH (`CROSS=` to choose).  The SG2002 needs a RISC-V GCC that targets RV64: Espressif's
`riscv32-esp-elf` in `../toolchains` if present (µBL needs no library, so its RV32-only libraries
do not matter), else `riscv64-unknown-elf-`.  Builds use LTO, `-Os`, no C library, and `-Werror`.

## Bring-up on a new board

For first bring-up of an STM32 board, check these in order:

1. Flash the bootloader alone: `st-flash write build/<board>/mubl.bin 0x08000000` (or
   `STM32_Programmer_CLI -c port=SWD -w build/<board>/mubl.bin 0x08000000`).  With no application it
   stays; the LED (if `MUBL_LED_PIN`) is on.
2. Clocks: SysTick drives every timeout, so a wrong `MUBL_HSE_HZ` shows up as timing that is off by
   the same ratio (NodeStatus not at 1 Hz, uploader timeouts).  On H7 confirm `MUBL_H7_PWR_CR3`
   against the schematic *before* flashing.
3. Serial: `uploader.py --port <port> --identify` should report protocol 5 and the board ID.  USB:
   plugging in should show a CDC-ACM port with the board name and unique ID within the boot delay
   (`lsusb -v`, System Information), and the same command should work on it.  If it does not
   enumerate, check the 48 MHz clock (F0 without crystal: HSI48 and the CRS; H7: VDD33USB) and, on
   F3, the D+ pull-up.
4. DroneCAN: on a bus with traffic the node detects the bitrate, gets a node ID from an allocator
   and appears in the DroneCAN GUI tool with the board name; then update it from there.
5. SRXL2: `tools/mubl_srxl2.py <port> app.bin` through a half-duplex adapter.
6. Interrupted update: cut power during an update and check the board comes back in the
   bootloader; on G4 and H7, also during the final second (the first flash word is written last).

## Size

`tools/sizes.py` (Arm GNU Toolchain 14.3, `-Os`, LTO).  Stack is the deepest call chain from GCC's
call-graph output plus an exception frame; it is an upper bound.

| Board | Links | Flash | RAM | Stack |
| --- | --- | ---: | ---: | ---: |
| f042-can | DroneCAN | 7,468 B | 1,656 B | 388 B |
| f042-node | DroneCAN, SRXL2, serial (no LogMessage) | 11,576 B | 2,136 B | 444 B |
| f042-usb | USB | 7,840 B | 840 B | 316 B |
| f042-usb | USB, DroneCAN | 12,524 B | 2,176 B | 388 B |
| f042-node | all four | 15,284 B | 2,672 B | 444 B |
| f303-node | DroneCAN, serial, SRXL2 | 12,292 B | 2,144 B | 412 B |
| f303-usb | USB, serial, SRXL2 | 10,924 B | 1,332 B | 412 B |
| f405-node | all four | 16,228 B | 2,672 B | 412 B |
| g474-node | all four (CAN FD) | 16,636 B | 2,688 B | 816 B |
| matek-mr24-30 | USB, serial | 9,852 B | 1,168 B | 332 B |
| h743-node | all four | 16,504 B | 2,720 B | 432 B |
| h735-node | USB, DroneCAN (CAN FD), serial | 15,488 B | 2,576 B | 816 B |
| h735g-dk | USB | 8,688 B | 896 B | 308 B |
| tbs-lucid-h7 | USB, DroneCAN, serial | 15,160 B | 2,560 B | 432 B |
| tbs-lucid-h7 | USB | 8,932 B | 896 B | 316 B |
| f042, serial only | | 5,800 B | 640 B | 348 B |
| f042, SRXL2 only | | 6,176 B | 536 B | 436 B |

USB costs 3.7 KB on the F0 peripheral (driver, descriptors and a second protocol instance), and
3.5 KB (F4) to 3.6 KB (H7) on the OTG core.

On the F042, DroneCAN's LogMessage costs 520 B, RestartNode 184 B and the legacy CRC-64 format
256 B (`MUBL_DC_LOG`, `MUBL_DC_RESTART`, `MUBL_IMAGE_FORMATS`).  Cortex-M0 has no divide instruction;
`src/hal/stm32/divide.c` replaces libgcc's 276-byte division helpers with a 54-byte loop.

## Testing

`make test` builds the simulation (`src/hal/host`: NOR-flash semantics, ECC words, power-loss
injection, retained RAM, CAN with a bus bitrate, UART ports, models of the two USB peripherals and a
USB host that enumerates the device) as a shared library and runs:

| File | Covers | Needs |
| --- | --- | --- |
| `test_core.py` | boot policy, every image check, handoff and its CRC, boot-loop counting, ECC faults, the update engine on F0/F4/G4/H7 flash, power loss at every operation (also of raw images with `MUBL_RAW_IMAGES`), `app/mubl_app.h`, the Cortex-M0 divide against native division, the CRC-unit driver against a model of the unit, and boot, update and handoff with that model in the simulation (its clock stops in `hal_deinit`) | |
| `test_dronecan.py` | allocation, GetNodeInfo, autobaud, `FirmwareUpdater` end to end, AP_Periph and PX4 handoffs, RestartNode, rejected images, a file server lost mid-update, busy with another link | sfwa-dronecan checkout at `../dronecan` (`SFWA_DRONECAN=`) |
| `test_serial.py` | ArduPilot's `uploader.py` unmodified through a pseudo-terminal; protocol edge cases | `../ardupilot/Tools/scripts/uploader.py` (`UPLOADER_PY=`); a pty (the macOS sandbox denies them) |
| `test_gd32e230.py` | GD32E230 flash limits, full-sized image, interrupted serial upload, wrong board ID, baud and handoff recovery | |
| `test_srxl2.py` | handshake against Spektrum's reference slave, the update packet with `tools/mubl_srxl2.py` (its protocol class, and its command line through a pseudo-terminal), retries, 400 kbaud (also with answers lost while the device holds the fast rate) | a pty for the command-line test |
| `test_links.py` | shared ports, baud-rate slicing, priority, exclusive links, handoff-named links, traffic not holding the boot | |
| `test_usb.py` | µCAN's USB driver tests (`tests/usb_fs_test.c`) against both drivers; enumeration, staying while a host is there and booting when it goes, uploads over USB on F0/F4/H7 flash (also with blocking flash), the UART and USB protocol instances side by side, handoff to USB, re-enumeration; every scenario on the F0/F3 peripheral, the OTG core and the F405's OTG core; `uploader.py` through USB | a pty for `uploader.py` |
| `test_fuzz.py` | `tests/fuzz.c`: random and well-formed-but-random traffic on all four links (USB with the cable coming and going and the host suspending), random flash and handoff RAM, under AddressSanitizer and UBSan (with the `mem*` functions declared `nonnull` as glibc does, `tests/nonnull.h`), on both USB peripheral models (13,500 iterations clean before USB; reaches 95 % of the serial, 93 % of the SRXL2 and 83 % of the DroneCAN lines) | `MUBL_FUZZ_ITERATIONS=` |

`tests/shim/serial` is a minimal termios stand-in for pyserial so `uploader.py` runs without it.
`MUBL_EXHAUSTIVE=1` makes the power-loss tests visit every flash operation (about a minute).
`MUBL_SIM_BLOCKING=1` runs every test with time passing inside blocking calls (delays, UART and CAN
transmission, flash erase and program), as on hardware; some tests always do, and so does the fuzzer
half the time.

### Hardware tests

`tests/hw/h735g-dk-app` is a test application for the STM32H735G-DK (`make` there gives `.apj`
files for versions 1 and 2 with `APP_VERSION=`).  It reports on the ST-LINK's virtual COM port what
the bootloader handed over, ticks every second, and on a key resets (`r`) or asks the bootloader to
stay (`b`).  Run on a kit on 2026-11-25, with the bootloader flashed over SWD:

- the USB FS port enumerates (0483:5740, serial number = unique ID) and `uploader.py --identify`
  reports protocol 5, board 7352 and 896 KiB;
- `uploader.py` erases, programs and verifies the application, and it starts with the handoff
  saying USB; a second version replaces the first;
- with the host attached the bootloader stays after a reset (stay reason USB) until BOOT; the
  application's stay request is read (stay reason requested); LED1 is on in the bootloader;
- with the USB cable out, a reset starts the application after the boot delay (handoff: no link).

`tests/hw/usb-app` is a test application with a USB console instead, for boards without a debug
probe's serial port: it brings up USB with µBL's own driver (product "mubl test app"), and answers
`i` (version, VTOR, handoff, uptime), `r` and `b` there (`make BOARD=tbs-lucid-h7` or `h735g-dk`).
Run on a TBS Lucid H7 on 2026-11-25, with the bootloader and that application written through ST's
ROM DFU loader (BOOT button held at plug-in) and started from it:

- the bootloader enumerates as "TBS Lucid H7-BL" and stays; `uploader.py --identify` reports
  protocol 5, board 5250, 1664 KiB and an STM32H74x rev V;
- after BOOT the application enumerates as "mubl test app" and reports VTOR 0x08020000 and the
  handoff from USB;
- stock ArduCopter 4.7.0-beta3 (no descriptor: `MUBL_RAW_IMAGES`), 1.5 MB, uploads through
  `uploader.py` in 24 s and starts: it enumerates as ArduPilot's TBS_LUCID_H7 and sends heartbeats
  and AUTOPILOT_VERSION (4.7.0, board 5250), with the parameters in sectors 14-15 untouched.

Run on a Mateksys mR24-30 (`matek-mr24-30`, STM32G431KB) on 2026-11-28, written through ST's ROM
DFU loader and started from it:

- USB FS enumerates over HSI48 + CRS as "Matek mR24-30-BL" (0483:5740, serial number = unique ID)
  and stays while connected;
- `uploader.py --identify` reports protocol 5, board 6431, 108 KiB (110,592 B, top 4 KiB config
  reserved) and STM32G431 rev 0.

`tests/hw/sg2002-app` is a test application for `licheervnano` with a USB console (product "mubl
test app"): `i` (handoff, both cores' clocks, the DDR record), `d` (DDR at sparse addresses), `D`
(the DDR above the application's own 2 MiB, from the big core), `j` and `x` (jobs on the big core, the second trapping), `r`,
`b`, and `w` (a watchdog reset of the chip); `make` there gives `build/licheervnano-v1/app.apj`.
Run on a Sipeed LicheeRV Nano on 2026-12-12, µBL loaded over USB by `sg2002_usb_boot.py`:

- µBL enumerates as "LicheeRV Nano muBL" (0483:5740) and stays; ArduPilot's `uploader.py`
  identifies board 2002, 160 KiB and an SG2002, then erases, programs, verifies and starts an
  application (a 23 KiB µcore one; 8 KiB programs in 0.04 s);
- the test application reports the handoff from USB and the small core at 594.0 MHz; a job on the
  big core reports 849.9 MHz, and the big core takes a job that traps and runs the next one;
- `r` restarts µBL alone, which keeps the application and, with the host attached, stays until
  BOOT; `b` makes it stay with the application's request;
- watchdog 0 resets the chip into the ROM's USB download mode, and a `fip.bin` holding µBL and an
  application boots both from there.

With DDR training (`DDR_CFG=ddr3_1866_x16`, the board's default), on 2026-12-13:

- every one of 16 boots trained the DDR, including one straight after power-up and 14 after
  watchdog resets of the chip: ready, 256 MiB, and in every record read in full DDR3 at 1866 MT/s,
  memory vendor 2 and chip ID 0x1812C from the eFuse (agreeing with the board's straps), in 6 ms;
- `D` wrote and read back all 256 MiB, every 64-bit word with a value of its own address and then
  its complement, five times without an error (11.8 s, 86 MiB/s uncached), once straight after
  power-up;
- after `r` (µBL restarted alone) the DDR was still ready without training again, and `V` read
  back all of `D`'s pattern; after a chip reset, which trains again, it did not;
- µBL alone took an upload over USB as before, and `DDR_CFG=none` reports the DDR off.

## Limitations

- Complete on-board flash updates have been exercised over USB on the STM32H735G-DK, TBS Lucid H7
  and Mateksys mR24-30, and uploads into the SG2002's SRAM over USB on a LicheeRV Nano. GD32E230
  flash operations and UART uploads are covered by host tests.
- One CAN interface; no redundant interfaces.  DroneCAN only (no Cyphal).
- USB: no VBUS sensing (a suspended host counts as gone); full speed only; the device always
  re-enumerates for the application (no live handoff of the USB connection).  The USB models are
  written from the reference manuals, not checked against silicon.
- SRXL2 updates use µBL's own packet; no Spektrum tool speaks it.
- No signed images and no rollback: an interrupted update leaves the bootloader waiting for another.
- SG2002: USB only; the application runs from the DDR, so a board whose DDR fails to train has
  none (µBL still enumerates and reports it).  DDR training has run on one board only.  An uploaded
  application is lost at a chip reset unless it travels in `fip.bin`, which limits that one to
  160 KiB.  After a boot from `fip.bin`, `GET_CRC` also covers the region past the image, which
  holds what training and the ROM left there, so it matches the image only after an erase and
  program (as `uploader.py` does).  Booting from the SD card and the user key as a hold input are
  untried.
- An erase blocks the main loop (up to a few seconds per H7 sector); links are not serviced meanwhile
  (USB control requests from the host wait for it).
