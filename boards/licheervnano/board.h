/*
 * Sipeed LicheeRV Nano (Sophgo SG2002: big C906/A53 + small C906), USB-C device port, microSD boot.
 *
 * µBL is packaged as BL2 in fip.bin. The boot ROM loads BL2 into TPU SRAM and starts execution on
 * the big C906 (from microSD or via tools/sg2002_usb_boot.py over USB). µBL configures system
 * clocks, releases the small C906 to run the bootloader from SRAM, trains DDR3 (DDR_CFG in
 * board.mk; DDR_CFG=none disables training), and enters the big-core job loop (app/mubl_sg2002.h).
 * Applications execute from DDR once training succeeds and persist across small-core resets, but
 * not across chip resets (which retrain DDR). For persistent boot images, stage the application in
 * fip.bin (tools/sg2002_fip.py make --app); the big core copies it from the SRAM staging window to
 * DDR after training succeeds.
 *
 * TPU SRAM (256 KiB at 0x0C000000, shared with TPU local memory; applications using the TPU must
 * save and restore µBL's regions before resetting into µBL):
 *   0x0C000000   32 KiB  µBL image
 *   0x0C008000  160 KiB  fip.bin application staging window (copied to DDR on cold boot)
 *   0x0C030000   60 KiB  bootloader RAM (handoff block, .data, .bss, stack)
 *   0x0C03F000    4 KiB  park block (big-core job queue, stack, DDR status record)
 *
 * In-package DDR3 (256 MiB at 0x80000000):
 *   0x80000000    1 MiB  application image region
 *   0x80100000  255 MiB  application RAM (MUBL_STACK_RAM)
 *
 * Pins (per Sipeed LicheeRV-Nano-Build board files):
 *   - User LED: GPIOA14, active high, PINMUX + 0x38 = 3 (shared with optional ST7789 reset).
 *   - User key (GPIOA30, active low): unused; pinmux offset unverified on hardware.
 */
#define MUBL_FAMILY MUBL_FAMILY_SG2002
#define MUBL_BOARD_NAME "ch.e76.mubl.licheervnano"
#define MUBL_BOARD_ID 2002                       /* unassigned in ArduPilot board_types.txt */

#define MUBL_FLASH_BASE 0x0C000000
#define MUBL_BL_SIZE (32 * 1024)
#define MUBL_APP_BASE 0x80000000
#define MUBL_APP_SIZE (1024 * 1024)
#define MUBL_RAM_BASE 0x0C030000
#define MUBL_RAM_SIZE (60 * 1024)
#define MUBL_SG2002_PARK_ADDR 0x0C03F000
#define MUBL_SG2002_PARK_SIZE 0x1000
#define MUBL_SG2002_STAGE_ADDR 0x0C008000       /* MUBL_FLASH_BASE + MUBL_BL_SIZE (fip.bin --app) */
#define MUBL_SG2002_STAGE_SIZE (160 * 1024)
#define MUBL_SG2002_APP_RAM_BASE 0x80100000
#define MUBL_SG2002_APP_RAM_SIZE (255 * 1024 * 1024)
#define MUBL_STACK_RAM {MUBL_SG2002_APP_RAM_BASE, MUBL_SG2002_APP_RAM_BASE + MUBL_SG2002_APP_RAM_SIZE}
#define MUBL_SG2002_DDR_EXPECTED_MIB 256        /* mismatch produces MUBL_SG2002_DDR_SIZE_ERROR */

#define MUBL_USB 1
#define MUBL_LINK_PRIORITY MUBL_LINK_USB
#define MUBL_SERIAL_CHIP_DES "SG2002,?"
#define MUBL_USB_PRODUCT "LicheeRV Nano muBL"

#define MUBL_LED_PIN MUBL_SG_PIN('A', 14, 0x38, 3)
