/*
 * MicoAir MTF-02P, GD32E230x8 memory configuration. On the test board all four
 * 2 KiB SRAM banks held independent data; 64 KiB flash is inferred from the
 * GD32E230xx datasheet (Rev 3.1, device information and pin alternate functions).
 *
 * 0x08000000..0x08001FFF: µBL. 0x08002000..0x0800FFFF: application.
 * 0x20000000..0x200000FF: native handoff shared with the application.
 * UART connector, verified on hardware: TX = PA9, RX = PA10 (USART0 AF1).
 * PA2 drives the onboard blue LED high. Clock source is the internal IRC8M.
 */
#define MUBL_FAMILY MUBL_FAMILY_GD32E230
#define MUBL_BOARD_NAME "org.sfwa.mubl.mtf-02p"
#define MUBL_BOARD_ID 6230               /* project-local application image ID */
#define MUBL_HW_VERSION_MAJOR 1
#define MUBL_HW_VERSION_MINOR 0

#define MUBL_BL_SIZE (8 * 1024)
#define MUBL_APP_SIZE (64 * 1024 - MUBL_BL_SIZE)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (8 * 1024)

#define MUBL_SERIAL 1
#define MUBL_LINK_PRIORITY MUBL_LINK_SERIAL
#define MUBL_SERIAL_CHIP_DES "GD32E230,0"
#define MUBL_IMAGE_FORMATS MUBL_IMG_AP   /* CRC and board ID checked before boot */
#define MUBL_UART0_INSTANCE 0            /* physical GD32 USART0 */
#define MUBL_UART0_TX_PIN MUBL_PIN('A', 9, 1)
#define MUBL_UART0_RX_PIN MUBL_PIN('A', 10, 1)
#define MUBL_SERIAL_PORT 0
#define MUBL_SERIAL_MAX_BAUD 1000000U    /* IRC8M, 8x oversampling */

#define MUBL_LED_PIN MUBL_PIN('A', 2, 0)
#define MUBL_LED_ON 1
