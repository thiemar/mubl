/* Synthetic GD32E230x6 configuration for the simulator and cross-build tests. */
#define MUBL_FAMILY MUBL_FAMILY_GD32E230
#define MUBL_BOARD_ID 9999
#define MUBL_BL_SIZE (7 * 1024)
#define MUBL_APP_SIZE (32 * 1024 - MUBL_BL_SIZE)
#define MUBL_RAM_BASE 0x20000000
#define MUBL_RAM_SIZE (6 * 1024)
#define MUBL_SERIAL 1
#define MUBL_LINK_PRIORITY MUBL_LINK_SERIAL
#define MUBL_IMAGE_FORMATS MUBL_IMG_AP
#define MUBL_UART0_TX_PIN MUBL_PIN('B', 6, 0)
#define MUBL_UART0_RX_PIN MUBL_PIN('B', 7, 0)
