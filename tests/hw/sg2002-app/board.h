/* Inherit the target board's bootloader configuration while overriding USB product string and TX buffer size. */
#include MUBL_TEST_BOARD
#undef MUBL_USB_PRODUCT
#define MUBL_USB_PRODUCT "mubl test app"
#define MUBL_USB_TX_SIZE 512
