/* GD32E230 USART0, polled 8N1 on two pins. APB2 and USART0 run from IRC8M. */
#include "gd32e230.h"
#include "hal/hal.h"

#if !MUBL_SERIAL || MUBL_USB || MUBL_DRONECAN || MUBL_SRXL2
#error "GD32E230 supports a two-wire serial update link"
#endif
#if MUBL_SERIAL_PORT != 0 || MUBL_UART0_INSTANCE != 0 || !defined(MUBL_UART0_TX_PIN) || !defined(MUBL_UART0_RX_PIN)
#error "GD32E230 requires USART0 TX/RX on logical port 0"
#endif

#define USART_CTL0  REG32(0x40013800U)
#define USART_BAUD  REG32(0x4001380CU)
#define USART_STAT  REG32(0x4001381CU)
#define USART_INTC  REG32(0x40013820U)
#define USART_RDATA REG32(0x40013824U)
#define USART_TDATA REG32(0x40013828U)
#define USART_EN    (1U << 0)
#define USART_REN   (1U << 2)
#define USART_TEN   (1U << 3)
#define USART_OVS8  (1U << 15)
#define USART_ERR   0x0FU                  /* overrun, noise, frame, parity */
#define USART_RBNE  (1U << 5)
#define USART_TC    (1U << 6)
#define USART_TBE   (1U << 7)

void hal_uart_start(uint8_t port, uint32_t baud)
{
    if (port != 0U || baud == 0U || baud > IRC8M_HZ / 8U) return;
    const uint32_t divisor = (IRC8M_HZ + baud / 2U) / baud;
    if (divisor > 0xFFFFU) return;

    RCU_APB2EN |= RCU_USART0;
    RCU_APB2RST |= RCU_USART0;
    RCU_APB2RST &= ~RCU_USART0;
    gd32_pin_af(MUBL_UART0_TX_PIN, false);
    gd32_pin_af(MUBL_UART0_RX_PIN, true);
    /* In 8x mode BRR bit 3 is reserved; bits 2:0 hold the fraction. */
    const bool by8 = divisor < 16U;
    const uint32_t ctl = (by8 ? USART_OVS8 : 0U) | USART_TEN | USART_REN;
    USART_CTL0 = ctl;                        /* OVSMOD is writable only with UEN clear */
    USART_BAUD = by8 ? ((divisor / 8U) << 4U) | (divisor % 8U) : divisor;
    USART_CTL0 = ctl | USART_EN;
}

int hal_uart_getc(uint8_t port)
{
    if (port != 0U) return -1;
    const uint32_t status = USART_STAT;
    if (status & USART_ERR) {
        if (status & USART_RBNE) (void)USART_RDATA;
        USART_INTC = status & USART_ERR;
        return -1;
    }
    return status & USART_RBNE ? (int)(USART_RDATA & 0xFFU) : -1;
}

void hal_uart_write(uint8_t port, const uint8_t* data, uint16_t n)
{
    if (port != 0U || n == 0U) return;
    while (n--) {
        while (!(USART_STAT & USART_TBE)) {}
        USART_TDATA = *data++;
    }
    while (!(USART_STAT & USART_TC)) {}
}

void hal_uart_stop(uint8_t port)
{
    if (port != 0U) return;
    RCU_APB2RST |= RCU_USART0;
    RCU_APB2RST &= ~RCU_USART0;
    RCU_APB2EN &= ~RCU_USART0;
}
