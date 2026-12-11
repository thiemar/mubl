/* GD32E23x user manual, sections 4 (RCU), 6 (GPIO), 12 (FWDGT) and 16 (USART).
 * Only the registers used by the bootloader are defined here. */
#ifndef MUBL_GD32E230_H
#define MUBL_GD32E230_H

#include "mubl.h"

#ifndef REG32
#define REG32(addr) (*(volatile uint32_t*)(uintptr_t)(addr))
#endif

#define IRC8M_HZ       8000000U
#define RCU_CTL0       REG32(0x40021000U)
#define RCU_CFG0       REG32(0x40021004U)
#define RCU_APB2RST    REG32(0x4002100CU)
#define RCU_AHBEN      REG32(0x40021014U)
#define RCU_APB2EN     REG32(0x40021018U)
#define RCU_AHBRST     REG32(0x40021028U)
#define RCU_CFG2       REG32(0x40021030U)
#define RCU_USART0     (1U << 14)        /* APB2EN and APB2RST */
#define RCU_DBGMCU     (1U << 22)        /* APB2EN */
#define RCU_GPIO(p)    (1U << (17U + (p)))
#define GPIO_BASE(p)   (0x48000000U + 0x400U * (p))
#define GPIO_ISTAT(p)  REG32(GPIO_BASE(p) + 0x10U)
#define GPIO_BOP(p)    REG32(GPIO_BASE(p) + 0x18U)

/* The board specifies pins with MUBL_PIN. USART pins are push-pull AF; the
 * receive pin has a pull-up so a disconnected line stays idle. */
void gd32_pin_af(uint16_t pin, bool pull_up);

#endif /* MUBL_GD32E230_H */
