/*
 * Sophgo SG2002: the registers µBL uses.  Addresses and fields are from the SG200X Technical
 * Reference Manual (github.com/sophgo/sophgo-doc, SG200X/TRM) unless a comment names another
 * source.  The chip has no flash: the boot ROM loads µBL into the TPU SRAM and starts it on the big
 * C906; µBL starts the small C906 and runs there (see system.c).
 */
#ifndef MUBL_SG2002_H
#define MUBL_SG2002_H

#include "hal/hal.h"

#define REG32(a) (*(volatile uint32_t*)(uintptr_t)(a))

/* ---- System control (TOP_MISC) -------------------------------------------------------------- */

#define TOP_CHIP_ID 0x03000000U
#define TOP_SYS_CTRL 0x03000008U                 /* reg_sw_root_reset_en [5:2] */
#define SYS_CTRL_WDT_RESET (1U << 2)             /* a watchdog timeout resets the whole system */
#define TOP_USB_PHY_CTRL 0x03000048U
#define USB_PHY_VBUS_VALID (1U << 0)             /* reg_usb_phy_external_vbusvalid */
#define USB_PHY_ID_OVERRIDE (1U << 6)            /* reg_usb_phy_idpad_c_ow */
#define USB_PHY_ID_VALUE (1U << 7)               /* reg_usb_phy_idpad_c_sw: 1 = B-device */

#define PINMUX 0x03001000U

/* ---- Clocks (CRG) ---------------------------------------------------------------------------- */

#define CLK_BASE 0x03002000U
#define CLK_SEL_0 (CLK_BASE + 0x020U)
#define CLK_SEL_C906_0 (1U << 23)                /* big C906 from div_clk_c906_0_0 */
#define CLK_SEL_C906_1 (1U << 24)                /* small C906 from div_clk_c906_1_0 */
#define CLK_BYP_0 (CLK_BASE + 0x030U)            /* 1: that clock runs from the 25 MHz crystal */
#define CLK_BYP_1 (CLK_BASE + 0x034U)
#define CLK_BYP0_SPI_NAND (1U << 8)
#define CLK_BYP0_AXI4 (1U << 19)
#define CLK_DIV(off) (CLK_BASE + (off))          /* div_clk_*: [0] out of reset, [3] factor from
                                                  * the register, [9:8] source, [20:16] factor */
#define PLL_G2 (CLK_BASE + 0x800U)               /* MIPIMPLL, APLL, DISPPLL, CAM0PLL, CAM1PLL */
#define PLL_G6 (CLK_BASE + 0x900U)               /* MPLL, TPLL, FPLL */
#define PLL_STATUS 0x004U
#define PLL_G2_LOCKS (0x1FU << 16)
#define PLL_G6_LOCKS (0x7U << 16)

/* ---- Resets (RSTGEN) -------------------------------------------------------------------------- */

#define SOFT_RSTN_0 0x03003000U
#define SOFT_RSTN_1 0x03003004U
#define SOFT_CPUAC_RSTN 0x03003020U              /* write 0: that CPU resets briefly, by itself */
#define SOFT_CPU_RSTN 0x03003024U                /* 0: held in reset */
#define CPU_RST_CPUSYS2 (1U << 6)                /* the small C906 */
#define CPU_RST_ALL 0x7FU

/* ---- Watchdog 0 (DesignWare WDT; counts the 25 MHz crystal after reset) ----------------------- */

#define WDT0 0x03010000U
#define WDT_CR 0x00U
#define WDT_TORR 0x04U
#define WDT_CRR 0x0CU
#define WDT_KICK 0x76U

/* ---- GPIO (DesignWare): ports A-D ------------------------------------------------------------- */

#define GPIO_PORT(n) (0x03020000U + 0x1000U * (n))
#define GPIO_DR 0x00U
#define GPIO_DDR 0x04U
#define GPIO_EXT 0x50U

/* ---- eFuse shadow registers: FTSN1-FTSN4, the factory serial number (as Sophgo's FSBL reads it,
 * plat/cv180x/usb/usb_tty.c) ------------------------------------------------------------------- */

#define EFUSE_FTSN1 0x03050104U

/* ---- Small C906 boot address.  SEC_SYS is not in the TRM; this is the sequence of Sophgo's FSBL
 * (reset_c906l in plat/cv181x/platform.c). ------------------------------------------------------ */

#define SEC_SYS 0x020B0000U
#define SEC_C906L_CTRL (SEC_SYS + 0x04U)
#define SEC_C906L_BOOT_ADDR_EN (1U << 13)
#define SEC_C906L_ADDR_LO (SEC_SYS + 0x20U)
#define SEC_C906L_ADDR_HI (SEC_SYS + 0x24U)

/* ---- USB (Synopsys DWC2, high-speed core with a UTMI+ PHY) ------------------------------------- */

#define USB_OTG 0x04340000U
/* GUSBCFG as Sophgo's boot code sets it (plat/cv180x/usb/usb_tty.c): device mode forced, PHY clock
 * kept in suspend, turnaround 5 (16-bit UTMI+), 16-bit interface. */
#define USB_GUSBCFG 0x40081408U

/* ---- Timer: the `time` CSR counts the 25 MHz crystal on both cores ----------------------------- */

#define TIME_HZ 25000000U

static inline uint64_t sg_time(void)
{
    uint64_t t;
    __asm__ volatile("rdtime %0" : "=r"(t));
    return t;
}

/* ---- C906 cache control (T-Head instructions; mxstatus.THEADISAEE is set at entry) -------------- */

/* Write every dirty D-cache line back to memory. */
static inline void sg_dcache_clean_all(void)
{
    __asm__ volatile(".4byte 0x0010000b\n"       /* th.dcache.call */
                     ".4byte 0x0180000b\n"       /* th.sync */
                     ::: "memory");
}

/* Forget every I-cache line: code in memory has changed. */
static inline void sg_icache_invalidate_all(void)
{
    __asm__ volatile("fence.i\n"
                     ".4byte 0x0100000b\n"       /* th.icache.iall */
                     ".4byte 0x01a0000b\n"       /* th.sync.i */
                     ::: "memory");
}

/* system.c, clock.c */
void sg2002_clock_init(void);
bool sg2002_usb_start(void);
void sg2002_usb_stop(void);

#endif /* MUBL_SG2002_H */
