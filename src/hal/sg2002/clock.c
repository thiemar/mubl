/*
 * SG2002 clocks, set once on the big C906 before the small one starts (and before .data and .bss
 * exist: constants and the stack only).  The RTC domain keeps the boot ROM's settings, with which a
 * watchdog timeout resets the chip (measured on the board).
 *
 * The operating point is the "normal drive" one of Sophgo's boot code (FSBL plat/cv181x/platform.c,
 * sys_pll_nd for RISC-V), with its register values:
 *
 *   PLL      MHz    feeds
 *   FPLL     1500   (as the ROM leaves it) CPU AXI 500, AXI4 (USB, SD, SPI) 300, eMMC 375, PWM 100
 *   MPLL      850   big C906 850
 *   TPLL      850
 *   MIPIMPLL  900   synthesizers of the four below; VIP buses 300
 *   APLL      442.368  audio 24.576
 *   DISPPLL  1188   small C906 594, VIP 594/396/198
 *   CAM0PLL  1188
 *   CAM1PLL  1080   video codec bus 360
 *
 * UARTs keep the 25 MHz crystal.  The overdrive point (big C906 at 1.05 GHz) needs a higher core
 * voltage, which the board sets (Sophgo's code drives a PWM regulator), so it is not used here.
 *
 * While the PLLs change every peripheral clock runs from the crystal and the CPUs stay on FPLL;
 * then the CPUs move to their own PLLs and everything else leaves the crystal.
 */
#include "sg2002.h"

#define LOCK_TIMEOUT (TIME_HZ / 500U)            /* 2 ms */
#define SETTLE (TIME_HZ / 5000U)                 /* 200 µs at least, as Sophgo's code waits */

/* APLL, DISPPLL, CAM0PLL, CAM1PLL: synthesizer setting (reference from MIPIMPLL) and PLL CSR. */
static const uint32_t synth[4] = {614440960U, 610080582U, 610080582U, 615164587U};
static const uint32_t csr[4] = {0x00128201U, 0x00188101U, 0x00308201U, 0x00168101U};

/* Dividers: [0] out of reset, [3] factor from the register, [9:8] source, [20:16] factor. */
static const struct {
    uint16_t off;
    uint32_t value;
} dividers[] = {
    {0x130, 0x00010309U},   /* clk_c906_0: MPLL / 1 = 850 MHz (selected below) */
    {0x138, 0x00020209U},   /* clk_c906_1: DISPPLL / 2 = 594 MHz (selected below) */
    {0x054, 0x00030309U},   /* clk_tpu: 500 MHz */
    {0x048, 0x00030009U},   /* clk_cpu_axi0: FPLL / 3 = 500 MHz */
    {0x064, 0x00040009U},   /* clk_emmc: FPLL / 4 = 375 MHz */
    {0x088, 0x00080009U},   /* clk_spi_nand: FPLL / 8 = 187.5 MHz */
    {0x098, 0x00120009U},   /* clk_sdma_aud0: APLL / 18 = 24.576 MHz */
    {0x120, 0x000F0009U},   /* clk_pwm_src: FPLL / 15 = 100 MHz */
    {0x0A8, 0x00010009U},   /* clk_cam0_200 (UARTs): crystal / 1 = 25 MHz */
    {0x0C8, 0x00030009U},   /* clk_axi_vip: MIPIMPLL / 3 = 300 MHz */
    {0x110, 0x00020209U},   /* clk_src_vip_sys_2: DISPPLL / 2 = 594 MHz */
    {0x144, 0x00030209U},   /* clk_src_vip_sys_4: DISPPLL / 3 = 396 MHz */
    {0x0E4, 0x00030209U},   /* clk_axi_video_codec: CAM1PLL / 3 = 360 MHz */
    {0x0EC, 0x00030009U},   /* clk_vc_src0: 396 MHz */
    {0x0D0, 0x00060209U},   /* clk_src_vip_sys_0: DISPPLL / 6 = 198 MHz */
    {0x0D8, 0x00030009U},   /* clk_src_vip_sys_1: MIPIMPLL / 3 = 300 MHz */
    {0x140, 0x00030009U},   /* clk_src_vip_sys_3: MIPIMPLL / 3 = 300 MHz */
    {0x0B8, 0x00050009U},   /* clk_axi4: FPLL / 5 = 300 MHz */
    {0x12C, 0x00050009U},   /* clk_src_rtc_sys_0: FPLL / 5 = 300 MHz */
};

static bool settled(void)
{
    const uint32_t g2 = REG32(PLL_G2 + PLL_STATUS), g6 = REG32(PLL_G6 + PLL_STATUS);
    return (g2 & (PLL_G2_LOCKS | 0x1FU)) == PLL_G2_LOCKS && (g6 & (PLL_G6_LOCKS | 0x7U)) == PLL_G6_LOCKS;
}

void sg2002_clock_init(void)
{
    REG32(CLK_BYP_0) = 0xFFFFFFFFU;
    REG32(CLK_BYP_1) = 0x3FU;                    /* bits 6, 7: the C906s, kept off the crystal */

    REG32(PLL_G2 + 0x08) = 0x05488101U;          /* MIPIMPLL: 900 MHz */
    REG32(PLL_G2 + 0x40) = 0x3FU;                /* synthesizers on, from MIPIMPLL / 1 */
    for (uint32_t i = 0; i < 4U; i++) {
        const uint32_t ctrl = PLL_G2 + 0x50U + 0x10U * i;
        REG32(ctrl + 4U) = synth[i];
        REG32(ctrl) = (REG32(ctrl) | 1U) & ~(1U << 4);   /* load the setting; not bypassed */
        REG32(PLL_G2 + 0x0CU + 4U * i) = csr[i];
    }
    REG32(PLL_G2) &= ~0x00011111U;               /* G2 PLLs powered */
    REG32(PLL_G6 + 0x08) = 0x00448101U;          /* MPLL: 850 MHz */
    REG32(PLL_G6 + 0x0C) = 0x00448101U;          /* TPLL: 850 MHz */

    for (uint32_t i = 0; i < sizeof dividers / sizeof dividers[0]; i++) {
        REG32(CLK_DIV(dividers[i].off)) = dividers[i].value;
    }
    REG32(PLL_G2 + 0xA0) &= ~(1U << 2);          /* MIPIMPLL / 3 output on */
    REG32(PLL_G2 + 0xAC) &= ~((1U << 1) | (1U << 2));   /* CAM0PLL / 2 and / 3 outputs on */

    const uint64_t start = sg_time();
    while (sg_time() - start < SETTLE || (!settled() && sg_time() - start < LOCK_TIMEOUT)) {
    }

    REG32(CLK_SEL_0) = CLK_SEL_C906_0 | CLK_SEL_C906_1;
    REG32(CLK_BYP_0) = 0;
    REG32(CLK_BYP_1) = 0;
}
