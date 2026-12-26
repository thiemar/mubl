/*
 * SG2002 small-C906 system services: monotonic time, core reset, GPIO/LED, eFuse UID, application
 * launch, and USB PHY setup.
 *
 * Time derives from the 25 MHz `time` CSR (no timer interrupt needed; µBL runs with interrupts
 * disabled). hal_reset() triggers an auto-clearing reset of the small C906 only, preserving DDR,
 * handoff RAM, and the big-core loop. Applications start in machine mode with interrupts disabled,
 * I-cache enabled and invalidated, D-cache disabled, and the clocks configured by
 * sg2002_clock_init().
 *
 * When the application region resides in DDR, hal_init() waits up to DDR_WAIT_MS for big-core
 * training to complete. If DDR is unavailable, hal_guarded() returns false so image validation
 * reports a flash error and µBL stays in bootloader mode.
 */
#include "sg2002.h"
#include "app_region.h"

#define DDR_WAIT_MS 200U                 /* DDR training and staged copy typically finish in <10 ms */

static uint64_t time0;
#ifdef MUBL_LED_PIN
static uint32_t led_mux;              /* saved PINMUX value for MUBL_LED_PIN */
#endif
#ifdef MUBL_HOLD_PIN
static uint32_t hold_mux;             /* saved PINMUX value for MUBL_HOLD_PIN */
#endif
#ifdef MUBL_OUTPUT_PINS
static const struct {
    uint32_t pin;
    uint8_t level;
} outputs[] = {MUBL_OUTPUT_PINS};
#define N_OUTPUTS (sizeof outputs / sizeof outputs[0])
static uint32_t output_mux[N_OUTPUTS];
#endif

/* ---- Pins ------------------------------------------------------------------------------------ */

#if defined(MUBL_LED_PIN) || defined(MUBL_HOLD_PIN) || defined(MUBL_OUTPUT_PINS)
static uint32_t gpio(uint32_t pin)
{
    return GPIO_PORT(MUBL_SG_PIN_PORT(pin));
}

static uint32_t bit(uint32_t pin)
{
    return 1U << MUBL_SG_PIN_NUM(pin);
}
#endif

/* ---- System ---------------------------------------------------------------------------------- */

/* Guarded application-region access (used by image.c, update.c, proto_serial.c). */
bool hal_guarded(void (*fn)(void*), void* arg)
{
    if (!sg2002_app_ready()) return false;       /* DDR application region not ready */
    fn(arg);                          /* SRAM and DDR do not raise ECC faults */
    return true;
}

uint32_t hal_millis(void)
{
    return (uint32_t)((sg_time() - time0) / (TIME_HZ / 1000U));
}

void hal_delay_us(uint32_t us)
{
    const uint64_t until = sg_time() + (uint64_t)us * (TIME_HZ / 1000000U);
    while (sg_time() < until) {
    }
}

/* Watchdog 0 performs a full chip reset (returning to the boot ROM).  A small-core reset does not
 * stop it, so one that the application started still runs here, and would cut an update short:
 * refresh it whether or not MUBL_WATCHDOG starts it here (no effect while it is off).
 * Timeout period is 2^(16 + TORR) cycles of the 25 MHz crystal. */
void hal_watchdog_refresh(void)
{
    REG32(WDT0 + WDT_CRR) = WDT_KICK;
}

static void watchdog_init(void)
{
#if MUBL_WATCHDOG
    uint32_t top = 0;
    while (top < 15U && (1ULL << (16U + top)) < (uint64_t)MUBL_WATCHDOG_MS * (TIME_HZ / 1000U)) top++;
    REG32(TOP_SYS_CTRL) |= SYS_CTRL_WDT_RESET;
    REG32(WDT0 + WDT_TORR) = top | (top << 4);
    REG32(WDT0 + WDT_CR) = (7U << 2) | 1U;           /* reset mode, 256-cycle pulse, enable */
    REG32(WDT0 + WDT_CRR) = WDT_KICK;
#endif
}

void hal_unique_id(uint8_t out[16])
{
    for (uint32_t i = 0; i < 4U; i++) mubl_put32(out + 4U * i, REG32(EFUSE_FTSN1 + 4U * i));
}

uint32_t hal_idcode(void)
{
    return REG32(TOP_CHIP_ID);
}

bool hal_hold_pin(void)
{
#ifdef MUBL_HOLD_PIN
    return ((REG32(gpio(MUBL_HOLD_PIN) + GPIO_EXT) & bit(MUBL_HOLD_PIN)) != 0U) == (MUBL_HOLD_LEVEL != 0);
#else
    return false;
#endif
}

void hal_led(bool on)
{
#ifdef MUBL_LED_PIN
    const uint32_t a = gpio(MUBL_LED_PIN) + GPIO_DR;
    if (on == (MUBL_LED_ON != 0)) {
        REG32(a) |= bit(MUBL_LED_PIN);
    } else {
        REG32(a) &= ~bit(MUBL_LED_PIN);
    }
#else
    (void)on;
#endif
}

/* Pulse auto-clearing reset for the small C906 (CPUSYS2) only. */
void hal_reset(void)
{
    if (sg_dcache_enabled()) sg_dcache_disable();
    __asm__ volatile("fence iorw, iorw" ::: "memory");
    REG32(SOFT_CPUAC_RSTN) = CPU_RST_ALL & ~CPU_RST_CPUSYS2;
    for (;;) {
    }
}

/* Wait up to DDR_WAIT_MS for big-core DDR training (and any staged copy) to finish before
 * validating the application image. */
static void wait_for_ddr(void)
{
#if SG2002_APP_IN_DDR
    const uint64_t until = sg_time() + (uint64_t)DDR_WAIT_MS * (TIME_HZ / 1000U);
    while (mubl_sg2002_ddr_status() == MUBL_SG2002_DDR_TRAINING && sg_time() < until) {
        hal_watchdog_refresh();
    }
#endif
}

void hal_init(void)
{
    time0 = sg_time();
    watchdog_init();
    wait_for_ddr();
#ifdef MUBL_OUTPUT_PINS
    for (uint32_t i = 0; i < N_OUTPUTS; i++) {
        const uint32_t p = outputs[i].pin;
        output_mux[i] = REG32(PINMUX + MUBL_SG_PIN_MUX(p));
        if (outputs[i].level != 0U) {
            REG32(gpio(p) + GPIO_DR) |= bit(p);
        } else {
            REG32(gpio(p) + GPIO_DR) &= ~bit(p);
        }
        REG32(gpio(p) + GPIO_DDR) |= bit(p);
        REG32(PINMUX + MUBL_SG_PIN_MUX(p)) = MUBL_SG_PIN_FN(p);
    }
#endif
#ifdef MUBL_HOLD_PIN
    hold_mux = REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_HOLD_PIN));
    REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_HOLD_PIN)) = MUBL_SG_PIN_FN(MUBL_HOLD_PIN);
    REG32(gpio(MUBL_HOLD_PIN) + GPIO_DDR) &= ~bit(MUBL_HOLD_PIN);
#endif
#ifdef MUBL_LED_PIN
    led_mux = REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_LED_PIN));
    hal_led(false);
    REG32(gpio(MUBL_LED_PIN) + GPIO_DDR) |= bit(MUBL_LED_PIN);
    REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_LED_PIN)) = MUBL_SG_PIN_FN(MUBL_LED_PIN);
#endif
}

void hal_deinit(void)
{
#ifdef MUBL_LED_PIN
    REG32(gpio(MUBL_LED_PIN) + GPIO_DDR) &= ~bit(MUBL_LED_PIN);
    REG32(gpio(MUBL_LED_PIN) + GPIO_DR) &= ~bit(MUBL_LED_PIN);
    REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_LED_PIN)) = led_mux;
#endif
#ifdef MUBL_HOLD_PIN
    REG32(PINMUX + MUBL_SG_PIN_MUX(MUBL_HOLD_PIN)) = hold_mux;
#endif
#ifdef MUBL_OUTPUT_PINS
    for (uint32_t i = 0; i < N_OUTPUTS; i++) {
        const uint32_t p = outputs[i].pin;
        REG32(gpio(p) + GPIO_DDR) &= ~bit(p);
        REG32(gpio(p) + GPIO_DR) &= ~bit(p);
        REG32(PINMUX + MUBL_SG_PIN_MUX(p)) = output_mux[i];
    }
#endif
}

/* Application image starts with two 32-bit words: initial SP and entry address (image.c). */
void hal_start_app(void)
{
    const uint32_t* app = (const uint32_t*)(uintptr_t)MUBL_APP_BASE;
    const uintptr_t sp = app[0], entry = app[1];
    if (sg_dcache_enabled()) sg_dcache_disable();
    sg_icache_invalidate_all();
    __asm__ volatile(
        "mv sp, %0\n"
        "jr %1\n" ::"r"(sp), "r"(entry) : "memory");
    for (;;) {
    }
}

/* ---- USB PHY integration (usb_otg.c) --------------------------------------------------------- */

bool sg2002_usb_start(void)
{
    /* Ensure USB AXI4 and APB clock gates are enabled, then force B-device mode and valid VBUS. */
    REG32(CLK_EN_1) |= CLK_EN1_AXI4_USB | CLK_EN1_APB_USB;
    __asm__ volatile("fence iorw, iorw" ::: "memory");
    REG32(TOP_USB_PHY_CTRL) |= USB_PHY_VBUS_VALID | USB_PHY_ID_OVERRIDE | USB_PHY_ID_VALUE;
    __asm__ volatile("fence iorw, iorw" ::: "memory");
    return true;
}

void sg2002_usb_stop(void)
{
}
