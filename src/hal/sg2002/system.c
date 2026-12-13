/*
 * SG2002 system services for µBL on the small C906: time, reset, LED, unique ID, the jump to the
 * application, and the chip side of the USB device.
 *
 * Time is the `time` CSR (the 25 MHz crystal), so nothing needs an interrupt: µBL runs with
 * interrupts off.  hal_reset restarts µBL alone: the small core resets itself and starts again at
 * mubl_little_entry, while the memory (application, handoff block) and the big core's loop stay as
 * they are.  The application starts on the small core with interrupts off, the instruction cache
 * on (invalidated), the data cache off, and the clocks at the operating point sg2002_clock_init
 * set; µBL does not undo the chip set-up it did for it.
 *
 * With the application region in the DDR (flash.c), µBL first waits for the big core to finish
 * training it, and reads the region only once the DDR is ready: before that, and if training
 * failed, hal_guarded fails as a flash with an uncorrectable error would, so µBL finds no
 * application and waits for one, which it then cannot store.
 */
#include "sg2002.h"
#include "app_region.h"

#define DDR_WAIT_MS 200U                 /* training and the staged copy take under 10 ms */

static uint64_t time0;
#ifdef MUBL_LED_PIN
static uint32_t led_mux;              /* the LED pad's function before µBL took it */
#endif

/* ---- Pins ------------------------------------------------------------------------------------ */

#if defined(MUBL_LED_PIN) || defined(MUBL_HOLD_PIN)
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

/* Every guarded access is to the application region (image.c, update.c, proto_serial.c). */
bool hal_guarded(void (*fn)(void*), void* arg)
{
    if (!sg2002_app_ready()) return false;       /* the DDR is not there (yet) */
    fn(arg);                          /* SRAM and the DDR have no ECC faults to catch */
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

/* Watchdog 0 resets the chip (and so needs the host or the SD card to load µBL again): started only
 * with MUBL_WATCHDOG.  Its period is 2^(16 + TORR) crystal cycles. */
void hal_watchdog_refresh(void)
{
#if MUBL_WATCHDOG
    REG32(WDT0 + WDT_CRR) = WDT_KICK;
#endif
}

static void watchdog_init(void)
{
#if MUBL_WATCHDOG
    uint32_t top = 0;
    while (top < 15U && (1ULL << (16U + top)) < (uint64_t)MUBL_WATCHDOG_MS * (TIME_HZ / 1000U)) top++;
    REG32(TOP_SYS_CTRL) |= SYS_CTRL_WDT_RESET;
    REG32(WDT0 + WDT_TORR) = top | (top << 4);
    REG32(WDT0 + WDT_CR) = (7U << 2) | 1U;           /* reset on timeout, 256-cycle pulse, on */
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

/* The small core resets itself: SOFT_CPUAC_RSTN pulses the reset of each CPU written as 0. */
void hal_reset(void)
{
    __asm__ volatile("fence rw, rw" ::: "memory");
    REG32(SOFT_CPUAC_RSTN) = CPU_RST_ALL & ~CPU_RST_CPUSYS2;
    for (;;) {
    }
}

/* A cold start trains the DDR on the big core while µBL starts here (6 ms on the Nano, plus the
 * copy of an application staged in fip.bin): wait for the result before µBL looks for the
 * application, but not for ever (a big core stuck in training leaves the region refused). */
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
#ifdef MUBL_HOLD_PIN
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
}

/* The image starts with its initial stack pointer and entry address, 32 bits each (image.c). */
void hal_start_app(void)
{
    const uint32_t* app = (const uint32_t*)(uintptr_t)MUBL_APP_BASE;
    const uintptr_t sp = app[0], entry = app[1];
    sg_icache_invalidate_all();
    __asm__ volatile(
        "mv sp, %0\n"
        "jr %1\n" ::"r"(sp), "r"(entry) : "memory");
    for (;;) {
    }
}

/* ---- USB: the chip side of the device (usb_otg.c) --------------------------------------------- */

bool sg2002_usb_start(void)
{
    /* A B-device with VBUS present, whatever the ID and VBUS pins say. */
    REG32(TOP_USB_PHY_CTRL) |= USB_PHY_VBUS_VALID | USB_PHY_ID_OVERRIDE | USB_PHY_ID_VALUE;
    return true;
}

void sg2002_usb_stop(void)
{
}
