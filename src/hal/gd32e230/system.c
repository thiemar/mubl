/* GD32E230 Cortex-M23 startup and board services. The internal 8 MHz
 * oscillator clocks the processor, USART0 and the polled timers. */
#include "gd32e230.h"
#include "hal/hal.h"

#define SYST_CSR   REG32(0xE000E010U)
#define SYST_RVR   REG32(0xE000E014U)
#define SYST_CVR   REG32(0xE000E018U)
#define NVIC_ICER(n) REG32(0xE000E180U + (n) * 4U)
#define NVIC_ICPR(n) REG32(0xE000E280U + (n) * 4U)
#define SCB_ICSR   REG32(0xE000ED04U)
#define SCB_VTOR   REG32(0xE000ED08U)
#define SCB_AIRCR  REG32(0xE000ED0CU)
#define FMC_OBSTAT REG32(0x4002201CU)
#define FWDGT_CTL  REG32(0x40003000U)
#define FWDGT_PSC  REG32(0x40003004U)
#define FWDGT_RLD  REG32(0x40003008U)
#define FWDGT_STAT REG32(0x4000300CU)
#define RCU_APB1RST REG32(0x40021010U)
#define RCU_APB1EN  REG32(0x4002101CU)
#define RCU_TIMER2  (1U << 1)             /* APB1 */
#define TIMER2      0x40000400U
#define TIMER2_CTL0  REG32(TIMER2 + 0x00U)
#define TIMER2_SWEVG REG32(TIMER2 + 0x14U)
#define TIMER2_CNT   REG32(TIMER2 + 0x24U)
#define TIMER2_PSC   REG32(TIMER2 + 0x28U)
#define TIMER2_CAR   REG32(TIMER2 + 0x2CU)

extern void _estack(void);
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
void Reset_Handler(void);

static void (*const vectors[16])(void) __attribute__((section(".isr_vector"), used)) = {
    _estack, Reset_Handler, hal_reset, hal_reset, 0, 0, 0, 0, 0, 0, 0, hal_reset, 0, 0, hal_reset, hal_reset
};

static uint32_t gpio_clocks;
static uint32_t elapsed_ms;

static void quiesce(void)
{
    SYST_CSR = 0;
    SYST_RVR = 0;
    SYST_CVR = 0;
    /* The E230 implements external IRQs through 34 inclusive. */
    for (unsigned i = 0; i < 2U; i++) {
        NVIC_ICER(i) = 0xFFFFFFFFU;
        NVIC_ICPR(i) = 0xFFFFFFFFU;
    }
    SCB_ICSR = (1U << 25) | (1U << 27);    /* clear pending SysTick and PendSV */
}

__attribute__((noreturn)) void Reset_Handler(void)
{
    __asm volatile("cpsid i" ::: "memory");
    uint32_t* s = &_sidata;
    for (uint32_t* d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
    quiesce();
    SCB_VTOR = (uint32_t)(uintptr_t)vectors;
    __asm volatile("dsb\n isb\n cpsie i" ::: "memory");
    main();
    hal_reset();
}

void hal_reset(void)
{
    __asm volatile("dsb" ::: "memory");
    SCB_AIRCR = 0x05FA0004U;   /* VECTKEY | SYSRESETREQ */
    __asm volatile("dsb" ::: "memory");
    for (;;) {}
}

bool hal_guarded(void (*fn)(void*), void* arg)
{
    fn(arg);
    return true;
}

static void reset_timer2(void)
{
    RCU_APB1RST |= RCU_TIMER2;
    RCU_APB1RST &= ~RCU_TIMER2;
}

static void timers_init(void)
{
    RCU_APB1EN |= RCU_TIMER2;
    reset_timer2();
    TIMER2_PSC = IRC8M_HZ / 1000U - 1U;
    TIMER2_CAR = 0xFFFFU;
    TIMER2_SWEVG = 1U;                       /* latch the prescaler and clear the counter */
    elapsed_ms = 0;
    TIMER2_CTL0 = 1U;

    SYST_RVR = 0xFFFFFFU;
    SYST_CVR = 0;
    SYST_CSR = 1U;                           /* HCLK/8 = 1 MHz, no interrupt */
}

uint32_t hal_millis(void)
{
    /* The single-threaded protocol loop samples the timer between commands
     * and after each page erase, well inside its 65.536-second wrap period. */
    const uint16_t count = (uint16_t)TIMER2_CNT;
    elapsed_ms += (uint16_t)(count - (uint16_t)elapsed_ms);
    return elapsed_ms;
}

void hal_delay_us(uint32_t us)
{
    uint32_t last = SYST_CVR;
    while (us) {
        uint32_t now = SYST_CVR;
        uint32_t elapsed = (last - now) & 0xFFFFFFU;
        if (elapsed >= us) break;
        us -= elapsed;
        last = now;
    }
}

void hal_watchdog_refresh(void)
{
    /* The polled main loop can run more often than seven IRC40K periods,
     * the required minimum time between writes to the reload command. */
    static uint32_t last_reload;
    const uint32_t now = hal_millis();
    if (now - last_reload >= 2U) {
        FWDGT_CTL = 0xAAAAU;
        last_reload = now;
    }
}

static void watchdog_init(void)
{
    /* OB_USER.nWDG_SW is bit 8 of the read-only option shadow. */
    if (!MUBL_WATCHDOG && (FMC_OBSTAT & (1U << 8))) return;
    const uint32_t ms = MUBL_WATCHDOG_MS > 26208U ? 26208U : MUBL_WATCHDOG_MS;
    FWDGT_CTL = 0xCCCCU;                   /* start the free watchdog and IRC40K */
    FWDGT_CTL = 0x5555U;                   /* enable prescaler and reload writes */
    FWDGT_PSC = 6U;                        /* divide IRC40K by 256 */
    FWDGT_RLD = (ms * 40U + 254U) / 256U;  /* timeout = (reload * 256 + 1) / IRC40K */
    for (uint32_t i = 0; i < 100000U; i++) {
        if (!(FWDGT_STAT & 3U)) {
            FWDGT_CTL = 0xAAAAU;
            return;
        }
    }
    hal_reset();
}

void hal_unique_id(uint8_t out[16])
{
    /* The electronic signature must be read with aligned 32-bit accesses. */
    for (unsigned i = 0; i < 3U; i++) {
        uint32_t word = REG32(0x1FFFF7ACU + i * 4U);
        mubl_put32(out + i * 4U, word);
    }
    mubl_put32(out + 12, 0U);
}

uint32_t hal_idcode(void)
{
    const uint32_t clocks = RCU_APB2EN;
    RCU_APB2EN = clocks | RCU_DBGMCU;
    (void)RCU_APB2EN;
    const uint32_t id = REG32(0x40015800U);  /* DBG_ID */
    RCU_APB2EN = clocks;
    return id;
}

static void field(volatile uint32_t* reg, unsigned width, unsigned index, uint32_t value)
{
    const unsigned shift = width * index;
    *reg = (*reg & ~(((1U << width) - 1U) << shift)) | (value << shift);
}

enum { INPUT, OUTPUT, AF };

static void pin_config(uint16_t pin, unsigned mode, unsigned pull, bool level)
{
    const unsigned port = MUBL_PIN_PORT(pin), n = MUBL_PIN_NUM(pin);
    const uint32_t base = GPIO_BASE(port);
    gpio_clocks |= RCU_GPIO(port);
    RCU_AHBEN |= RCU_GPIO(port);
    (void)RCU_AHBEN;
    if (mode == OUTPUT) GPIO_BOP(port) = 1U << (n + (level ? 0U : 16U));
    if (mode == AF) field(&REG32(base + 0x20U + (n / 8U) * 4U), 4U, n % 8U, MUBL_PIN_AF(pin));
    field(&REG32(base + 0x04U), 1U, n, 0U);              /* push-pull */
    field(&REG32(base + 0x08U), 2U, n, mode == AF ? 3U : 0U);
    field(&REG32(base + 0x0CU), 2U, n, pull);
    field(&REG32(base), 2U, n, mode);                    /* switch mode last */
}

void gd32_pin_af(uint16_t pin, bool pull_up) { pin_config(pin, AF, pull_up ? 1U : 0U, false); }

void hal_led(bool on)
{
#ifdef MUBL_LED_PIN
    GPIO_BOP(MUBL_PIN_PORT(MUBL_LED_PIN)) = 1U << (MUBL_PIN_NUM(MUBL_LED_PIN) + (on == MUBL_LED_ON ? 0U : 16U));
#else
    (void)on;
#endif
}

bool hal_hold_pin(void)
{
#ifdef MUBL_HOLD_PIN
    return ((GPIO_ISTAT(MUBL_PIN_PORT(MUBL_HOLD_PIN)) >> MUBL_PIN_NUM(MUBL_HOLD_PIN)) & 1U) == MUBL_HOLD_LEVEL;
#else
    return false;
#endif
}

static void wait_clock(volatile uint32_t* reg, uint32_t mask, uint32_t expected)
{
    for (unsigned i = 0; i < 100000U; i++) {
        if ((*reg & mask) == expected) return;
    }
    hal_reset();
}

void hal_init(void)
{
    RCU_CTL0 |= 1U;                                    /* IRC8MEN */
    wait_clock(&RCU_CTL0, 2U, 2U);                     /* IRC8MSTB */
    RCU_CFG0 &= ~3U;                                   /* switch system clock to IRC8M */
    wait_clock(&RCU_CFG0, 3U << 2, 0U);
    RCU_CFG0 &= ~(0x3FFU << 4);                        /* undivided AHB / APB1 / APB2 */
    RCU_CFG2 &= ~3U;                                   /* USART0 clock from APB2 */
    watchdog_init();
    timers_init();
#ifdef MUBL_LED_PIN
    pin_config(MUBL_LED_PIN, OUTPUT, 0, !MUBL_LED_ON);
#endif
#ifdef MUBL_HOLD_PIN
    pin_config(MUBL_HOLD_PIN, INPUT, MUBL_HOLD_LEVEL ? 2U : 1U, false);
#endif
#ifdef MUBL_OUTPUT_PINS
    static const struct { uint16_t pin; uint8_t level; } outputs[] = {MUBL_OUTPUT_PINS};
    for (unsigned i = 0; i < sizeof outputs / sizeof outputs[0]; i++) {
        pin_config(outputs[i].pin, OUTPUT, 0, outputs[i].level != 0U);
    }
#endif
}

void hal_deinit(void)
{
    __asm volatile("cpsid i" ::: "memory");
    quiesce();
    reset_timer2();
    RCU_APB1EN &= ~RCU_TIMER2;
    RCU_AHBRST |= gpio_clocks;
    RCU_AHBRST &= ~gpio_clocks;
    RCU_AHBEN &= ~gpio_clocks;
}

void hal_start_app(void)
{
    const uint32_t* app = (const uint32_t*)(uintptr_t)MUBL_APP_BASE;
    const uint32_t sp = app[0], entry = app[1];
    SCB_VTOR = MUBL_APP_BASE;
    __asm volatile("dsb\n msr msp, %0\n msr control, %2\n isb\n cpsie i\n bx %1"
                   :: "r"(sp), "r"(entry), "r"(0U) : "memory");
    __builtin_unreachable();
}
