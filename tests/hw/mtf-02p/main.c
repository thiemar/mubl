/* MTF-02P, 115200 baud, 8N1. Send 'p' to exercise a TIMER2 rollover. */
#include "hal/hal.h"

#define TIMER2_CNT (*(volatile uint32_t*)0x40000424U)

int main(void)
{
    static const uint8_t ok[] = "mubl uart and timer carry ok\r\n";
    static const uint8_t fail[] = "mubl timer carry failed\r\n";
    hal_init();
    hal_uart_start(0, 115200);
    for (;;) {
        int c = hal_uart_getc(0);
        hal_watchdog_refresh();
        if (c != 'p') continue;

        TIMER2_CNT = 0xFFFCU;                  /* four milliseconds before rollover */
        const uint32_t start = hal_millis();
        uint32_t now;
        do { now = hal_millis(); } while (now - start < 10U);
        hal_delay_us(200);
        if ((uint16_t)(now >> 16) == (uint16_t)((start >> 16) + 1U)) {
            hal_uart_write(0, ok, sizeof ok - 1U);
        } else {
            hal_uart_write(0, fail, sizeof fail - 1U);
        }
    }
}
