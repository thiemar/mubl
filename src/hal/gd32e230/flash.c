/* GD32E23x User Manual, sections 2.3.3–2.3.6. Use 1 KiB page erases and single,
 * aligned 32-bit stores. update.c verifies data and commits the initial stack pointer last. */
#include "hal/hal.h"

#ifdef MUBL_FMC_MODEL
uint32_t fmc_read(uint32_t addr);
void fmc_write(uint32_t addr, uint32_t value);
#else
#include "gd32e230.h"
#define fmc_read(addr) REG32(addr)
#define fmc_write(addr, value) (REG32(addr) = (value))
#endif

#define FMC_WS   0x40022000U
#define FMC_KEY  0x40022004U
#define FMC_STAT 0x4002200CU
#define FMC_CTL  0x40022010U
#define FMC_ADDR 0x40022014U

enum {
    PAGE_SIZE = 1024U,
    PGW = 1U << 15,
    BUSY = 1U, PGERR = 1U << 2, PGAERR = 1U << 3, WPERR = 1U << 4, ENDF = 1U << 5,
    STATUS_FLAGS = ENDF | PGERR | PGAERR | WPERR,
    PG = 1U, PER = 1U << 1, START = 1U << 6, LK = 1U << 7,
};

MUBL_STATIC_ASSERT(MUBL_FLASH_GRANULE == 4, "GD32E230 programs 32-bit words");
MUBL_STATIC_ASSERT(MUBL_APP_BASE % PAGE_SIZE == 0 && MUBL_APP_SIZE % PAGE_SIZE == 0,
                   "the application region must be whole pages");

static uint32_t wait_idle(void)
{
    uint32_t status;
    do {
        status = fmc_read(FMC_STAT);
    } while (status & BUSY);
    return status;
}

static bool begin(void)
{
    wait_idle();
    if (fmc_read(FMC_CTL) & LK) {
        fmc_write(FMC_KEY, 0x45670123U);
        fmc_write(FMC_KEY, 0xCDEF89ABU);
        if (fmc_read(FMC_CTL) & LK) return false;
    }
    fmc_write(FMC_STAT, STATUS_FLAGS);              /* write-one-to-clear */
    return true;
}

static bool finish(void)
{
#ifndef MUBL_FMC_MODEL
    __asm volatile("dsb" ::: "memory");             /* complete the command/data store before polling */
#endif
    const uint32_t flags = wait_idle() & STATUS_FLAGS;
    fmc_write(FMC_STAT, STATUS_FLAGS);
    fmc_write(FMC_CTL, LK);                        /* leave both PG and PER clear */
    return flags == ENDF;
}

void hal_flash_sector(uint32_t addr, uint32_t* start, uint32_t* end)
{
    *start = addr & ~(PAGE_SIZE - 1U);
    *end = *start + PAGE_SIZE;
}

bool hal_flash_erase(uint32_t start)
{
    if (start - MUBL_APP_BASE >= MUBL_APP_SIZE || start % PAGE_SIZE != 0U) return false;
    if (!begin()) return false;
    fmc_write(FMC_ADDR, start);
    fmc_write(FMC_CTL, PER);
    fmc_write(FMC_CTL, PER | START);
    return finish();
}

bool hal_flash_program(uint32_t addr, const uint8_t* data)
{
    if (addr - MUBL_APP_BASE >= MUBL_APP_SIZE || addr % MUBL_FLASH_GRANULE != 0U) return false;
    if (!begin()) return false;
    fmc_write(FMC_WS, fmc_read(FMC_WS) & ~PGW);    /* preserve wait states and prefetch */
    fmc_write(FMC_CTL, PG);
    fmc_write(addr, mubl_get32(data));
    return finish();
}
