/*
 * SG2002 volatile application-region storage (RAM-backed flash emulation).
 *
 * Erasing fills 4 KiB sectors with 0xFF and programming performs 64-bit stores directly to
 * uncached memory (small-core D-cache is disabled).
 *
 * On licheervnano the application region resides in DDR (boards/licheervnano/board.h). Erase and
 * program calls are rejected until big-core DDR training succeeds (sg2002_app_ready()). DDR
 * contents survive small-core resets but are lost on a full chip reset; persistent boot images can
 * be staged in fip.bin (tools/sg2002_fip.py make --app) and copied to DDR on cold boot (park.c).
 * Boards may alternatively place MUBL_APP_BASE in SRAM.
 */
#include "sg2002.h"
#include "app_region.h"

#define SECTOR 4096U

MUBL_STATIC_ASSERT(MUBL_FLASH_GRANULE == 8, "SRAM is programmed in 8-byte units");
MUBL_STATIC_ASSERT(MUBL_APP_BASE % SECTOR == 0 && MUBL_APP_SIZE % SECTOR == 0,
                   "the application region must be whole 4 KiB sectors");

static bool inside(uint32_t addr, uint32_t align)
{
    return addr >= MUBL_APP_BASE && addr - MUBL_APP_BASE < MUBL_APP_SIZE && addr % align == 0U &&
           sg2002_app_ready();
}

void hal_flash_sector(uint32_t addr, uint32_t* start, uint32_t* end)
{
    *start = addr & ~(SECTOR - 1U);
    *end = *start + SECTOR;
}

bool hal_flash_erase(uint32_t start)
{
    if (!inside(start, SECTOR)) return false;
    volatile uint64_t* p = (volatile uint64_t*)(uintptr_t)start;
    for (uint32_t i = 0; i < SECTOR / 8U; i++) p[i] = ~0ULL;
    return true;
}

bool hal_flash_program(uint32_t addr, const uint8_t* data)
{
    if (!inside(addr, MUBL_FLASH_GRANULE)) return false;
    uint64_t v = 0;
    for (uint32_t i = 0; i < 8U; i++) v |= (uint64_t)data[i] << (8U * i);
    *(volatile uint64_t*)(uintptr_t)addr = v;
    return true;
}
