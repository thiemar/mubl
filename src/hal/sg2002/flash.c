/*
 * The SG2002 has no flash: the application region is RAM, "erased" to 0xFF and "programmed" by
 * plain stores (the small core's data cache is off, so they reach the memory at once).
 *
 * On the LicheeRV Nano the region is in the DDR (boards/licheervnano/board.h), where the
 * application also runs.  The big core trains the DDR at a cold start while µBL starts on the
 * small core; until training has ended, and for good if it failed, the region is not there and
 * every erase and program is refused (sg2002_app_ready).  The DDR keeps the application across a
 * restart of the small core (µBL's or the application's) but not across a reset of the chip, which
 * trains it again: an application can travel in fip.bin after µBL (tools/sg2002_fip.py make --app),
 * and the big core copies it from the SRAM to the region before it reports the DDR ready (park.c).
 * A board may keep the region in SRAM instead, where it lasts until the chip resets.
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
