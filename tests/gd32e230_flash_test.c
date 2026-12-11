/* Run the GD32 driver against the FMC command and W1C status semantics, including
 * pre-existing flags, busy intervals, refused unlocks and operation failures. */
#include <assert.h>
#include <stdio.h>
#include "hal/hal.h"

enum { WS = 0x40022000U, KEY = WS + 4, STAT = WS + 12, CTL = WS + 16, ADDR = WS + 20 };
enum { BUSY = 1, ERRORS = 0x1C, DONE = 0x20, PG = 1, PER = 2, START = 0x40, LOCK = 0x80 };
static uint32_t control, wait_states, status, page_addr, written_addr, written_value;
static uint32_t busy_reads, next_flags, key_step, writes;
static bool refuse_unlock;

uint32_t fmc_read(uint32_t addr)
{
    if (addr == STAT && busy_reads) {
        --busy_reads;
        return BUSY;
    }
    switch (addr) {
    case STAT: return status;
    case CTL: return control;
    case WS: return wait_states;
    default: assert(0); return 0;
    }
}

void fmc_write(uint32_t addr, uint32_t value)
{
    ++writes;
    assert(!busy_reads);
    if (addr == KEY) {
        assert(control == LOCK);
        assert(value == (key_step ? 0xCDEF89ABU : 0x45670123U));
        if (++key_step == 2) {
            key_step = 0;
            if (!refuse_unlock) control = 0;
        }
    } else if (addr == STAT) {
        assert(!(value & ~(ERRORS | DONE)));
        status &= ~value;
    } else {
        assert(control != LOCK);
        switch (addr) {
        case CTL:
            if (value == (PER | START)) {
                assert(control == PER && page_addr && !status);
                busy_reads = 2;
                status = next_flags;
            } else {
                assert(value == PER || value == PG || value == LOCK);
            }
            control = value;
            break;
        case WS: wait_states = value; break;
        case ADDR: page_addr = value; break;
        default:
            assert(control == PG && wait_states == 0x32U && !status);
            written_addr = addr;
            written_value = value;
            busy_reads = 2;
            status = next_flags;
        }
    }
}

int main(void)
{
    const uint32_t start = MUBL_APP_BASE, end = start + MUBL_APP_SIZE;
    const uint8_t data[] = {0, 0x12, 0x34, 0x56, 0x78};
    uint32_t lo, hi;
    hal_flash_sector(end - 1, &lo, &hi);
    assert(lo == end - 1024 && hi == end);
    assert(!hal_flash_erase(start - 1024) && !hal_flash_erase(start + 4) && !hal_flash_erase(end));
    assert(!hal_flash_program(start - 4, data) && !hal_flash_program(start + 2, data));
    assert(!hal_flash_program(end, data) && !hal_flash_program(0xFFFFFFFCU, data));
    assert(writes == 0);

    control = LOCK;
    status = ERRORS | DONE;
    busy_reads = 2;
    refuse_unlock = true;
    assert(!hal_flash_erase(start) && control == LOCK && page_addr == 0);
    refuse_unlock = false;
    next_flags = DONE;
    assert(hal_flash_erase(lo) && page_addr == lo && control == LOCK && !status);
    wait_states = 0x8032U;                          /* enter in 64-bit mode with prefetch and wait states */
    assert(hal_flash_program(end - 4, data + 1) && written_value == 0x78563412U);
    assert(written_addr == end - 4 && control == LOCK && !status);
    for (uint32_t flag = 4; flag <= 16; flag <<= 1) {
        next_flags = DONE | flag;
        assert(!hal_flash_program(start, data) && control == LOCK && !status);
        assert(!hal_flash_erase(start) && control == LOCK && !status);
    }
    next_flags = 0;                                 /* hardware ignored the write */
    assert(!hal_flash_program(start, data) && control == LOCK);
    puts("ok");
    return 0;
}
