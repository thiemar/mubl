/* Private register interface shared by all cold-start phases. */
#ifndef SG2002_DDR_INTERNAL_H
#define SG2002_DDR_INTERNAL_H

#include "ddr.h"
#include <stdbool.h>

#if !defined(DDR_BUILD) || !defined(DDR_FAMILY)
#error "Define the DDR build and platform family"
#endif
#if DDR_FAMILY != 180 && DDR_FAMILY != 181
#error "Select CV180x (180) or CV181x (181)"
#endif
#if DDR_BUILD != 0 && DDR_BUILD != 1 && DDR_BUILD != 1333 && DDR_BUILD != 1866 && \
    DDR_BUILD != 2133 && !(DDR_BUILD == 1600 && DDR_FAMILY == 181)
#error "Unsupported DDR configuration for this platform"
#endif

#define DDR_PHY  0x08000000U
#define DDR_CTL  0x08004000U
#define DDR_PLL  0x08006000U
#define DDR_TOP  0x0800A000U
#define DDR_BIST 0x08010000U

#ifdef DDR_HOST_TEST
uint32_t ddr_read(uint32_t address);
void ddr_write(uint32_t address, uint32_t value);
uint32_t ddr_counter(void);
#else
/* C906 M-mode device-register access with D-cache disabled. The trailing fence orders I/O and
 * drains pending stores before a halt loop or handoff. Each helper emits a single 32-bit access. */
static inline void ddr_fence(void)
{
    __asm__ volatile("fence iorw, iorw" ::: "memory");
}

static inline uint32_t ddr_read(uint32_t address)
{
    const uint32_t value = *(volatile uint32_t*)(uintptr_t)address;
    ddr_fence();
    return value;
}

static inline void ddr_write(uint32_t address, uint32_t value)
{
    *(volatile uint32_t*)(uintptr_t)address = value;
    ddr_fence();
}

static inline uint32_t ddr_counter(void)
{
    uintptr_t ticks;
    __asm__ volatile("rdtime %0" : "=r"(ticks) :: "memory");
    ddr_fence();   /* order time-CSR read before timer scratch write or next MMIO access */
    return (uint32_t)ticks;
}
#endif

static inline void ddr_update(uint32_t address, uint32_t mask, uint32_t value)
{
    const uint32_t old = ddr_read(address);
    ddr_write(address, (old & ~mask) | (value & mask));
}

/* Reads before a status poll gives up.  Training then carries on: the final BIST decides. */
#ifndef DDR_POLL_LIMIT
#define DDR_POLL_LIMIT 10000000U
#endif

static inline uint32_t ddr_poll(uint32_t address, uint32_t mask, uint32_t expected)
{
    uint32_t value = 0;
    for (uint32_t tries = 0; tries < DDR_POLL_LIMIT; tries++) {
        value = ddr_read(address);
        if ((value & mask) == expected) break;
    }
    return value;
}

void ddr_vectors(unsigned vendor, unsigned package);
void ddr_train(bool ddr3);
void ddr_gate_clocks(void);
bool ddr_final_tests(void);
int ddr_finish(sg2002_ddr_info_t* info, unsigned generation);

#endif
