/*
 * The big C906: after the boot ROM starts µBL there, it sets the clocks, starts the small C906
 * (where µBL runs), trains the DDR while µBL starts, and then waits in this file's loop for jobs
 * (app/mubl_sg2002.h).  Whatever happens to the DDR, µBL runs: a memory that is not there or fails
 * its tests is reported in the park block, and one that never answers a poll stops this core only.
 *
 * Everything here before the small core starts runs before .data and .bss exist: it uses only
 * the stack (in the park block) and constants.
 *
 * A C906 store can stay in the core's store buffer indefinitely while the core goes on with no
 * further barrier (measured on the board: 0.2 s and more), so every store the other core must see
 * is followed by a fence, not only preceded by one.
 */
#include "sg2002.h"
#include "ddr/ddr.h"
#include "mubl_sg2002.h"

#define PARK mubl_sg2002_park()
#define POLL_TICKS (TIME_HZ / 500000U)          /* 2 µs between looks at the block */

MUBL_STATIC_ASSERT(offsetof(mubl_sg2002_park_t, ddr_magic) == 88, "preserve the job and fault ABI");
MUBL_STATIC_ASSERT(sizeof(mubl_sg2002_park_t) == 128, "the DDR record fills the block's first 128 bytes");
MUBL_STATIC_ASSERT(sizeof(mubl_sg2002_park_t) + 1024 <= MUBL_SG2002_PARK_SIZE, "big-core stack too small");

extern char mubl_little_entry[];

/* Clean and invalidate the data cache, then leave it off. */
static void dcache_off(void)
{
    __asm__ volatile(".4byte 0x0030000b\n"        /* th.dcache.ciall */
                     ".4byte 0x0180000b\n"        /* th.sync */
                     "csrci 0x7c1, 2\n"           /* mhcr.DE = 0 */
                     ".4byte 0x0180000b\n"
                     ::: "memory");
}

/* As Sophgo's FSBL starts it (reset_c906l): held in reset, boot address set, released. */
static void start_little(void)
{
    const uintptr_t entry = (uintptr_t)mubl_little_entry;
    REG32(SOFT_CPU_RSTN) &= ~CPU_RST_CPUSYS2;
    REG32(SEC_C906L_CTRL) |= SEC_C906L_BOOT_ADDR_EN;
    REG32(SEC_C906L_ADDR_LO) = (uint32_t)entry;
    REG32(SEC_C906L_ADDR_HI) = (uint32_t)((uint64_t)entry >> 32);
    __asm__ volatile("fence iorw, iorw" ::: "memory");
    REG32(SOFT_CPU_RSTN) |= CPU_RST_CPUSYS2;
    __asm__ volatile("fence iorw, iorw" ::: "memory");
}

/* Orders what came before and pushes it out of the store buffer, for the other core to see. */
static void fence(void)
{
    __asm__ volatile("fence rw, rw" ::: "memory");
}

__attribute__((noreturn)) static void wait_for_jobs(void)
{
    for (;;) {
        if (PARK->state == MUBL_SG2002_BIG_POSTED) {
            PARK->state = MUBL_SG2002_BIG_BUSY;
            fence();
            sg_icache_invalidate_all();
            uint64_t (*const job)(uint64_t) = (uint64_t(*)(uint64_t))(uintptr_t)PARK->entry;
            const uint64_t result = job(PARK->arg);
            PARK->result = result;
            PARK->jobs = PARK->jobs + 1U;
            fence();
            PARK->state = MUBL_SG2002_BIG_DONE_;
            fence();
        }
        const uint64_t until = sg_time() + POLL_TICKS;
        while (sg_time() < until) {
        }
    }
}

#if DDR_BUILD != 0
/* Trains the DDR (destructive; the small core runs from the SRAM and uses none of it) and
 * publishes the result.  The size is published only after both final tests, the monitor start
 * and the board's own size check. */
static void train_ddr(void)
{
    sg2002_ddr_info_t info;
    const uint64_t start = sg_time();
    const int result = sg2002_ddr_boot(&info);
    const uint64_t ticks = sg_time() - start;
    uint32_t status = MUBL_SG2002_DDR_SIZE_ERROR;          /* SG2002_DDR_GEOMETRY */
    if (result == SG2002_DDR_UNSUPPORTED) {
        status = MUBL_SG2002_DDR_TYPE_ERROR;
    } else if (result == SG2002_DDR_TEST_FAILED) {
        status = MUBL_SG2002_DDR_TEST_ERROR;
    } else if (result == SG2002_DDR_OK) {
        status = MUBL_SG2002_DDR_READY;                    /* size_word is 6..10 */
#ifdef MUBL_SG2002_DDR_EXPECTED_MIB
        if ((1U << info.size_word) != MUBL_SG2002_DDR_EXPECTED_MIB) status = MUBL_SG2002_DDR_SIZE_ERROR;
#endif
    }
    PARK->ddr_conf = info.conf;
    PARK->ddr_efuse = info.efuse;
    PARK->ddr_chip_id = info.chip_id;
    PARK->ddr_vendor = info.vendor;
    PARK->ddr_rate = info.rate;
    PARK->ddr_size_word = info.size_word;
    PARK->ddr_ticks = ticks > UINT32_MAX ? UINT32_MAX : (uint32_t)ticks;
    fence();
    PARK->ddr_status = status;
    fence();
}
#endif

__attribute__((noreturn, used)) void sg2002_big_main(void)
{
    dcache_off();                     /* from here on what this core writes goes to the SRAM */
    sg2002_clock_init();
    volatile uint8_t* p = (volatile uint8_t*)PARK;
    for (uint32_t i = 0; i < sizeof(mubl_sg2002_park_t); i++) p[i] = 0;
    PARK->ddr_build = DDR_BUILD;
    PARK->ddr_status = DDR_BUILD != 0 ? MUBL_SG2002_DDR_TRAINING : MUBL_SG2002_DDR_OFF;
    PARK->ddr_magic = MUBL_SG2002_DDR_MAGIC;
    PARK->state = MUBL_SG2002_BIG_BUSY;          /* no jobs until training ends (magic unset) */
    fence();
    start_little();
#if DDR_BUILD != 0
    train_ddr();
#endif
    PARK->state = MUBL_SG2002_BIG_IDLE;
    fence();
    PARK->magic = MUBL_SG2002_PARK_MAGIC;
    fence();
    wait_for_jobs();
}

/* start.S big_trap, on a fresh stack: the job, this loop or the DDR training trapped. */
__attribute__((noreturn, used)) void sg2002_big_fault(uint64_t mcause, uint64_t mepc, uint64_t mtval)
{
    PARK->mcause = mcause;
    PARK->mepc = mepc;
    PARK->mtval = mtval;
    if (PARK->ddr_status == MUBL_SG2002_DDR_TRAINING) {
        PARK->ddr_status = MUBL_SG2002_DDR_TRAPPED;  /* not a job: the DDR is unusable */
    } else {
        PARK->jobs = PARK->jobs + 1U;
    }
    fence();
    PARK->state = MUBL_SG2002_BIG_FAULT_;
    fence();
    PARK->magic = MUBL_SG2002_PARK_MAGIC;        /* the loop takes jobs from here on */
    fence();
    wait_for_jobs();
}

/* start.S little_trap: a fault in µBL itself.  Noted for the application to report, then µBL
 * restarts. */
__attribute__((noreturn, used)) void sg2002_little_fault(uint64_t mcause, uint64_t mepc, uint64_t mtval)
{
    PARK->little_mcause = mcause;
    PARK->little_mepc = mepc;
    PARK->little_mtval = mtval;
    PARK->little_faults = PARK->little_faults + 1U;
    hal_reset();
}
