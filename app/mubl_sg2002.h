/*
 * SG2002 big-core job queue and DDR status interface (header-only; requires <stdint.h>, <stdbool.h>).
 *
 * µBL runs on the small C906 (C906L) and parks the big C906 (C906B) in a polling loop in SRAM that
 * monitors the park block at MUBL_SG2002_PARK_ADDR for single jobs:
 *
 *     uint64_t job(uint64_t arg);
 *
 * Jobs execute in machine mode with interrupts disabled, using the stack at the top of the park
 * block (MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE), with I-cache enabled (invalidated before
 * each job) and D-cache disabled. Jobs may enable D-cache while running; µBL cleans, invalidates,
 * and disables D-cache upon return or trap before publishing results to the park block. If a job
 * traps, the big core records the trap CSRs in the park block and resumes polling.
 *
 * Applications on the small core inherit this queue. Define MUBL_SG2002_PARK_ADDR to match the
 * board's bootloader header (boards/<board>/board.h) before including this file, and do not
 * overwrite the park block or µBL's SRAM code while the big core runs from them.
 *
 * An application executing from DDR may repurpose TPU SRAM (e.g., as TPU local memory) if it first
 * relocates the big core and restores SRAM before resetting the small core:
 *   1. Post a job that saves µBL's loop context (ra, sp, callee-saved registers, mtvec), switches
 *      to an application stack and trap vector in DDR, and waits there.
 *   2. Save µBL (MUBL_FLASH_BASE, MUBL_BL_SIZE), the handoff block, and the park block to DDR.
 *   3. Before resetting into µBL, quiesce all DMA masters accessing SRAM, copy the saved regions
 *      back to SRAM, and signal the big-core job to restore context and return to µBL's loop.
 *
 *   mubl_sg2002_big_ready()        returns true if the big core is parked and idle
 *   mubl_sg2002_big_run(job, arg)  submits job(arg) to the big core; returns false if busy
 *   mubl_sg2002_big_poll(&result)  returns MUBL_SG2002_BIG_RUNNING, _DONE (writes *result), or
 *                                  _FAULT (see mcause, mepc, mtval in mubl_sg2002_park())
 *
 * Cache coherency: µBL leaves the small core's D-cache disabled, while applications may enable
 * D-cache on either or both C906 cores. On RISC-V, the park-block helpers below inspect mhcr.DE
 * and automatically clean/invalidate the affected 64-byte park-block cache lines (with th.sync.s)
 * when D-cache is active, and fall back to memory fences otherwise. Call mubl_sg2002_park_sync()
 * before reading park-block fields directly (such as mcause/mepc/mtval or counters) with D-cache
 * enabled. Because C906 cores are not cache-coherent with each other or with DMA masters,
 * applications must manage coherency for any DDR buffers shared across cores or DMA.
 *
 * DDR status: on a cold chip boot, the big core trains DDR (src/hal/sg2002/ddr) concurrently with
 * small-core startup and refuses jobs until training finishes. Training overwrites DDR contents.
 * Small-core-only resets preserve DDR contents and the park-block record.
 *
 *   mubl_sg2002_ddr_status()       MUBL_SG2002_DDR_TRAINING while active, then _READY or an error
 *   mubl_sg2002_ddr_size()         usable bytes at MUBL_SG2002_DDR_BASE (0 unless _READY)
 *
 * Both cores leave DDR uncached during µBL execution. Applications that enable caching or share
 * DDR across cores or DMA masters must manage cache coherency explicitly.
 */
#ifndef MUBL_SG2002_APP_H
#define MUBL_SG2002_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifndef MUBL_SG2002_PARK_ADDR
#error "define MUBL_SG2002_PARK_ADDR to the bootloader board's value"
#endif

#define MUBL_SG2002_PARK_MAGIC 0x4B524150U   /* "PARK" */
#define MUBL_SG2002_BIG_IDLE 0x454C4449U     /* "IDLE": no job posted */
#define MUBL_SG2002_BIG_POSTED 0x54534F50U   /* "POST": job queued for big core */
#define MUBL_SG2002_BIG_BUSY 0x59535542U     /* "BUSY": big core executing job */
#define MUBL_SG2002_BIG_DONE_ 0x454E4F44U    /* "DONE": job returned */
#define MUBL_SG2002_BIG_FAULT_ 0x544C4146U   /* "FALT": job trapped */

#define MUBL_SG2002_DDR_BASE 0x80000000U
#define MUBL_SG2002_DDR_MAGIC 0x31524444U    /* "DDR1": DDR record populated */
enum {
    MUBL_SG2002_DDR_OFF = 0,          /* built without DDR support (DDR_CFG=none) */
    MUBL_SG2002_DDR_READY = 1,        /* trained, final BIST passed, expected size matched */
    MUBL_SG2002_DDR_TYPE_ERROR = 2,   /* eFuse/strap memory type incompatible with build */
    MUBL_SG2002_DDR_SIZE_ERROR = 3,   /* invalid x16 geometry or unexpected probed size */
    MUBL_SG2002_DDR_TRAINING = 4,     /* big core currently executing DDR training */
    MUBL_SG2002_DDR_TEST_ERROR = 5,   /* final PRBS or SRAM BIST failed */
    MUBL_SG2002_DDR_TRAPPED = 6       /* big core trapped during training (see mcause/mepc/mtval) */
};

typedef struct {
    uint32_t magic;            /* MUBL_SG2002_PARK_MAGIC once big core enters job loop */
    uint32_t state;            /* MUBL_SG2002_BIG_* */
    uint64_t entry;            /* job function pointer */
    uint64_t arg;
    uint64_t result;           /* job return value */
    uint64_t mcause, mepc, mtval;           /* last big-core trap CSRs */
    uint32_t jobs;             /* completed or faulted big-core jobs */
    uint32_t little_faults;    /* small-core traps inside µBL */
    uint64_t little_mcause, little_mepc, little_mtval;   /* last small-core trap CSRs */
    /* DDR status record appended at byte offset 88 (preserving job/fault field offsets). */
    uint32_t ddr_magic;        /* MUBL_SG2002_DDR_MAGIC */
    uint32_t ddr_status;       /* MUBL_SG2002_DDR_*; fields below are immutable once != _TRAINING */
    uint32_t ddr_conf, ddr_efuse;           /* raw bootstrap and eFuse words */
    uint32_t ddr_chip_id, ddr_vendor;       /* decoded chip ID and memory vendor */
    uint32_t ddr_build;        /* compiled DDR profile (e.g. 1866 for DDR3-1866, 1 for auto) */
    uint32_t ddr_rate;         /* trained PLL rate in MT/s */
    uint32_t ddr_size_word;    /* probed size exponent, log2 MiB (8 = 256 MiB) */
    uint32_t ddr_ticks;        /* training duration in 25 MHz time-CSR ticks */
} mubl_sg2002_park_t;

enum { MUBL_SG2002_BIG_RUNNING = 0, MUBL_SG2002_BIG_DONE = 1, MUBL_SG2002_BIG_FAULT = 2 };

static inline volatile mubl_sg2002_park_t* mubl_sg2002_park(void)
{
    return (volatile mubl_sg2002_park_t*)(uintptr_t)(MUBL_SG2002_PARK_ADDR);
}

#ifdef __riscv
static inline bool mubl_sg2002_dcache_on_(void)
{
    uint64_t mhcr = 0;
    __asm__ volatile("csrr %0, 0x7c1" : "=r"(mhcr));
    return (mhcr & 2U) != 0U;
}

static inline void mubl_sg2002_dcache_cpa_(uintptr_t addr)
{
    __asm__ volatile(".insn i 0x0b, 0, x0, %0, 0x029\n"
                     "fence iorw, iorw\n"
                     ".4byte 0x0190000b\n"
                     :: "r"(addr) : "memory");
}

static inline void mubl_sg2002_dcache_ipa_(uintptr_t addr)
{
    __asm__ volatile(".insn i 0x0b, 0, x0, %0, 0x02a\n"
                     "fence iorw, iorw\n"
                     ".4byte 0x0190000b\n"
                     :: "r"(addr) : "memory");
}

static inline void mubl_sg2002_dcache_cipa_(uintptr_t addr)
{
    __asm__ volatile(".insn i 0x0b, 0, x0, %0, 0x02b\n"
                     "fence iorw, iorw\n"
                     ".4byte 0x0190000b\n"
                     :: "r"(addr) : "memory");
}
#endif

/* Invalidate cached park-block lines when D-cache is active before direct reads of trap/counter
 * fields in mubl_sg2002_park(). Safe because the small core never retains dirty lines here. */
static inline void mubl_sg2002_park_sync(void)
{
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_ipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR));
        mubl_sg2002_dcache_ipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR) + 64U);
    } else {
        __asm__ volatile("fence r, r" ::: "memory");
    }
#endif
}

static inline uint32_t mubl_sg2002_ddr_status(void)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_ipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR) + 64U);
    }
#endif
    if (p->ddr_magic != MUBL_SG2002_DDR_MAGIC) return MUBL_SG2002_DDR_OFF;
    const uint32_t s = p->ddr_status;
#ifdef __riscv
    __asm__ volatile("fence r, r" ::: "memory");   /* order subsequent record reads after status */
#endif
    return s;
}

static inline uint64_t mubl_sg2002_ddr_size(void)
{
    if (mubl_sg2002_ddr_status() != MUBL_SG2002_DDR_READY) return 0;
    const uint32_t e = mubl_sg2002_park()->ddr_size_word;
    return e >= 6U && e <= 10U ? 1ULL << (20U + e) : 0;     /* guard shift against invalid exponent */
}

static inline bool mubl_sg2002_big_ready(void)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_ipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR));
    }
#endif
    const uint32_t s = p->state;
    return p->magic == MUBL_SG2002_PARK_MAGIC &&
           (s == MUBL_SG2002_BIG_IDLE || s == MUBL_SG2002_BIG_DONE_ || s == MUBL_SG2002_BIG_FAULT_);
}

static inline bool mubl_sg2002_big_run(uint64_t (*job)(uint64_t), uint64_t arg)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    if (!mubl_sg2002_big_ready()) return false;
    p->entry = (uint64_t)(uintptr_t)job;
    p->arg = arg;
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_cpa_((uintptr_t)(MUBL_SG2002_PARK_ADDR));
    } else {
        __asm__ volatile("fence rw, rw" ::: "memory");
    }
#endif
    p->state = MUBL_SG2002_BIG_POSTED;
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_cipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR));
    } else {
        __asm__ volatile("fence rw, rw" ::: "memory");
    }
#endif
    return true;
}

static inline int mubl_sg2002_big_poll(uint64_t* result)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
#ifdef __riscv
    if (mubl_sg2002_dcache_on_()) {
        mubl_sg2002_dcache_ipa_((uintptr_t)(MUBL_SG2002_PARK_ADDR));
    }
#endif
    const uint32_t s = p->state;
#ifdef __riscv
    __asm__ volatile("fence r, r" ::: "memory");
#endif
    if (s == MUBL_SG2002_BIG_DONE_) {
        if (result) *result = p->result;
        return MUBL_SG2002_BIG_DONE;
    }
    return s == MUBL_SG2002_BIG_FAULT_ ? MUBL_SG2002_BIG_FAULT : MUBL_SG2002_BIG_RUNNING;
}

#endif /* MUBL_SG2002_APP_H */
