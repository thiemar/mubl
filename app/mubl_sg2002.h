/*
 * µBL on the SG2002: the big core's one-job queue (header only, needs <stdint.h>, <stdbool.h>).
 *
 * µBL runs on the small C906 and keeps the big C906 waiting in a loop of µBL's own code, which
 * polls the park block at MUBL_SG2002_PARK_ADDR for a job: a function it calls with one argument,
 *
 *     uint64_t job(uint64_t arg);
 *
 * in machine mode with interrupts off, on the stack at the top of the park block
 * (MUBL_SG2002_PARK_ADDR + MUBL_SG2002_PARK_SIZE), with its instruction cache on (invalidated before
 * each job, so the job may be code just written to memory) and its data cache off.  A job that
 * turns the data cache on must clean it and turn it off again before returning.  A trap ends the
 * job: the big core notes it in the block and waits for the next job.
 *
 * The application on the small core inherits the queue: define MUBL_SG2002_PARK_ADDR to the
 * bootloader board's value (boards/<board>/board.h) before including this header, and keep the
 * park block, and µBL itself (the loop's code), out of the application's memory.
 *
 * An application that runs from the DDR may take the whole SRAM (for the TPU, whose local memory
 * it is) if it first moves the big core out of µBL's loop and puts everything back before it
 * resets the small core, since µBL starts again from the SRAM: post a job that saves the loop's
 * context (its return address, stack pointer, callee-saved registers and mtvec), moves to a stack
 * and trap vector of the application's and waits there; copy out µBL (MUBL_FLASH_BASE,
 * MUBL_BL_SIZE), the handoff block and the park block; before the reset, stop every DMA master
 * that may write the SRAM, copy them back, then let the job restore the context and return, so
 * that the loop sees it done.  µcore's chip/sg2002/sram.cpp and big_core.S do this.
 *
 *   mubl_sg2002_big_ready()        the big core is parked and free for a job
 *   mubl_sg2002_big_run(job, arg)  start job(arg) on the big core; false if it is not free
 *   mubl_sg2002_big_poll(&result)  MUBL_SG2002_BIG_RUNNING, _DONE (result set) or _FAULT
 *                                  (mubl_sg2002_park()->mcause, mepc and mtval say why)
 *
 * The small core's caches must not hold the block: µBL leaves the small core's data cache off; an
 * application that turns it on must clean and invalidate the block around these calls.
 *
 * A C906 store can stay in its core's store buffer indefinitely unless a fence follows it, so these
 * calls fence after each store the big core must see; so does the big core's loop.
 *
 * DDR.  After a cold start the big core trains the DDR (src/hal/sg2002/ddr) while µBL starts on the
 * small core, so µBL, and an application it boots soon after, may run before training ends; until
 * then the big core takes no jobs.  Training overwrites the whole DDR.  Only a cold start trains:
 * a reset of the small core alone (µBL's or the application's) leaves the DDR and its record be.
 *
 *   mubl_sg2002_ddr_status()       MUBL_SG2002_DDR_TRAINING until training ends, then _READY or
 *                                  why not
 *   mubl_sg2002_ddr_size()         usable bytes at MUBL_SG2002_DDR_BASE: zero unless _READY
 *
 * The DDR is uncached as µBL leaves it (data caches off).  An application that caches it, or lets
 * a DMA master use it, keeps the two cores and the DMA coherent itself.
 */
#ifndef MUBL_SG2002_APP_H
#define MUBL_SG2002_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifndef MUBL_SG2002_PARK_ADDR
#error "define MUBL_SG2002_PARK_ADDR to the bootloader board's value"
#endif

#define MUBL_SG2002_PARK_MAGIC 0x4B524150U   /* "PARK" */
#define MUBL_SG2002_BIG_IDLE 0x454C4449U     /* "IDLE": nothing posted yet */
#define MUBL_SG2002_BIG_POSTED 0x54534F50U   /* "POST": a job is waiting for the big core */
#define MUBL_SG2002_BIG_BUSY 0x59535542U     /* "BUSY": the big core runs it */
#define MUBL_SG2002_BIG_DONE_ 0x454E4F44U    /* "DONE": it returned */
#define MUBL_SG2002_BIG_FAULT_ 0x544C4146U   /* "FALT": it trapped */

#define MUBL_SG2002_DDR_BASE 0x80000000U
#define MUBL_SG2002_DDR_MAGIC 0x31524444U    /* "DDR1": the block's DDR record is set */
enum {
    MUBL_SG2002_DDR_OFF = 0,          /* µBL was built without DDR (DDR_CFG=none) */
    MUBL_SG2002_DDR_READY = 1,        /* trained, both final tests passed, the board's size */
    MUBL_SG2002_DDR_TYPE_ERROR = 2,   /* the eFuse and straps name a memory this build cannot drive */
    MUBL_SG2002_DDR_SIZE_ERROR = 3,   /* trained, but no usable geometry, or not the board's size */
    MUBL_SG2002_DDR_TRAINING = 4,     /* the big core is still training */
    MUBL_SG2002_DDR_TEST_ERROR = 5,   /* a final memory test failed */
    MUBL_SG2002_DDR_TRAPPED = 6       /* the big core trapped while training (mcause, mepc, mtval) */
};

typedef struct {
    uint32_t magic;            /* MUBL_SG2002_PARK_MAGIC once the big core waits for jobs */
    uint32_t state;            /* MUBL_SG2002_BIG_IDLE ... */
    uint64_t entry;            /* the job's address */
    uint64_t arg;
    uint64_t result;           /* what it returned */
    uint64_t mcause, mepc, mtval;           /* the trap that ended it */
    uint32_t jobs;             /* jobs finished or ended by a trap */
    uint32_t little_faults;    /* traps on the small core, each of which restarted µBL */
    uint64_t little_mcause, little_mepc, little_mtval;   /* the last of them */
    /* The DDR record, after the fields above (whose offsets are unchanged). */
    uint32_t ddr_magic;        /* MUBL_SG2002_DDR_MAGIC */
    uint32_t ddr_status;       /* MUBL_SG2002_DDR_...: the fields below are final once it is not
                                  _TRAINING */
    uint32_t ddr_conf, ddr_efuse;           /* the strap and eFuse words that name the memory */
    uint32_t ddr_chip_id, ddr_vendor;       /* decoded from them */
    uint32_t ddr_build;        /* the profile µBL was built for: 1866 for DDR3-1866, 1 for auto */
    uint32_t ddr_rate;         /* the PLL rate trained, MT/s */
    uint32_t ddr_size_word;    /* the size probed, log2 MiB (8: 256 MiB) */
    uint32_t ddr_ticks;        /* how long training took, in ticks of the 25 MHz time CSR */
} mubl_sg2002_park_t;

enum { MUBL_SG2002_BIG_RUNNING = 0, MUBL_SG2002_BIG_DONE = 1, MUBL_SG2002_BIG_FAULT = 2 };

static inline volatile mubl_sg2002_park_t* mubl_sg2002_park(void)
{
    return (volatile mubl_sg2002_park_t*)(uintptr_t)(MUBL_SG2002_PARK_ADDR);
}

static inline uint32_t mubl_sg2002_ddr_status(void)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    if (p->ddr_magic != MUBL_SG2002_DDR_MAGIC) return MUBL_SG2002_DDR_OFF;
    const uint32_t s = p->ddr_status;
#ifdef __riscv
    __asm__ volatile("fence r, r" ::: "memory");   /* the record is read after its status */
#endif
    return s;
}

static inline uint64_t mubl_sg2002_ddr_size(void)
{
    if (mubl_sg2002_ddr_status() != MUBL_SG2002_DDR_READY) return 0;
    const uint32_t e = mubl_sg2002_park()->ddr_size_word;
    return e >= 6U && e <= 10U ? 1ULL << (20U + e) : 0;     /* never shift an unchecked size */
}

static inline bool mubl_sg2002_big_ready(void)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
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
    __asm__ volatile("fence rw, rw" ::: "memory");
    p->state = MUBL_SG2002_BIG_POSTED;
    __asm__ volatile("fence rw, rw" ::: "memory");
    return true;
}

static inline int mubl_sg2002_big_poll(uint64_t* result)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    const uint32_t s = p->state;
    __asm__ volatile("fence rw, rw" ::: "memory");
    if (s == MUBL_SG2002_BIG_DONE_) {
        if (result) *result = p->result;
        return MUBL_SG2002_BIG_DONE;
    }
    return s == MUBL_SG2002_BIG_FAULT_ ? MUBL_SG2002_BIG_FAULT : MUBL_SG2002_BIG_RUNNING;
}

#endif /* MUBL_SG2002_APP_H */
