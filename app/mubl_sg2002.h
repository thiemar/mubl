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
 *   mubl_sg2002_ddr_size()         available DDR bytes, zero if unavailable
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
#define MUBL_SG2002_DDR_MAGIC 0x31524444U    /* "DDR1" status extension */
enum {
    MUBL_SG2002_DDR_OFF = 0, MUBL_SG2002_DDR_READY = 1,
    MUBL_SG2002_DDR_TYPE_ERROR = 2, MUBL_SG2002_DDR_SIZE_ERROR = 3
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
    /* Appended extension.  All job and fault offsets above retain their original ABI. */
    uint32_t ddr_magic, ddr_status;
    uint32_t ddr_conf, ddr_efuse, ddr_chip_id, ddr_vendor;
    uint32_t ddr_build, ddr_rate, ddr_size_word;
} mubl_sg2002_park_t;

enum { MUBL_SG2002_BIG_RUNNING = 0, MUBL_SG2002_BIG_DONE = 1, MUBL_SG2002_BIG_FAULT = 2 };

static inline volatile mubl_sg2002_park_t* mubl_sg2002_park(void)
{
    return (volatile mubl_sg2002_park_t*)(uintptr_t)(MUBL_SG2002_PARK_ADDR);
}

/* Immutable after the big core releases the small one.  Never shift an unchecked size. */
static inline uint64_t mubl_sg2002_ddr_size(void)
{
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    if (p->magic != MUBL_SG2002_PARK_MAGIC || p->ddr_magic != MUBL_SG2002_DDR_MAGIC ||
        p->ddr_status != MUBL_SG2002_DDR_READY) return 0;
    const uint32_t e = p->ddr_size_word;
    return e >= 6U && e <= 10U ? 1ULL << (20U + e) : 0;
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
