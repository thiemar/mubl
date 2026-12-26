/*
 * Big C906 cold-boot initialization, DDR training, and job polling loop (app/mubl_sg2002.h).
 *
 * The boot ROM starts µBL on the big C906. This module configures system clocks, initializes the
 * park block, releases the small C906 to run µBL, trains DDR concurrently, and then enters the
 * big-core job loop. DDR errors are reported in the park block; a stalled hardware poll delays
 * only the big core, until it gives up, while µBL remains active on the small core.
 *
 * Code executing here before start_little() must not access .data or .bss (constants and the
 * park-block stack only). Because C906 store buffers can delay visibility to the other core
 * indefinitely, cross-core stores are followed by a fence.
 */
#include "sg2002.h"
#include "app_region.h"
#include "ddr/ddr.h"
#include "mubl_sg2002.h"

#define PARK mubl_sg2002_park()
#define POLL_TICKS (TIME_HZ / 500000U)          /* 2 µs job-queue poll interval */

MUBL_STATIC_ASSERT(offsetof(mubl_sg2002_park_t, ddr_magic) == 88, "preserve the job and fault ABI");
MUBL_STATIC_ASSERT(sizeof(mubl_sg2002_park_t) == 128, "the DDR record fills the block's first 128 bytes");
MUBL_STATIC_ASSERT(sizeof(mubl_sg2002_park_t) + 1024 <= MUBL_SG2002_PARK_SIZE, "big-core stack too small");

extern char mubl_little_entry[];

/* Clean, invalidate, and disable D-cache. */
static void dcache_off(void)
{
    sg_dcache_disable();
}

/* Hold small C906 in reset, program its boot vector, and release it (per FSBL reset_c906l). */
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

/* Order memory accesses and drain the store buffer for cross-core visibility. */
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
            if (sg_dcache_enabled()) dcache_off();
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
#if SG2002_APP_IN_DDR && defined(MUBL_SG2002_STAGE_ADDR)
#ifndef MUBL_SG2002_DDR_EXPECTED_MIB
#error "an application region in the DDR needs the board's MUBL_SG2002_DDR_EXPECTED_MIB"
#endif
MUBL_STATIC_ASSERT(MUBL_SG2002_STAGE_ADDR % 8U == 0 && MUBL_SG2002_STAGE_SIZE % 8U == 0,
                   "the staging window is copied in 8-byte words");
MUBL_STATIC_ASSERT((uint64_t)(MUBL_APP_BASE - MUBL_SG2002_DDR_BASE) + MUBL_APP_SIZE <=
                   (uint64_t)MUBL_SG2002_DDR_EXPECTED_MIB << 20, "a READY DDR holds the region");

/*
 * Cold-boot staged copy, executed before DDR status transitions to READY.
 *
 * If fip.bin included an application image (--app), the boot ROM loaded it into the SRAM staging
 * window immediately after µBL. Validate the two-word header (SP in board RAM, even entry inside
 * the staged extent) and, unless raw images are enabled, verify that a µBL/ArduPilot descriptor
 * signature is present before copying into MUBL_APP_BASE; otherwise leave DDR untouched.
 */
#ifndef MUBL_STACK_RAM
#define MUBL_STACK_RAM
#endif
#define STAGE_AP_SIG_LO 0xF1E4A240U
#define STAGE_AP_SIG_HI 0x06916864U
#define STAGE_LEGACY_SIG_LO 0x65445041U
#define STAGE_LEGACY_SIG_HI 0x30306373U

static bool staged_sp_valid(uint32_t sp)
{
    static const struct { uint32_t start, end; } ram[] = {
        {MUBL_RAM_BASE, MUBL_RAM_BASE + MUBL_RAM_SIZE}, MUBL_STACK_RAM
    };
    if ((sp & 3U) != 0U) return false;
    for (uint32_t i = 0; i < sizeof ram / sizeof ram[0]; i++) {
        if (sp > ram[i].start && sp <= ram[i].end) return true;
    }
    return false;
}

static void copy_staged_app(void)
{
    const volatile uint32_t* header = (const volatile uint32_t*)(uintptr_t)MUBL_SG2002_STAGE_ADDR;
    const uint32_t bytes = MUBL_SG2002_STAGE_SIZE < MUBL_APP_SIZE ? MUBL_SG2002_STAGE_SIZE : MUBL_APP_SIZE;
    const uint32_t sp = header[0];
    const uint32_t entry = header[1];
    if (!staged_sp_valid(sp)) return;
    if (entry < MUBL_APP_BASE || entry - MUBL_APP_BASE >= bytes || (entry & 1U) != 0U) return;
#if !(MUBL_IMAGE_FORMATS & MUBL_IMG_RAW)
    bool has_desc = false;
    const uint32_t limit = bytes / 4U;
    for (uint32_t i = 2U; i + 9U <= limit; i++) {
        const uint32_t lo = header[i];
#if MUBL_IMAGE_FORMATS & MUBL_IMG_AP
        if (lo == STAGE_AP_SIG_LO && header[i + 1U] == STAGE_AP_SIG_HI) {
            has_desc = true;
            break;
        }
#endif
#if MUBL_IMAGE_FORMATS & MUBL_IMG_LEGACY
        if (lo == STAGE_LEGACY_SIG_LO && header[i + 1U] == STAGE_LEGACY_SIG_HI) {
            has_desc = true;
            break;
        }
#endif
    }
    if (!has_desc) return;
#endif
    const uint32_t words = bytes / 8U;
    const volatile uint64_t* from = (const volatile uint64_t*)(uintptr_t)MUBL_SG2002_STAGE_ADDR;
    volatile uint64_t* to = (volatile uint64_t*)(uintptr_t)MUBL_APP_BASE;
    for (uint32_t i = 0; i < words; i++) to[i] = from[i];
}
#endif

/*
 * Train DDR (destructive; safe while the small core executes solely from SRAM) and publish the
 * result in the park block. Status transitions to READY only after final BIST, AXI monitor
 * startup, expected-size verification, and any staged application copy succeed.
 */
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
#if SG2002_APP_IN_DDR && defined(MUBL_SG2002_STAGE_ADDR)
    if (status == MUBL_SG2002_DDR_READY) copy_staged_app();
#endif
    fence();
    PARK->ddr_status = status;
    fence();
}
#endif

__attribute__((noreturn, used)) void sg2002_big_main(void)
{
    dcache_off();                     /* bypass D-cache so SRAM and DDR writes are directly visible */
    sg2002_clock_init();
    volatile uint8_t* p = (volatile uint8_t*)PARK;
    for (uint32_t i = 0; i < sizeof(mubl_sg2002_park_t); i++) p[i] = 0;
    PARK->ddr_build = DDR_BUILD;
    PARK->ddr_status = DDR_BUILD != 0 ? MUBL_SG2002_DDR_TRAINING : MUBL_SG2002_DDR_OFF;
    PARK->ddr_magic = MUBL_SG2002_DDR_MAGIC;
    PARK->state = MUBL_SG2002_BIG_BUSY;          /* reject jobs until training completes */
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

/* Entered from start.S big_trap on a reset park-block stack after a big-core exception. */
__attribute__((noreturn, used)) void sg2002_big_fault(uint64_t mcause, uint64_t mepc, uint64_t mtval)
{
    dcache_off();
    const bool little_started =
        (REG32(SEC_C906L_CTRL) & SEC_C906L_BOOT_ADDR_EN) != 0U &&
        (REG32(SOFT_CPU_RSTN) & CPU_RST_CPUSYS2) != 0U;
    if (!little_started) {
        volatile uint8_t* p = (volatile uint8_t*)PARK;
        for (uint32_t i = 0; i < sizeof(mubl_sg2002_park_t); i++) p[i] = 0;
        PARK->ddr_build = DDR_BUILD;
        PARK->ddr_magic = MUBL_SG2002_DDR_MAGIC;
        PARK->ddr_status = MUBL_SG2002_DDR_TRAPPED;
    } else if (PARK->ddr_status == MUBL_SG2002_DDR_TRAINING) {
        PARK->ddr_status = MUBL_SG2002_DDR_TRAPPED;  /* training aborted; mark DDR unusable */
    } else {
        PARK->jobs = PARK->jobs + 1U;
    }
    PARK->mcause = mcause;
    PARK->mepc = mepc;
    PARK->mtval = mtval;
    fence();
    PARK->state = MUBL_SG2002_BIG_FAULT_;
    fence();
    PARK->magic = MUBL_SG2002_PARK_MAGIC;        /* allow subsequent jobs */
    fence();
    if (!little_started) start_little();
    wait_for_jobs();
}

/* Entered from start.S little_trap on a small-core exception inside µBL: record and restart. */
__attribute__((noreturn, used)) void sg2002_little_fault(uint64_t mcause, uint64_t mepc, uint64_t mtval)
{
    if (sg_dcache_enabled()) dcache_off();
    PARK->little_mcause = mcause;
    PARK->little_mepc = mepc;
    PARK->little_mtval = mtval;
    PARK->little_faults = PARK->little_faults + 1U;
    fence();
    hal_reset();
}
