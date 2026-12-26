/*
 * Hardware test application for SG2002 µBL boards (licheervnano).
 *
 * Executes on the small C906 from the board's application region (first 2 MiB of DDR for image and
 * RAM on licheervnano) with interrupts and D-cache disabled. Exposes a USB CDC-ACM console
 * ("mubl test app") accepting single-character commands:
 *   i  print version, board info, handoff state, uptime, core clocks, and DDR park-block record
 *   d  sparse DDR address/data check (saves and restores tested words)
 *   D  full big-core DDR test above application RAM: writes address pattern and complement, then verifies
 *   V  read-only verification of the pattern left by D (e.g. after a small-core reset `r`)
 *   j  query big-core CSRs and clock via the park-block job queue
 *   x  submit a trapping job to the big core followed by a normal job to verify fault recovery
 *   r  detach USB and reset the small core into µBL
 *   b  write a USB bootloader-stay handoff request, detach USB, and reset into µBL
 *   w  trigger a full chip reset via watchdog 0 into the boot ROM
 *
 * MUBL_LED_PIN toggles at 1 Hz. Any synchronous trap writes a stay handoff request and resets.
 */
#include "sg2002.h"
#include "mubl_app.h"
#include "mubl_sg2002.h"

#ifndef APP_VERSION
#define APP_VERSION 1
#endif
#ifndef GIT_HASH
#define GIT_HASH 0
#endif

MUBL_DEFINE_APP_DESCRIPTOR(GIT_HASH, APP_VERSION, 0, MUBL_BOARD_ID);

static mubl_info_t info;
static bool have_info;

#define CSR(name)                                         \
    ({                                                    \
        uint64_t v_;                                      \
        __asm__ volatile("csrr %0, " #name : "=r"(v_));   \
        v_;                                               \
    })

/* Measure this core's clock in kHz against 10 ms of the 25 MHz time CSR. */
static uint64_t core_khz(void)
{
    const uint64_t t0 = sg_time();
    while (sg_time() == t0) {
    }
    const uint64_t t1 = sg_time(), c1 = CSR(mcycle);
    while (sg_time() - t1 < TIME_HZ / 100U) {
    }
    const uint64_t c2 = CSR(mcycle), t2 = sg_time();
    return (c2 - c1) * (TIME_HZ / 1000U) / (t2 - t1);
}

/* ---- jobs for the big core ---- */
enum { BIG_HART, BIG_ISA, BIG_KHZ, BIG_MHCR, BIG_MXSTATUS };

static uint64_t big_info(uint64_t what)
{
    switch (what) {
    case BIG_HART: return CSR(mhartid);
    case BIG_ISA: return CSR(misa);
    case BIG_KHZ: return core_khz();
    case BIG_MHCR: return CSR(0x7c1);
    case BIG_MXSTATUS: return CSR(0x7c0);
    default: return ~0ULL;
    }
}

static uint64_t big_trap(uint64_t arg)
{
    (void)arg;
    __asm__ volatile(".4byte 0");                  /* an illegal instruction */
    return 0;
}

/* Address-unique 64-bit DDR test word (or its bitwise complement when flip == ~0ULL). */
static inline uint64_t ddr_pattern(uint64_t i, uint64_t flip)
{
    return (i * 0x9E3779B97F4A7C15ULL) ^ flip;
}

/* Start of DDR region available for destructive tests (above image, RAM, and stack). */
extern char _test_ddr_base[];
#define TEST_BASE ((uintptr_t)_test_ddr_base)

static uint64_t test_bytes(void)
{
    const uint64_t bytes = mubl_sg2002_ddr_size();
    const uint64_t skip = TEST_BASE - MUBL_SG2002_DDR_BASE;
    return bytes > skip ? bytes - skip : 0U;
}

/* Write and verify `bytes` of uncached DDR with address pattern and its complement.
 * Returns 0 on success, or the physical address of the first mismatch. */
static uint64_t big_ddr_test(uint64_t bytes)
{
    volatile uint64_t* const ram = (volatile uint64_t*)TEST_BASE;
    const uint64_t words = bytes / 8U;
    for (uint64_t flip = 0; flip != 2U; flip++) {
        const uint64_t mask = flip ? ~0ULL : 0ULL;
        for (uint64_t i = 0; i < words; i++) ram[i] = ddr_pattern(i, mask);
        __asm__ volatile("fence rw, rw" ::: "memory");
        for (uint64_t i = 0; i < words; i++) {
            if (ram[i] != ddr_pattern(i, mask)) return TEST_BASE + 8U * i;
        }
    }
    return 0;
}

/* Read-only verification of the complement pass written by big_ddr_test(). */
static uint64_t big_ddr_verify(uint64_t bytes)
{
    volatile uint64_t* const ram = (volatile uint64_t*)TEST_BASE;
    for (uint64_t i = 0; i < bytes / 8U; i++) {
        if (ram[i] != ddr_pattern(i, ~0ULL)) return TEST_BASE + 8U * i;
    }
    return 0;
}

/* ---- output ---- */
static char line[512];
static uint16_t len;

static void add(const char* s)
{
    while (*s && len < sizeof line) line[len++] = *s++;
}

static void add_dec(uint64_t v)
{
    char b[21];
    int n = 0;
    do {
        b[n++] = (char)('0' + v % 10U);
        v /= 10U;
    } while (v);
    while (n && len < sizeof line) line[len++] = b[--n];
}

static void add_hex(uint64_t v, int digits)
{
    add("0x");
    for (int i = 4 * (digits - 1); i >= 0 && len < sizeof line; i -= 4) {
        line[len++] = "0123456789ABCDEF"[(v >> i) & 0xFU];
    }
}

static void add_mhz(uint64_t khz)
{
    add_dec(khz / 1000U);
    add(".");
    add_dec(khz / 100U % 10U);
    add(" MHz");
}

static void flush_line(void)
{
    const uint32_t start = hal_millis();
    uint16_t done = 0;
    while (done < len && hal_millis() - start < 500U) {
        const uint16_t left = (uint16_t)(len - done), n = left > 64U ? 64U : left;
        if (hal_usb_write((const uint8_t*)line + done, n)) done = (uint16_t)(done + n);
        (void)hal_usb_poll();
    }
    len = 0;
}

/* Run a job on the big core and wait up to `ms` for it, keeping USB serviced. */
static int big_run_for(uint64_t (*job)(uint64_t), uint64_t arg, uint64_t* result, uint32_t ms)
{
    if (!mubl_sg2002_big_run(job, arg)) return -1;
    const uint32_t start = hal_millis();
    int s;
    while ((s = mubl_sg2002_big_poll(result)) == MUBL_SG2002_BIG_RUNNING && hal_millis() - start < ms) {
        (void)hal_usb_poll();
    }
    return s;
}

static int big_run(uint64_t (*job)(uint64_t), uint64_t arg, uint64_t* result)
{
    return big_run_for(job, arg, result, 1000U);
}

static void add_job(const char* what, uint64_t (*job)(uint64_t), uint64_t arg, int hex_digits)
{
    uint64_t r = 0;
    const int s = big_run(job, arg, &r);
    add(what);
    if (s == MUBL_SG2002_BIG_DONE) {
        if (hex_digits) {
            add_hex(r, hex_digits);
        } else {
            add_mhz(r);
        }
    } else if (s == MUBL_SG2002_BIG_FAULT) {
        volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
        add("trap, mcause ");
        add_hex(p->mcause, 16);
        add(" mepc ");
        add_hex(p->mepc, 8);
        add(" mtval ");
        add_hex(p->mtval, 8);
    } else {
        add(s < 0 ? "big core not ready" : "no answer");
    }
    add("\r\n");
}

static void report(void)
{
    mubl_sg2002_park_sync();
    volatile mubl_sg2002_park_t* p = mubl_sg2002_park();
    add("mubl test app v");
    add_dec(APP_VERSION);
    add(" on " MUBL_BOARD_NAME " (board ID ");
    add_dec(MUBL_BOARD_ID);
    add(")\r\nhandoff: ");
    if (have_info) {
        add("link ");
        add_dec(info.link);
        add(info.link == MUBL_LINK_USB ? " (USB)" : info.link == 0U ? " (none)" : "");
        add(", boot_attempts ");
        add_dec(info.boot_attempts);
    } else {
        add("none");
    }
    add("\r\nuptime ");
    add_dec(hal_millis());
    add(" ms, small core: hart ");
    add_dec(CSR(mhartid));
    add(", ");
    add_mhz(core_khz());
    add("\r\npark block: magic ");
    add_hex(p->magic, 8);
    add(", state ");
    add_hex(p->state, 8);
    add(", jobs ");
    add_dec(p->jobs);
    add(", small-core faults ");
    add_dec(p->little_faults);
    if (p->ddr_magic == MUBL_SG2002_DDR_MAGIC) {
        static const char* const names[] = {"off",        "ready",      "type error", "size error",
                                            "training",   "test error", "trapped"};
        const uint32_t s = mubl_sg2002_ddr_status();
        add("\r\nDDR status ");
        add_dec(s);
        add(s < sizeof names / sizeof names[0] ? " (" : " (?");
        if (s < sizeof names / sizeof names[0]) add(names[s]);
        add("), usable MiB ");
        add_dec(mubl_sg2002_ddr_size() >> 20);
        add(", size word ");
        add_dec(p->ddr_size_word);
        add(", build ");
        add_dec(p->ddr_build);
        add(", MT/s ");
        add_dec(p->ddr_rate);
        add(", vendor ");
        add_dec(p->ddr_vendor);
        add(", trained in ");
        add_dec(p->ddr_ticks / (TIME_HZ / 1000U));
        add(" ms\r\nconf ");
        add_hex(p->ddr_conf, 8);
        add(", eFuse ");
        add_hex(p->ddr_efuse, 8);
        add(", chip ");
        add_hex(p->ddr_chip_id, 8);
    }
    add("\r\n");
    flush_line();
}

/* Sparse walking-bit address/data check above application RAM; saves and restores tested words. */
static void ddr_check(void)
{
    const uint64_t bytes = test_bytes();
    if (!bytes || !mubl_sg2002_big_ready()) {
        add("DDR unavailable or big core busy\r\n");
        flush_line();
        return;
    }
    volatile uint32_t* const ram = (volatile uint32_t*)TEST_BASE;
    const uint32_t words = (uint32_t)(bytes / 4U);
    uint32_t index[32] = {0}, saved[32];
    unsigned n = 1;
    for (uint32_t i = 1; i < words; i <<= 1) index[n++] = i;
    index[n++] = words - 1U;
    for (unsigned i = 0; i < n; i++) saved[i] = ram[index[i]];
    __asm__ volatile("fence rw, rw" ::: "memory");
    unsigned bad = n;
    for (unsigned pass = 0; pass < 2; pass++) {
        const uint32_t seed = pass ? 0xAAAAAAAAU : 0x55555555U;
        for (unsigned i = 0; i < n; i++) ram[index[i]] = seed ^ index[i];
        __asm__ volatile("fence rw, rw" ::: "memory");
        for (unsigned i = 0; i < n; i++) {
            if (ram[index[i]] != (seed ^ index[i]) && bad == n) bad = i;
        }
        __asm__ volatile("fence rw, rw" ::: "memory");
    }
    for (unsigned i = 0; i < n; i++) ram[index[i]] = saved[i];
    __asm__ volatile("fence rw, rw" ::: "memory");
    add("DDR sparse check, ");
    add_dec(n);
    if (bad == n) {
        add(" words passed\r\n");
    } else {
        add(" words, first mismatch at ");
        add_hex(TEST_BASE + 4U * index[bad], 8);
        add("\r\n");
    }
    flush_line();
}

/* D (write = true) or V. */
static void ddr_full_test(bool write)
{
    const uint64_t bytes = test_bytes();
    if (!bytes) {
        add("DDR unavailable\r\n");
        flush_line();
        return;
    }
    add(write ? "testing " : "reading ");
    add_dec(bytes >> 20);
    add(" MiB from the big core\r\n");
    flush_line();
    uint64_t r = 0;
    const uint32_t start = hal_millis();
    const int s = big_run_for(write ? big_ddr_test : big_ddr_verify, bytes, &r, 120000U);
    const uint32_t ms = hal_millis() - start;
    if (s == MUBL_SG2002_BIG_DONE && r == 0) {
        add(write ? "DDR full test passed in " : "DDR holds D's pattern, read in ");
        add_dec(ms);
        add(" ms (");
        add_dec((write ? 4U : 1U) * (bytes >> 20) * 1000U / (ms ? ms : 1U));
        add(" MiB/s uncached)\r\n");
    } else if (s == MUBL_SG2002_BIG_DONE) {
        add(write ? "DDR full test: first mismatch at " : "DDR differs from D's pattern first at ");
        add_hex(r, 8);
        add("\r\n");
    } else {
        add(s < 0 ? "big core not ready\r\n" : s == MUBL_SG2002_BIG_FAULT ? "big core trapped\r\n" : "no answer in 120 s\r\n");
    }
    flush_line();
}

static void big_report(void)
{
    add_job("big core: hart ", big_info, BIG_HART, 2);
    add_job("  misa ", big_info, BIG_ISA, 16);
    add_job("  mhcr ", big_info, BIG_MHCR, 8);
    add_job("  mxstatus ", big_info, BIG_MXSTATUS, 8);
    add_job("  clock ", big_info, BIG_KHZ, 0);
    flush_line();
}

static void big_trap_test(void)
{
    add_job("trapping job: ", big_trap, 0, 8);
    add_job("then: hart ", big_info, BIG_HART, 2);
    flush_line();
}

static void restart(bool stay)
{
    if (stay) {
        add("asking the bootloader to stay\r\n");
        mubl_app_request(MUBL_LINK_USB, 0, 0, 0, 0, 0, 0);
    }
    add("restarting\r\n");
    flush_line();
    hal_usb_stop();
    hal_reset();
}

static void rom_reset(void)
{
    add("resetting the chip into the boot ROM\r\n");
    flush_line();
    hal_usb_stop();
    REG32(TOP_SYS_CTRL) |= SYS_CTRL_WDT_RESET;
    REG32(WDT0 + WDT_TORR) = 0;                    /* 2^16 cycles of 25 MHz: 2.6 ms */
    REG32(WDT0 + WDT_CR) = (7U << 2) | 1U;         /* reset on timeout, 256-cycle pulse, on */
    REG32(WDT0 + WDT_CRR) = WDT_KICK;
    for (;;) {
    }
}

/* Small-core trap handler (start.S): request bootloader stay on USB and reset. */
__attribute__((noreturn, used)) void app_trap(uint64_t mcause, uint64_t mepc, uint64_t mtval)
{
    (void)mcause;
    (void)mepc;
    (void)mtval;
    mubl_app_request(MUBL_LINK_USB, 0, 0, 0, 0, 0, 0);
    hal_reset();
}

int main(void)
{
    have_info = mubl_app_info(&info);
    mubl_app_confirm();
    hal_init();                                    /* time base, LED */
    hal_usb_start();
    uint32_t blink = 0;
    for (;;) {
        (void)hal_usb_poll();
        const int c = hal_usb_getc();
        if (c == 'i') report();
        if (c == 'd') ddr_check();
        if (c == 'D') ddr_full_test(true);
        if (c == 'V') ddr_full_test(false);
        if (c == 'j') big_report();
        if (c == 'x') big_trap_test();
        if (c == 'r') restart(false);
        if (c == 'b') restart(true);
        if (c == 'w') rom_reset();
        const uint32_t now = hal_millis();
        if (now - blink >= 500U) {
            blink = now;
            hal_led(((now / 500U) & 1U) != 0U);
        }
    }
}
