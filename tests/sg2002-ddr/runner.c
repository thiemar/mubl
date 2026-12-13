/*
 * Host-only device boundary. stdin has the two-column CSV from check_trace.py reads.
 * stdout is a line-buffered bus capture, also available if the driver never returns.
 */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ddr.h"

static bool repeat_last;
static enum { IDLE, SAMPLED, WAITING } timer;
static uint32_t ticks, elapsed;

static void fail(const char* reason)
{
    fprintf(stderr, "%s\n", reason);
    exit(EXIT_FAILURE);
}

/* Start close enough to wrap during either positive hold. The first re-sample returns
 * the same count, so a zero-tick request still requires a read. Advance by one tick
 * per subsequent sample. Reject leaving a delay early or omitting its initial read. */
uint32_t ddr_counter(void)
{
    static uint32_t start = UINT32_MAX;
    if (timer == IDLE) {
        start -= 17U;                         /* use a distinct epoch for each delay */
        timer = SAMPLED;
        return start;
    }
    if (timer != WAITING) fail("second sample before delay request");
    if (elapsed == ticks) timer = IDLE;
    return start + elapsed++;
}

static void capture(char op, uint32_t address, uint32_t value)
{
    if (address & 3U) fail("unaligned access");
    printf("%c,0x%08" PRIx32 ",0x%08" PRIx32 "\n", op, address, value);
}

uint32_t ddr_read(uint32_t address)
{
    static uint32_t expected, value;
    if (timer != IDLE) fail("read before delay complete");

    /* In the stuck-poll test the queue ends in repeated copies of a not-ready
     * sample. Keep checking the address silently thereafter, up to the deadline. */
    if (repeat_last && feof(stdin)) {
        if (address != expected) fail("left stuck poll");
        return value;
    }
    const int fields = scanf("%" SCNx32 ",%" SCNx32 "\n", &expected, &value);
    if (fields != 2) fail("unexpected read or malformed stimulus");
    if (address != expected) {
        fprintf(stderr, "read 0x%08" PRIx32 ", expected 0x%08" PRIx32 "\n", address, expected);
        exit(EXIT_FAILURE);
    }
    capture('R', address, value);
    return value;
}

void ddr_write(uint32_t address, uint32_t value)
{
    if (repeat_last && feof(stdin)) fail("write after stuck poll");
    if (address == 0x03000088U) {
        if (timer != SAMPLED) fail("delay request without initial sample");
        ticks = value;
        elapsed = 0;
        timer = WAITING;
    } else if (timer != IDLE) {
        fail("write before delay complete");
    }
    capture('W', address, value);
}

int main(int argc, char** argv)
{
    repeat_last = argc == 2 && strcmp(argv[1], "--repeat-last") == 0;
    char header[32];
    if (!fgets(header, sizeof header, stdin) || strcmp(header, "address,value\n")) {
        fail("expected read stimuli");
    }
    setvbuf(stdout, NULL, _IOLBF, BUFSIZ);
    puts("op,address,value");
    if (argc == 2 && strcmp(argv[1], "--boot") == 0) {
        sg2002_ddr_info_t info;
        memset(&info, 0xA5, sizeof info);
        const int status = sg2002_ddr_boot(&info);
        fprintf(stderr, "%d %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32 "\n",
                status, info.conf, info.efuse, info.chip_id, info.vendor, info.rate, info.size_word);
    } else if (sg2002_ddr_init() != 0) {
        fail("nonzero return");
    }
    if (timer != IDLE) fail("incomplete delay at return");
    if (getchar() != EOF) fail("unused read stimuli");
    return 0;
}
