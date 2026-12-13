/* Destructive alias probe, final controller geometry and AXI monitor setup. */
#include "internal.h"

static uint32_t probe_command(uint32_t command)
{
    ddr_write(DDR_BIST + 0x40, command);
    for (uint32_t off = 0x44; off <= 0x54; off += 4) ddr_write(DDR_BIST + off, 0);
    ddr_write(DDR_BIST, 0x00010001U);
    const uint32_t status = ddr_poll(DDR_BIST + 0x80, 4, 4);
    ddr_write(DDR_BIST, 0x00010000U);
    return status;
}

static unsigned probe_ddr3(void)
{
    ddr_write(DDR_BIST, 0x000E0006U);
    ddr_write(DDR_BIST + 0x10, 0);
    ddr_write(DDR_BIST + 0x14, UINT32_MAX);
    ddr_write(DDR_BIST + 0x18, 4);
    (void)probe_command(0x40003A00U);

    /* BIST addresses are in units of 16 bytes.  Only a compare at zero detects aliasing. */
    for (unsigned e = 5; e <= 15; e++) {
        ddr_write(DDR_BIST + 0x10, 1U << (e + 16));
        (void)probe_command(0x40003B00U);
        ddr_write(DDR_BIST + 0x10, 0);
        if (probe_command(0x80003A00U) & 8U) return e;
    }
    return 15;                    /* probe limit, never advertise this as usable */
}

static void map_ddr2(unsigned vendor)
{
    static const uint32_t map[] = {
        0x00001F1FU, 0x003F0707U, 0, 0x1F000000U,
        0x00001F1FU, 0x050F0505U, 0x05050505U, 0x00000505U,
        0x00003F3FU, 0x05050505U, 0x05050505U, 0x001F1F05U
    };
    const bool etron = DDR_FAMILY == 180 && vendor == 9;
    ddr_write(DDR_CTL + 0x064, etron ? 0x00510023U : 0x0051002CU);
    ddr_write(DDR_CTL + 0x100, etron ? 0x0B01160FU : DDR_FAMILY == 180 ? 0x0A011610U : 0x0B011610U);
    ddr_write(DDR_CTL + 0x120, 0x00000503U);
    for (unsigned i = 0; i < 12; i++) ddr_write(DDR_CTL + 0x200 + 4U * i, map[i]);
}

static void timings_ddr3(unsigned k)
{
    /* Columns k = 6..10.  Select by build, independently of the synthesized rate. */
#if DDR_BUILD == 1600
    static const uint32_t refresh[] = {0x00610024U, 0x0061002CU, 0x00610040U, 0x00610068U, 0x0061008CU};
    static const uint16_t timing[] = {0x903, 0x903, 0x904, 0x905, 0x906};
#elif DDR_BUILD == 2133
    static const uint32_t refresh[] = {0x00820030U, 0x0082003BU, 0x00820056U, 0x0082008BU, 0x008200BBU};
    static const uint16_t timing[] = {0x903, 0x903, 0x904, 0x906, 0x907};
#else
    static const uint32_t refresh[] = {0x0071002AU, 0x00710034U, 0x0071004BU, 0x0071007AU, 0x007100A4U};
    static const uint16_t timing[] = {0x903, 0x903, 0x904, 0x905, 0x907};
#endif
    ddr_write(DDR_CTL + 0x064, refresh[k - 6]);
    ddr_write(DDR_CTL + 0x120, timing[k - 6]);
}

static bool timings(const sg2002_ddr_info_t* info, unsigned generation)
{
    const uint32_t master = ddr_read(DDR_CTL);
    const unsigned w = (master >> 12) & 3U, d = master >> 30;
    /* The reference shifts the exponent itself.  Guard reserved encodings against
     * shift underflow.  They have no defined reference timing row. */
    const unsigned k = w <= 1 && d <= 2 ? (info->size_word >> (1U - w)) >> (2U - d) : 0;
    if (generation == 3) {
        if (k >= 6 && k <= 10) timings_ddr3(k);
    } else if (k == 6) {
        map_ddr2(info->vendor);
    }
    ddr_write(DDR_CTL + 0x060, 2);
    ddr_write(DDR_CTL + 0x060, 0);
    return w == 1 && d == 2 && k >= 6 && k <= 10;
}

static void monitors(void)
{
    const uint32_t base = 0x08008000U;
    for (uint32_t pair = base; pair <= base + 0x400; pair += 0x400) {
        ddr_write(pair + 0x50, 5);
        ddr_write(pair + 0xD0, 5);
        ddr_write(pair, 0x01000100U);
        ddr_update(pair + 4, 0x3FFU, 0);
        ddr_write(pair + 0x80, 0x01000100U);
        ddr_update(pair + 0x84, 0x3FFU, 0);
    }
    ddr_update(DDR_TOP + 0x014, 0x100U, 0x100U);
    for (unsigned i = 0; i < 12; i++) ddr_write(base + 0x80U * i, 0x00030001U);
}

/* SG2002_DDR_OK, SG2002_DDR_GEOMETRY (completed, but no usable timing row) or
 * SG2002_DDR_TEST_FAILED (stopped after the failed final test, monitors not started). */
int ddr_finish(sg2002_ddr_info_t* info, unsigned generation)
{
    info->size_word = generation == 3 ? probe_ddr3() : generation == 2 ? 6 : 0;
    ddr_write(DDR_PHY + 0x208, info->size_word);
    ddr_write(DDR_BIST, 0x00040000U);
    const bool valid = timings(info, generation);
    ddr_gate_clocks();
    if (!ddr_final_tests()) return SG2002_DDR_TEST_FAILED;
    monitors();
    return valid ? SG2002_DDR_OK : SG2002_DDR_GEOMETRY;
}
