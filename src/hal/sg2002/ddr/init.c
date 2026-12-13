/*
 * CV180x / CV181x x16 DDR cold-boot initialization.
 *
 * The compile-time DDR_BUILD profile selects the register tables and training path even if
 * hardware detection overrides the synthesizer rate. Requires no initialized .data/.bss, C
 * library, or DRAM-resident parameter block.
 */
#include "internal.h"

#if DDR_BUILD != 0

struct device {
    uint8_t package, density, vendor;
};

static struct device identify(uint32_t conf, uint32_t efuse)
{
    const struct device fuse = {efuse >> 29, (efuse >> 26) & 7U, (efuse >> 21) & 31U};
    const unsigned strap = (conf >> 28) & 7U;
#if DDR_FAMILY == 181
    /* External J and K override all three fields, irrespective of the strap. */
    if (fuse.package == 5) return (struct device){5, 0, DDR_BUILD == 1333 ? 30 : 31};
    if (fuse.package == 6) return (struct device){6, 0, 29};
    if (strap == 3) return (struct device){fuse.package, 0, 0};
    if (strap == 4) return fuse;
    static const struct device fixed[] = {
        {2,3,2}, {2,4,1}, {2,2,3}, {0,0,0}, {0,0,0}, {1,3,2}, {1,2,3}, {1,1,4}
    };
#else
    if (strap == 0 || strap == 4) return fuse;
    static const struct device fixed[] = {
        {0,0,0}, {0,0,0}, {3,2,3}, {3,1,4}, {0,0,0}, {0,0,0}, {1,2,3}, {1,1,4}
    };
#endif
    return fixed[strap];
}

static uint32_t chip_id(struct device dev)
{
    const bool p1 = dev.package == 1;
#if DDR_FAMILY == 181
    if (dev.density == 4) return 0x1813FU;
    if (dev.density >= 1 && dev.density <= 3) {
        return (p1 ? 0x1810CU : 0x1810FU) + 16U * (dev.density - 1U);
    }
    return dev.vendor >= 29 ? 0x1815U : 0;
#else
    if (dev.density == 1 || dev.density == 2) {
        return (p1 ? 0x1800CU : 0x1800BU) + 16U * (dev.density - 1U);
    }
    return 0;
#endif
}

static unsigned memory_type(unsigned vendor)
{
    if (vendor == 4 || vendor == 9 || vendor == 14) return 2;
    if (vendor >= 1 && vendor <= 16) return 3;
#if DDR_FAMILY == 181
    if (vendor == 30) return 2;
    if (vendor == 17 || vendor == 29 || vendor == 31) return 3;
#endif
    return 0;
}

/* No spread spectrum. Rates are compile-time constants to avoid division helpers. */
static void synth(uint32_t rate)
{
    static const struct {
        uint32_t set, span, step;
    } words[] = {
        {0x243DAFCEU, 0xCFU, 0xAC1BU},   /* 1333 */
        {0x1E147AE1U, 0xFAU, 0x7647U},   /* 1600 */
        {0x19EE5846U, 0x122U, 0x57E6U},  /* 1866 */
        {0x169DD5A7U, 0x14CU, 0x42F7U}   /* 2133 */
    };
    const unsigned i = rate == 1333 ? 0 : rate == 1600 ? 1 : rate == 1866 ? 2 : 3;
    ddr_write(0x03002954U, words[i].set);
    ddr_write(0x03002958U, words[i].span);
    ddr_write(0x0300295CU, words[i].step);
    const uint32_t ctrl = ddr_read(0x03002950U);
    ddr_write(0x03002950U, ((ctrl ^ 1U) & ~0x7EU) | 0x20U);
}

static void start_pll(uint32_t rate, bool ddr3)
{
    ddr_write(DDR_PLL + 0x28, 0);
    ddr_write(DDR_PLL + 0x54, 0x00080001U);
    if (ddr3) ddr_write(DDR_PLL + 0x58, DDR_BUILD == 2133 ? 0x01000808U : 0x01010808U);
    synth(rate);
    ddr_update(DDR_PLL + 0x0C, 0xFFFFU, 0x030BU);
    ddr_update(DDR_PLL + 0x10, 0xFFU, 0);
    ddr_write(DDR_PLL + 0x04, 1);
    ddr_update(DDR_PLL + 0x0C, 0x80U, 0x80U);
    ddr_poll(DDR_PLL + 0x10, 0x8000U, 0x8000U);
}

/* Preserve counter reads and scratch writes even for a zero-tick delay. */
static void delay_ticks(uint32_t ticks)
{
    const uint32_t start = ddr_counter();
    ddr_write(0x03000088U, ticks);
    while ((uint32_t)(ddr_counter() - start) < ticks) {
    }
}

static void select_clock(uint32_t rate)
{
    ddr_write(DDR_PHY + 0x118, 0);
    (void)ddr_read(DDR_PLL + 0x4C);
    ddr_write(DDR_PLL + 0x04, 0);
    ddr_write(DDR_PLL + 0x08, 0);
    ddr_update(DDR_PLL + 0x0C, 0x80U, 0);

    /* Only the sixth read controls the swap; write back without an intervening read. */
    for (unsigned i = 0; i < 5; i++) (void)ddr_read(DDR_PLL + 0x4C);
    const uint32_t status = ddr_read(DDR_PLL + 0x4C);
    const uint32_t request = (status >> 8) & 3U;
    if ((status & 1U) && request != 3) {
        const uint32_t current = (status >> 4) & 3U;
        ddr_write(DDR_PLL + 0x4C, (status & ~0x330U) | (current << 8) | (request << 4));
        if (request == 2) {
            ddr_update(DDR_PLL + 0x0C, 0x6000U, 0);
            synth(rate);
        } else {
            const uint32_t bit = 1U << (13U + request);
            ddr_update(DDR_PLL + 0x0C, bit, bit);
        }
    }
    ddr_write(DDR_PLL + 0x04, 1);
    ddr_update(DDR_PLL + 0x0C, 0x80U, 0x80U);
    ddr_write(DDR_PLL + 0x08, 1);
    uint32_t lock;
    do {
        lock = ddr_read(DDR_PLL + 0x10);
        delay_ticks(0);
    } while (!(lock & 0x8000U));
}

static void outputs_on(void)
{
    ddr_update(DDR_PHY + 0x154, 1, 0);
    ddr_write(DDR_PHY + 0x130, 0);
}

static void dfi_update(uint32_t mask, uint32_t value)
{
    ddr_write(DDR_CTL + 0x320, 0);
    ddr_update(DDR_CTL + 0x1B0, mask, value);
    ddr_write(DDR_CTL + 0x320, 1);
}

static void start_dfi(uint32_t rate)
{
    dfi_update(0x20U, 0x20U);
    ddr_update(DDR_PLL + 0x40, 0x41000000U, 0);
    (void)ddr_read(DDR_PLL + 0x40);
    ddr_write(DDR_PLL + 0x40, 0);
    ddr_update(DDR_PLL + 0x1C, 0x80U, 0x80U);
    ddr_write(DDR_PLL, 0);
    ddr_update(DDR_PLL + 0x1C, 0x80U, 0);
    ddr_poll(DDR_PHY + 0x3028, 0x100U, 0x100U);
    select_clock(rate);

    outputs_on();
    const uint32_t speed = ddr_read(DDR_PLL + 0x4C) & 0x30U;
    ddr_update(DDR_PHY + 0x040, 0x20002U, 0);
    if (speed) {
        ddr_update(DDR_PHY + 0x040, 0x20002U, 0x20002U);
        ddr_poll(DDR_PHY + 0x3014, 0x10000U, 0x10000U);
    }
    ddr_write(DDR_PLL + 0x40, 0x80000000U);
    ddr_write(DDR_PLL, 0);
    if (DDR_FAMILY == 181) delay_ticks(200U * 25U);
    delay_ticks(20U * 25U);
    ddr_write(DDR_PHY + 0x120, 0x10U);
    ddr_write(DDR_PHY + 0x118, 1);
    outputs_on();
    ddr_update(DDR_PHY + 0x204, 1U << 18, 1U << 18);
    ddr_update(DDR_PHY + 0x224, 1U << 18, 1U << 18);
    ddr_poll(DDR_CTL + 0x1BC, 1, 1);
    dfi_update(0x3FU, 5);
    ddr_poll(DDR_CTL + 0x004, 7, 1);
}

static int initialize(sg2002_ddr_info_t* info, bool checked)
{
    info->conf = ddr_read(0x03000004U);
    info->efuse = ddr_read(0x03050108U);
    const struct device dev = identify(info->conf, info->efuse);
    info->chip_id = chip_id(dev);
    ddr_write(0x0300008CU, info->chip_id);
    info->vendor = dev.vendor;
    info->size_word = 0;

    const unsigned detected = memory_type(dev.vendor);
    const unsigned generation = DDR_BUILD == 1 ? detected : DDR_BUILD == 1333 ? 2 : 3;
    info->rate = DDR_BUILD == 1 ? 1866 : DDR_BUILD;
    if (detected == 2) info->rate = 1333;
    if (detected == 3 && DDR_FAMILY == 180) info->rate = 1866;
    if (checked && (!detected || detected != generation)) return SG2002_DDR_UNSUPPORTED;

    start_pll(info->rate, generation == 3);
    ddr_vectors(dev.vendor, dev.package);
    start_dfi(info->rate);
    ddr_train(generation == 3);
    const int finished = ddr_finish(info, generation);
    if (finished == SG2002_DDR_TEST_FAILED && !checked) {
        for (;;) {                    /* reference behavior: halt permanently on final BIST failure */
        }
    }
    return checked ? finished : SG2002_DDR_OK;
}
#else
static int initialize(sg2002_ddr_info_t* info, bool checked)
{
    (void)checked;
    *info = (sg2002_ddr_info_t){0};
    return SG2002_DDR_OK;
}
#endif

int sg2002_ddr_init(void)
{
    sg2002_ddr_info_t info;
    return initialize(&info, false);
}

int sg2002_ddr_boot(sg2002_ddr_info_t* info)
{
    return initialize(info, true);
}
