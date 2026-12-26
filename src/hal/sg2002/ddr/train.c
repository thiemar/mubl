/*
 * Cold-boot x16 PHY training and destructive memory tests. Executes from SRAM with all DRAM
 * clients idle; each training pass temporarily disables ports and low-power controls.
 */
#include "internal.h"

/* The BIST engine also generates patterns for PHY-initiated training. Only standalone tests and
 * read-valid sweeps trigger a software start and check the BIST status register. */
enum pattern {
    PRBS, SRAM_TEST, WRITE_LEVEL, READ_GATE, WRITE_DQ, WRITE_DM, READ_LEVEL
};

static void load_pattern(enum pattern pattern)
{
    static const uint32_t queue[][6] = {
        [PRBS]        = {0x401FFA00U, 0x801FFA00U},
        [SRAM_TEST]   = {0x40102C0FU, 0x80102C0FU, 0, 0xC0000001U},
        [WRITE_LEVEL] = {0x40000A00U},
        [READ_GATE]   = {0x80003A00U},
        [WRITE_DQ]    = {0x401FFA00U, 0x801FFA00U, 0x40102C00U, 0x80102C00U},
        [WRITE_DM]    = {0x40102600U, 0x40102E00U, 0x80102E00U},
        [READ_LEVEL]  = {0x401FFA02U, 0x801FFA02U, 0x40102C02U, 0x80102C02U, 0xC0000001U},
    };
    const bool sram = pattern == SRAM_TEST;
    ddr_write(DDR_BIST, sram ? 0x000C000CU : 0x00060006U);
    if (sram || pattern == WRITE_DQ || pattern == WRITE_DM || pattern == READ_LEVEL) {
        ddr_write(DDR_BIST + 0x24, 0x0F05U);
    }
    for (uint32_t i = 0; i < 6; i++) {
        ddr_write(DDR_BIST + 0x40 + 4U * i, queue[pattern][i]);
    }
    ddr_write(DDR_BIST + 0x10, 0);
    ddr_write(DDR_BIST + 0x14, 0x000FFFFFU);
    ddr_write(DDR_BIST + 0x18, sram ? 0x20U : 4U);
}

static bool bist_passed(void)
{
    ddr_write(DDR_BIST, 0x00030003U);
    const uint32_t status = ddr_poll(DDR_BIST + 0x80, 4, 4);
    const bool ok = (status & 0xCU) == 4U;   /* done, and without an error */
    if (!ok) {
        /* Drain both halves of the odd and even error data before disabling BIST. */
        for (uint32_t off = 0x88; off <= 0x94; off += 4) (void)ddr_read(DDR_BIST + off);
    }
    ddr_write(DDR_BIST, 0x00050000U);
    return ok;
}

static bool test_memory(enum pattern pattern)
{
    load_pattern(pattern);
    return bist_passed();
}

static void controller_patch(bool high)
{
    ddr_write(DDR_CTL + 0x030, high ? 2U : 0U);
    ddr_write(DDR_CTL + 0x1A0, high ? 0x00400018U : 0xC0400018U);
    ddr_write(DDR_TOP + 0x014, high ? 0U : 0xFFFU);
#if DDR_FAMILY == 180
    ddr_write(DDR_CTL + 0x00C, 0x63746371U);
    ddr_write(DDR_CTL + 0x044, high ? 0x08000000U : 0x14000000U);
#endif
}

void ddr_gate_clocks(void)
{
    ddr_write(0x08006044U, DDR_FAMILY == 180 ? 0x6C81U : 0x2C81U);
    ddr_update(DDR_CTL + 0x190, 0x1F000000U, 0x06000000U);
    ddr_write(DDR_PHY + 0x0F4, 0x00030033U);
#if DDR_FAMILY == 180
    ddr_update(DDR_CTL + 0x030, 0x1E00U, 0xA00U);
#else
    ddr_update(DDR_CTL + 0x030, 0x200U, 0x200U);
#endif
    ddr_update(DDR_CTL + 0x148, 0x80800000U, 0x80800000U);
}

static void ports(uint32_t enable)
{
    /* Port 0 stays open. */
    ddr_write(DDR_CTL + 0x540, enable);
    ddr_write(DDR_CTL + 0x5F0, enable);
    ddr_write(DDR_CTL + 0x6A0, enable);
}

static uint32_t enter_training(void)
{
    ports(0);
    ddr_poll(DDR_CTL + 0x3FC, UINT32_MAX, 0);
    const uint32_t power = ddr_read(DDR_CTL + 0x030);
    ddr_write(DDR_CTL + 0x030, power & ~0x2BU);
    ddr_write(0x08006044U, 0x12F5U);
    ddr_write(DDR_PHY + 0x0F4, 0);
    ddr_update(DDR_CTL + 0x030, DDR_FAMILY == 180 ? 0xA00U : 0x200U, 0);
    ddr_update(DDR_CTL + 0x148, 0x80800000U, 0);
    return power & 0x2BU;
}

static void leave_training(uint32_t saved)
{
    ddr_update(DDR_CTL + 0x030, 0x2BU, saved);
    ports(1);
    ddr_gate_clocks();
}

static void park_ca(bool on)
{
    ddr_write(DDR_PHY + 0x174, 1);
    ddr_poll(DDR_PHY + 0x3030, 0x300U, 0x300U);
    ddr_write(DDR_TOP, on ? 0x1BU : 0U);
    ddr_write(DDR_TOP + 0x004, 1);
    ddr_write(DDR_TOP + 0x008, 0x01FFFFCBU);
    ddr_write(DDR_TOP + 0x00C, 0x3FFFFFFFU);
    ddr_write(DDR_PHY + 0x174, 0x10U);
}

static void write_mr(uint32_t number, uint16_t payload)
{
    const uint32_t zq = ddr_read(DDR_CTL + 0x180);
    const bool restore = (zq & 0x80000000U) == 0;
    if (restore) ddr_write(DDR_CTL + 0x180, zq | 0x80000000U);
    ddr_poll(DDR_CTL + 0x018, 1, 0);
    ddr_write(DDR_CTL + 0x010, (number << 12) | 0x10U);
    ddr_write(DDR_CTL + 0x014, payload);
    ddr_update(DDR_CTL + 0x010, 0x80000000U, 0x80000000U);
    if (restore) ddr_update(DDR_CTL + 0x180, 0x80000000U, 0);
}

static bool enter_mpr(uint32_t request, bool ddr3)
{
    /* Auto builds sample the MPR request bit even when DDR2 is detected. */
    if (DDR_BUILD == 1333 || (ddr_read(request) & 0x10U) == 0 || !ddr3) return false;
    ddr_update(DDR_CTL + 0x060, 1, 1);
    write_mr(3, (uint16_t)(ddr_read(DDR_CTL + 0x0E0) | 4U));
    return true;
}

static void leave_mpr(void)
{
    write_mr(3, (uint16_t)(ddr_read(DDR_CTL + 0x0E0) & ~4U));
    ddr_update(DDR_CTL + 0x060, 1, 0);
}

static void write_level(void)
{
    ddr_write(DDR_PHY + 0x05C, 0x00FE0000U);
    const uint32_t saved = enter_training();
    const bool termination = (ddr_read(DDR_CTL + 0x244) & 1U) != 0;
    load_pattern(WRITE_LEVEL);

    uint32_t mr1 = 0;
    if (termination) {
        /* Move RTT_WR from MR2 to MR1's non-contiguous RTT_NOM field for this pass. */
        const uint32_t mr2 = ddr_read(DDR_CTL + 0x0E0) >> 16;
        const uint32_t rtt = (mr2 >> 9) & 3U;
        if (rtt != 0) {
            write_mr(2, (uint16_t)(mr2 & ~0x600U));
            mr1 = (ddr_read(DDR_CTL + 0x0DC) & ~0x244U) | ((rtt & 2U) << 5) | ((rtt & 1U) << 2);
        }
    } else {
        mr1 = (ddr_read(DDR_CTL + 0x0DC) & ~0x204U) | 0x40U;
        write_mr(1, (uint16_t)mr1);
    }
    write_mr(1, (uint16_t)(mr1 | 0x80U));
    ddr_update(DDR_PHY + 0x180, 0x11U, termination ? 0x11U : 1U);
    ddr_poll(DDR_PHY + 0x3444, 1, 1);
    ddr_write(DDR_BIST, 0x00040000U);
    ddr_update(DDR_CTL + 0x060, 1, 0);
    write_mr(1, (uint16_t)ddr_read(DDR_CTL + 0x0DC));
    write_mr(2, (uint16_t)(ddr_read(DDR_CTL + 0x0E0) >> 16));
    leave_training(saved);
}

static void read_gate(bool ddr3)
{
    const uint32_t saved = enter_training();
    const bool mpr = enter_mpr(DDR_PHY + 0x184, ddr3);
    load_pattern(READ_GATE);
    ddr_update(DDR_PHY + 0x184, 1, 1);
    ddr_poll(DDR_PHY + 0x3444, 2, 2);
    ddr_write(DDR_BIST, 0x00040000U);
    if (mpr) leave_mpr();
    leave_training(saved);
}

enum write_lanes { DQ = 1, DM = 2 };

static void train_write(uint32_t lanes)
{
    const uint32_t saved = enter_training();
    park_ca(true);
    ddr_update(DDR_PHY + 0x0BC, 0x3000U, lanes << 12);
    if (lanes == DM) ddr_update(DDR_CTL + 0x00C, 0x80U, 0x80U);
    load_pattern(lanes == DM ? WRITE_DM : WRITE_DQ);
    ddr_update(DDR_PHY + 0x18C, 0x411U, lanes == DM ? 0x11U : 0x411U);
    ddr_poll(DDR_PHY + 0x3444, 8, 8);
    ddr_update(DDR_CTL + 0x00C, 0x80U, 0);
    ddr_write(DDR_BIST, 0x00040000U);
    park_ca(false);
    leave_training(saved);
}

static void read_request(void)
{
    ddr_update(DDR_PHY + 0x188, 1, 1);
    ddr_poll(DDR_PHY + 0x3444, 4, 4);
}

static void read_delay(uint32_t value)
{
    ddr_write(DDR_PHY + 0xB14, value);
    ddr_write(DDR_PHY + 0xB44, value);
}

static void sweep_read_valid(void)
{
    load_pattern(PRBS);
    /* Both lanes intentionally reuse non-delay bits read from lane 0. */
    const uint32_t base = ddr_read(DDR_PHY + 0xB14) & ~0x001F0000U;
    (void)ddr_read(DDR_PHY + 0xB44);
    const uint32_t offset = ddr_read(DDR_PHY + 0x094) & 0xFU;
    for (uint32_t i = 9; i >= 2; i--) {
        read_delay(base | (i << 16));
        if (!bist_passed()) {
            read_delay(base | (((i + 1U + offset) & 0x1FU) << 16));
            break;
        }
    }
}

static void read_level(bool ddr3)
{
    ddr_update(DDR_PHY + 0x08C, 0xF0U, 0x10U);
    const uint32_t saved = enter_training();
    park_ca(true);
    ddr_update(DDR_PHY + 0x080, 0x7F7F0000U, 0x1F200000U);
    const uint32_t mode = ddr_read(DDR_PHY + 0x08C);
    ddr_write(DDR_PHY + 0x08C, mode & ~0xEU);
    const bool mpr = enter_mpr(DDR_PHY + 0x188, ddr3);
    load_pattern(READ_LEVEL);
    read_request();
    if ((mode & 4U) != 0) {
        ddr_update(DDR_PHY + 0x08C, 4, 0);
        read_request();
        ddr_update(DDR_PHY + 0x08C, 4, 4);
    }
    if (mpr) leave_mpr();
    sweep_read_valid();
    ddr_write(DDR_BIST, 0x00040000U);
    park_ca(false);
    leave_training(saved);
}

void ddr_train(bool ddr3)
{
    /* These five PRBS checks drain error data but allow training to continue. */
    (void)test_memory(PRBS);
    controller_patch(false);
    if (ddr3) write_level();
    (void)test_memory(PRBS);
    read_gate(ddr3);
    (void)test_memory(PRBS);
    train_write(DQ | DM);
    train_write(DQ);
    train_write(DM);
    (void)test_memory(PRBS);
    read_level(ddr3);
    (void)test_memory(PRBS);
    controller_patch(true);
}

/* Post-sizing final BIST: a PRBS failure skips the SRAM test and leaves BIST disabled without
 * starting AXI monitors. */
bool ddr_final_tests(void)
{
    return test_memory(PRBS) && test_memory(SRAM_TEST);
}
