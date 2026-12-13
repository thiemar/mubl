/*
 * SG2002 DDR controller, PHY, pin-routing, and patch register tables.
 *
 * Generated from the reference CSV tables into vectors.inc. All tables are read-only so they can
 * execute before .data and .bss initialization.
 */
#include "internal.h"

#if DDR_BUILD != 0

/* Each 4-byte step indexes the shared 32-bit operand pool. Offsets are relative to DDR_PHY
 * (0x4000+ targets DDR_CTL). OP_END terminates a sequence. */
enum { OP_END, OP_W, OP_ADD, OP_MASK };
struct step {
    uint16_t offset;
    uint8_t op, operand;
};

struct setup {
    const struct step *controller, *phy, *patches;
};

struct route {
    uint8_t setup, pins;                 /* pins == 0 retains default PHY pin routing */
};

#include "vectors.inc"

static void apply(const struct step* s)
{
    for (; s->op != OP_END; s++) {
        const uint32_t addr = DDR_PHY + s->offset;
        uint32_t value = operands[s->operand];
        if (s->op == OP_ADD) value += ddr_read(addr);
        if (s->op == OP_MASK) {
            /* Full-width mask, but the read-modify-write bus read is required. */
            ddr_update(addr, 0xFFFFFFFFU, value);
        } else {
            ddr_write(addr, value);
        }
    }
}

void ddr_vectors(unsigned vendor, unsigned package)
{
    /* 5-bit vendor selects a route; vendor 12 on package 1 uses slot 32. */
    const struct route r = routes[vendor == 12U && package == 1U ? 32U : vendor];
    const struct setup* s = &setups[r.setup];

    apply(s->controller);
    ddr_write(DDR_TOP + 0x020U, 0);
    ddr_write(0x030001D8U, 0x007788AAU);
    ddr_write(0x030001DCU, 0x00002299U);

    apply(s->phy);
    ddr_write(DDR_PHY + 0x0A4U, 0x02620504U);
    (void)ddr_read(DDR_PHY + 0x3000U);
    (void)ddr_read(DDR_CTL + 0x190U);
    (void)ddr_read(DDR_CTL + 0x194U);

    if (r.pins != 0U) {
        for (unsigned i = 0; i < 12U; i++) ddr_write(DDR_PHY + 4U * i, pin_maps[r.pins - 1U][i]);
    }
    if (s->patches) apply(s->patches);
#if DDR_BUILD == 1333
    /* Fixed DDR2-1333 only; auto DDR2 retains the patch-table values. */
    ddr_write(DDR_PHY + 0x500U, 0x00001001U);
    ddr_write(DDR_PHY + 0x540U, 0x00001001U);
#endif
}
#endif
