/*
 * SG2002 / CV18xx x16 cold start.  All code, data and stack must be outside DRAM.
 * Call once with DRAM clients quiescent, before system PLL setup.  Destructive.
 */
#ifndef SG2002_DDR_H
#define SG2002_DDR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t conf, efuse;       /* raw strap words, sampled once */
    uint32_t chip_id;
    uint32_t vendor;            /* after package and strap overrides */
    uint32_t rate;              /* effective PLL parameter in MT/s */
    uint32_t size_word;         /* raw exponent in MiB, including probe limit */
} sg2002_ddr_info_t;

enum {
    SG2002_DDR_OK = 0,
    SG2002_DDR_UNSUPPORTED = 1, /* unrecognized vendor or generation conflict */
    SG2002_DDR_GEOMETRY = 2     /* no usable x16 timing row */
};

/* Board entry.  Supply a non-null SRAM result.  A disabled build returns zero with
 * size_word zero.  Status waits and the two fatal BIST loops have no timeout. */
int sg2002_ddr_boot(sg2002_ddr_info_t* info);

/* Reference transaction contract, including synthetic mismatch cases.  Use the
 * checked entry above in the bootloader.  This entry has no board policy. */
int sg2002_ddr_init(void);

#ifdef __cplusplus
}
#endif
#endif
