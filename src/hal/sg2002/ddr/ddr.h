/*
 * SG2002 / CV18xx x16 DDR cold-boot initialization and training.
 *
 * All code, data, and stack must reside outside DRAM. Call once with DRAM clients quiescent;
 * training is destructive. µBL invokes this on the big C906 after system PLL setup while the
 * small C906 executes µBL (park.c).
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
    SG2002_DDR_GEOMETRY = 2,    /* no usable x16 timing row */
    SG2002_DDR_TEST_FAILED = 3  /* a final BIST failed or hung: BIST off, monitors not started */
};

/* Bootloader entry point. `info` must point to non-null SRAM storage. A disabled build
 * (DDR_BUILD == 0) returns SG2002_DDR_OK with size_word == 0. A hardware status poll that
 * gives up (DDR_POLL_LIMIT) does not end training; the size probe and the final BIST decide.
 * Unlike sg2002_ddr_init(), a final BIST that fails or does not finish returns
 * SG2002_DDR_TEST_FAILED after disabling BIST instead of halting permanently. */
int sg2002_ddr_boot(sg2002_ddr_info_t* info);

/* Reference-trace entry point matching FSBL behavior, including synthetic mismatch cases and
 * permanent halt on final BIST failure. Use sg2002_ddr_boot() in the bootloader. */
int sg2002_ddr_init(void);

#ifdef __cplusplus
}
#endif
#endif
