/*
 * SG2002: where the application region is.  It can be in SRAM (always there) or in the DDR
 * (boards/licheervnano), which the big core trains at a cold start while µBL starts on the small
 * core: until training has ended, and for good if it failed, the region is not there and nothing
 * may touch it (park.c, system.c, flash.c).
 */
#ifndef MUBL_SG2002_APP_REGION_H
#define MUBL_SG2002_APP_REGION_H

#include "sg2002.h"
#include "mubl_sg2002.h"

#define SG2002_APP_IN_DDR (MUBL_APP_BASE >= MUBL_SG2002_DDR_BASE)

static inline bool sg2002_app_ready(void)
{
#if SG2002_APP_IN_DDR
    return mubl_sg2002_ddr_size() >= (uint64_t)(MUBL_APP_BASE - MUBL_SG2002_DDR_BASE) + MUBL_APP_SIZE;
#else
    return true;
#endif
}

#endif /* MUBL_SG2002_APP_REGION_H */
