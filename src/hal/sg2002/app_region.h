/*
 * SG2002 application-region readiness check.
 *
 * The application region may reside in SRAM (always accessible) or in DDR (as on licheervnano),
 * which is initialized asynchronously by the big core on cold boot. Until DDR training succeeds,
 * accesses to a DDR application region are rejected by park.c, system.c, and flash.c.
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
