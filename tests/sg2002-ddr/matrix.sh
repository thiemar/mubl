#!/bin/sh
# From the µBL root, run sh tests/sg2002-ddr/matrix.sh ../DDR-handoff
# Every build uses the Nano SRAM layout for emulation. Only 181-1866 is the board default.
set -eu
handoff=${1:-../DDR-handoff}
python=${PYTHON:-python3}
for family in 180 181; do
    for mode in none ddr_auto_x16 ddr2_1333_x16 ddr3_1600_x16 ddr3_1866_x16 ddr3_2133_x16; do
        if [ "$family-$mode" = 180-ddr3_1600_x16 ]; then continue; fi
        rate=$(echo "$mode" | cut -d_ -f2)
        profile=$family-$rate
        dir=build/ddr-matrix/$profile
        make -s -j4 BOARD=licheervnano BUILD="$dir" DDR_PLATFORM="cv${family}x" DDR_CFG="$mode"
        "$python" tools/sg2002_fip.py info "$dir/fip.bin"
        "$python" tests/sg2002-ddr/rv64.py "$dir" "$handoff" --profile "$profile"
    done
done
