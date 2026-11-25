// sanity: reproduce mLRS 22,560 us and ELRS 6,690 us
#include <cstdio>
#include <initializer_list>
#include "../../src/lib/MLINK/mlink_toa.h"
int main()
{
    MlinkLora mlrs{MlinkChip::SX126x, 6, 500000, 1, false, 12, false, false};
    MlinkLora elrs{MlinkChip::SX127x, 6, 500000, 4, false, 8, false, false};
    printf("mLRS 91B SF6 4/5 pre12: %u us (expect 22560)\n", mlinkToaUs(mlrs, 91));
    printf("ELRS 13B SF6 4/8 pre8 : %u us (expect ~6690)\n", mlinkToaUs(elrs, 13));
    MlinkLora ex = mlrs; ex.explicitHeader = true;
    for (int pl : {19, 20, 21, 24, 72, 75, 78, 81, 84})
        printf("SF6 4/5 pre12 %3dB implicit %6u explicit %6u\n", pl, mlinkToaUs(mlrs, pl), mlinkToaUs(ex, pl));
    return 0;
}
