// compare the SX1280 LI 4/5 explicit-header formula against TX-measured TXnb->TX_DONE times
#include <cstdio>
#include "../../src/lib/MLINK/mlink_toa.h"
int main()
{
    const int len[] = {13, 17, 31, 51, 53, 55, 57, 60, 62, 63, 64};
    const int meas[] = {3971, 4523, 6343, 8952, 9268, 9505, 9743, 10139, 10454, 10533, 10693};
    MlinkLora li{MlinkChip::SX128x, 6, 812500, 1, true, 12, true, false};
    MlinkLora nli = li; nli.longInterleave = false;
    for (int i = 0; i < 11; i++)
        printf("%3d B  measured %5d  LI-formula %5u (diff %5d)  normal-CR %5u (diff %5d)\n", len[i], meas[i], mlinkToaUs(li, len[i]),
               meas[i] - (int)mlinkToaUs(li, len[i]), mlinkToaUs(nli, len[i]), meas[i] - (int)mlinkToaUs(nli, len[i]));
}
