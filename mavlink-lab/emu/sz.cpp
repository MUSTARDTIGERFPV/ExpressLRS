#include <cstdio>
#include "../../src/lib/MLINK/mlink.h"
int main()
{
    printf("endpoint %zu B (relTx %zu, relRx %zu, streams %zu, streamRx %zu, egress %d)\n", sizeof(MlinkEndpoint), sizeof(MlinkRelTx),
           sizeof(MlinkRelRx), sizeof(MlinkStreams), sizeof(MlinkStreamRx), MLINK_EGRESS_BUF);
}
