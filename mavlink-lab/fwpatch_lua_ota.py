import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

rep('lib/tx-crsf/TXModuleParameters.cpp', '''#elif defined(RADIO_SX128X)
#define STR_LUA_PACKETRATES \\
"50Hz(-115dBm);''', '''#elif defined(RADIO_SX128X)
#if defined(MLINK)
#define STR_LUA_MLINK "M33 LI8(-113dBm);M50(-112dBm);M83(-108dBm);"
#else
#define STR_LUA_MLINK ""
#endif
#define STR_LUA_PACKETRATES STR_LUA_MLINK \\
"50Hz(-115dBm);''')

rep('lib/OTA/OTA.cpp', '    OtaIsFullRes = (packetSize == OTA8_PACKET_SIZE);\n', '''    OtaIsFullRes = (packetSize >= OTA8_PACKET_SIZE); // MLINK rates reuse OTA8 for SYNC and the RC block
#if defined(MLINK)
    OtaIsMlink = (packetSize > OTA8_PACKET_SIZE);
#endif
''')
rep('lib/OTA/OTA.cpp', '#include "OTA.h"\n', '#include "OTA.h"\n#if defined(MLINK)\n#include "mlink_elrs.h"\n#endif\n')
