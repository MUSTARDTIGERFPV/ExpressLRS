import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

FMT = ('"#%s fIn=%u fOut=%u fBad=%u strIn=%u strSent=%u sup=%u relIn=%u relOut=%u seg=%u retx=%u pTx=%u pRx=%u '
       'dMiss=%u relDropFull=%u\\n"')
ARGS = ('mlinkEp->st.framesIn, mlinkEp->st.framesOut, mlinkEp->st.framesBad, mlinkEp->st.strIn, mlinkEp->st.strSent, '
        'mlinkEp->st.strSuperseded, mlinkEp->st.relBytesIn, mlinkEp->st.relBytesOut, mlinkEp->st.segSent, mlinkEp->st.segRetx, '
        'mlinkEp->st.pktTx, mlinkEp->st.pktRx, mlinkEp->st.deltaMiss, mlinkEp->st.relDropFull')

rep('src/tx_main.cpp', '''      TxUSB->printf("#TOA");''', '''      if (mlinkEp)
        TxUSB->printf(''' + FMT.replace('#%s', '#TXM') + ''', ''' + ARGS + ''');
      TxUSB->printf("#TOA");''')
rep('src/rx_main.cpp', '''            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u''', '''            if (mlinkEp)
                SERIAL_PROTOCOL_TX.printf(''' + FMT.replace('#%s', '#RXM') + ''', ''' + ARGS + ''');
            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u''')
