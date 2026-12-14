#include "mss_scia.h"
#include <assert.h>
#include <string.h>
// The queue seam is memory-only. Any accidental call into a host parser fails.
void fp2_radar_host_feed(Fp2RadarHostLink *link,const uint8_t *bytes,size_t size) {
    (void)link; (void)bytes; (void)size; assert(0);
}
int main(void) {
    Fp2MssSciA port={0};
    uint8_t source[FP2_SCIA_TX_BYTES];
    for (size_t i=0;i<sizeof(source);++i) source[i]=(uint8_t)i;
    fp2_mss_scia_queue(&port,source,sizeof(source)-1);
    assert(port.tx_write==FP2_SCIA_TX_BYTES-1 && !port.transmit_overflow);
    assert(memcmp(port.tx,source,sizeof(source)-1)==0);
    fp2_mss_scia_queue(&port,source,1);
    assert(port.transmit_overflow && port.tx_write==FP2_SCIA_TX_BYTES-1);
    memset(&port,0,sizeof(port)); port.tx_read=4090; port.tx_write=4090;
    fp2_mss_scia_queue(&port,source,8);
    assert(port.tx_write==2 && !port.transmit_overflow);
    assert(memcmp(port.tx+4090,source,6)==0 && memcmp(port.tx,source+6,2)==0);
    source[0]=99; assert(port.tx[4090]==0); // caller storage is copied, not borrowed
    port.tx_read=3;
    fp2_mss_scia_queue(&port,NULL,0); assert(!port.transmit_overflow && port.tx_write==2);
    fp2_mss_scia_queue(&port,source,1); assert(port.transmit_overflow && port.tx_write==2);
}
