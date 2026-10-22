#include "mqtt_receive.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned packets;
static void packet(const uint8_t *data,size_t size,size_t body,void *context) {
    (void)context;
    assert(size==6 && body==2 && data[0]==0x30 && data[2]==0 && data[5]==0);
    packets++;
}
int main(void) {
    const uint8_t frame[]={0x30,4,0,1,'x',0};
    MqttReceiver rx;
    for(size_t split=0;split<=sizeof(frame);++split) {
        mqtt_receive_reset(&rx); packets=0;
        assert(mqtt_receive_feed(&rx,frame,split,packet,NULL));
        assert(mqtt_receive_feed(&rx,frame+split,sizeof(frame)-split,packet,NULL));
        assert(packets==1 && rx.used==0);
    }
    uint8_t pair[12];memcpy(pair,frame,6);memcpy(pair+6,frame,6);
    packets=0; assert(mqtt_receive_feed(&rx,pair,sizeof(pair),packet,NULL) && packets==2);
    const uint8_t oversized[]={0x30,0xff,0x7f};mqtt_receive_reset(&rx);
    assert(!mqtt_receive_feed(&rx,oversized,sizeof(oversized),packet,NULL));
    const uint8_t malformed[]={0x30,0x80,0x80,0x80,0x80};mqtt_receive_reset(&rx);
    assert(!mqtt_receive_feed(&rx,malformed,sizeof(malformed),packet,NULL));
    puts("MQTT receive: every split, coalesced packets, embedded-zero STOP and malformed lengths passed.");
}
