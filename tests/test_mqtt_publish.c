#include "mqtt_publish_packet.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
    uint8_t out[256], payload[180] = {0};
    size_t size;
    payload[0]=0;payload[1]=255;payload[2]=0;
    size=mqtt_build_publish(out,sizeof(out),"robocar/imu",payload,3);
    assert(size==18 && out[0]==0x30 && out[1]==16 && out[3]==11);
    assert(memcmp(out+15,payload,3)==0); /* zero bytes preserved */
    size=mqtt_build_publish(out,sizeof(out),"x",payload,sizeof(payload));
    assert(size==186 && out[1]==183 && out[2]==1); /* multi-byte remaining length */
    assert(memcmp(out+6,payload,sizeof(payload))==0);
    assert(!mqtt_build_publish(out,7,"x",payload,180));
    assert(!mqtt_build_publish(out,sizeof(out),"x/#",payload,3));
    assert(!mqtt_build_publish(out,sizeof(out),"",payload,3));
    assert(!mqtt_build_publish(out,sizeof(out),"x",NULL,1));
    assert(mqtt_build_publish(out,sizeof(out),"x",NULL,0)==5);
    puts("MQTT QoS0 framing: embedded zeros, two-byte lengths and bounds passed.");
    return 0;
}
