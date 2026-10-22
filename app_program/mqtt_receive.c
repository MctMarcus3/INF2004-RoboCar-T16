#include "mqtt_receive.h"
void mqtt_receive_reset(MqttReceiver *r) { r->used = 0; }
bool mqtt_receive_feed(MqttReceiver *r, const void *input, size_t size,
                       mqtt_packet_fn callback, void *context) {
    const uint8_t *p = input;
    if (!r || (!p && size) || !callback) return false;
    for (size_t i = 0; i < size; ++i) {
        if (r->used >= sizeof(r->data)) return false;
        r->data[r->used++] = p[i];
        if (r->used < 2) continue;
        size_t remaining = 0, body = 1, multiplier = 1;
        bool complete = false;
        for (unsigned n = 0; n < 4; ++n) {
            if (body >= r->used) break;
            uint8_t digit = r->data[body++];
            remaining += (digit & 127U) * multiplier;
            if (!(digit & 128U)) { complete = true; break; }
            if (n == 3) return false;
            multiplier *= 128U;
        }
        if (!complete) continue;
        if (remaining > sizeof(r->data)-body) return false;
        if (r->used == remaining+body) {
            callback(r->data, r->used, body, context);
            r->used = 0;
        }
    }
    return true;
}
