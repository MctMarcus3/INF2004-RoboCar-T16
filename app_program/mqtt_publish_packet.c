#include "mqtt_publish_packet.h"
#include <string.h>
size_t mqtt_build_publish(uint8_t *out, size_t cap, const char *topic,
                          const void *payload, size_t length)
{
    size_t topic_len = 0, remaining, n, header = 1, i;
    uint8_t encoded[4];
    if (out == NULL || topic == NULL || (payload == NULL && length != 0)) return 0;
    while (topic[topic_len] != '\0') {
        if (topic_len >= 65535U) return 0;
        if (topic[topic_len] == '+' || topic[topic_len] == '#') return 0;
        topic_len++;
    }
    if (topic_len == 0 || length > 268435455U - 2U - topic_len) return 0;
    remaining = 2U + topic_len + length;
    n = remaining;
    i = 0;
    do {
        unsigned digit = (unsigned)(n % 128U);
        n /= 128U;
        encoded[i++] = (uint8_t)(digit | (n != 0 ? 128U : 0U));
    } while (n != 0);
    header += i;
    if (header > cap || remaining > cap - header) return 0;
    out[0] = 0x30U;
    memcpy(out + 1, encoded, i);
    out[header] = (uint8_t)(topic_len >> 8U);
    out[header + 1] = (uint8_t)topic_len;
    memcpy(out + header + 2U, topic, topic_len);
    if (length != 0) memcpy(out + header + 2U + topic_len, payload, length);
    return header + remaining;
}
