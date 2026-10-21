#ifndef MQTT_PUBLISH_PACKET_H
#define MQTT_PUBLISH_PACKET_H
#include <stddef.h>
#include <stdint.h>
/* MQTT 3.1.1 QoS0 publish, explicit payload length, bounded buffer.
 * Returns 0 if invalid or too large. Does not use C-string payload lengths. */
size_t mqtt_build_publish(uint8_t *out, size_t cap, const char *topic,
                          const void *payload, size_t length);
#endif
