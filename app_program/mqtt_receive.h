#ifndef MQTT_RECEIVE_H
#define MQTT_RECEIVE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
/* This application accepts <=47-byte topics and <=2-byte command payloads. */
typedef struct { uint8_t data[64]; unsigned int used : 7; } MqttReceiver;
typedef void (*mqtt_packet_fn)(const uint8_t *packet, size_t size, size_t body, void *context);
void mqtt_receive_reset(MqttReceiver *receiver);
bool mqtt_receive_feed(MqttReceiver *receiver, const void *data, size_t size,
                       mqtt_packet_fn callback, void *context);
#endif
