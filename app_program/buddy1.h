#ifndef BUDDY1_H
#define BUDDY1_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "runtime_profile.h"
#define BUDDY1_SNAPSHOT_BYTES 128U
#define BUDDY1_HEARTBEAT_BYTES 11U
#ifndef ROBOT_MQTT_MANUAL_TEST
#define ROBOT_MQTT_MANUAL_TEST 0
#endif
#define BUDDY1_MAX_COMMAND_BYTES (ROBOT_MQTT_MANUAL_TEST ? 11U : 2U)
#define BUDDY1_COMMAND_LENGTH_BITS (ROBOT_MQTT_MANUAL_TEST ? 4 : 2)
/* Kernel bridge: USB produces bytes, telemetry task prepares snapshots and
 * configuration, and the pinned radio task alone owns all lwIP operations. */
typedef struct
{
    uint32_t ip_addr;
    unsigned int wifi_connected : 1;
    unsigned int mqtt_connected : 1;
    unsigned int configured : 1;
    unsigned int wifi_phase : 3;
} Buddy1Link;
bool buddy1_init(void);
void buddy1_usb_byte(unsigned char byte);
void buddy1_console_poll(void);
void buddy1_network_poll(void);
void buddy1_network_link(bool wifi, uint32_t ip, unsigned phase);
int buddy1_connected(void);
uint32_t buddy1_profile_generation(void);
bool buddy1_profile_read(RuntimeProfile *out, uint32_t *generation);
bool buddy1_profile_export(RuntimeProfile *out);
bool buddy1_profile_load(const RuntimeProfile *profile);
void buddy1_link_publish(const Buddy1Link *link);
bool buddy1_link_read(Buddy1Link *out);
void buddy1_snapshot_publish(const uint8_t payload[BUDDY1_SNAPSHOT_BYTES]);
bool buddy1_snapshot_read(uint8_t out[BUDDY1_SNAPSHOT_BYTES]);
bool buddy1_command_queue(const uint8_t *payload, size_t size);
int buddy1_command_receive(uint8_t out[BUDDY1_MAX_COMMAND_BYTES]);
uint32_t buddy1_session_id(void);
void buddy1_set_session(uint32_t session);
uint16_t buddy1_period_ms(void);
void buddy1_set_period_ms(uint16_t period);
void buddy1_request_status(void);
uint32_t buddy1_status_generation(void);
#endif
