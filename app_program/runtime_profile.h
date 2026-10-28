#ifndef ROBOT_RUNTIME_PROFILE_H
#define ROBOT_RUNTIME_PROFILE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define ROBOT_PROFILE_LINE_MAX 1152U
/* Fixed UTF-8/ASCII network identifiers, never MQTT telemetry. All unused bytes
 * are zeroed before persistence; no credentials are printed or compiled in. */
typedef struct
{
    char ssid[33];
    char wifi_password[64];
    char host[128];
    char user[64];
    char password[64];
    char telemetry[48];
    char heartbeat[48];
    char command[48];
    uint16_t port;
    unsigned int auth : 1; /* 0 open; 1 WPA2 personal */
} RuntimeProfile;
bool runtime_profile_validate(const RuntimeProfile *profile);
/* Exact ROBOCFG1 line; no CR/LF. The destination is unchanged on failure. */
bool runtime_profile_decode(const char *line, size_t length, RuntimeProfile *out);
#endif
