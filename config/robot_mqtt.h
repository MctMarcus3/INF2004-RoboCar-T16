#ifndef CONFIG_ROBOT_MQTT_H_
#define CONFIG_ROBOT_MQTT_H_

/* Source MQTT_BROKER_IP and Wi-Fi credentials */
#include "wifi_credentials.h"

#ifndef MQTT_BROKER_PORT
#define MQTT_BROKER_PORT 1883
#endif

#ifndef MQTT_CLIENT_ID
#define MQTT_CLIENT_ID "robocar_01"
#endif

/* Dashboard topics */
#ifndef MQTT_TOPIC_TELEMETRY
#define MQTT_TOPIC_TELEMETRY "robocar/telemetry"
#endif

#ifndef MQTT_TOPIC_CMD
#define MQTT_TOPIC_CMD "robocar/cmd"
#endif

#endif /* CONFIG_ROBOT_MQTT_H_ */
