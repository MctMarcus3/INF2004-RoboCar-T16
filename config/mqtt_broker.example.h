#ifndef MQTT_BROKER_CONFIG_H
#define MQTT_BROKER_CONFIG_H
/* Copy to config/mqtt_broker.h. Use your broker PC LAN address, not 127.0.0.1. */
#define ROBOT_MQTT_BROKER_SET 0
#if !ROBOT_MQTT_BROKER_SET
#error "Set MQTT broker address in config/mqtt_broker.h and ROBOT_MQTT_BROKER_SET=1"
#endif
#define MQTT_BROKER_IP "192.168.1.100"
#define MQTT_BROKER_PORT 1883
#endif
