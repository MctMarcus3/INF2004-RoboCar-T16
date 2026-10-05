#ifndef ROBOT_MQTT_H_
#define ROBOT_MQTT_H_

#ifdef __cplusplus
extern "C" {
#endif

void robot_mqtt_init(const char *broker_ip, unsigned short broker_port, const char *client_id);
int  robot_mqtt_is_connected(void);
int  robot_mqtt_publish(const char *topic, const char *payload);
int  robot_mqtt_get_cmd(char *out_buf, int max_len);
void robot_mqtt_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_MQTT_H_ */
