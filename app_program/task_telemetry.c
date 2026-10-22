#include "robot_hardware.h"
#include "task_telemetry.h"
#if !ROBOT_OFFLINE_TEST
#include <stdint.h>
#include <string.h>
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include "mqtt_client.h"
#include "robot_state.h"
#include "robot_protocol.h"
#include "task_telemetry.h"
#if __has_include("mqtt_broker.h")
#include "mqtt_broker.h"
#else
#include "robot_mqtt.h" /* Existing local Wi-Fi settings may define broker IP. */
#endif
#ifndef MQTT_BROKER_IP
#error "Set MQTT_BROKER_IP in local Wi-Fi settings or config/mqtt_broker.h"
#endif
#include "buddy4_runtime.h"
#include "buddy4_codec.h"
#include "robot_shared.h"
extern int cyw43_tcpip_link_status(void *self, int itf);
extern uint8_t cyw43_state[];
static ID command_buffer;
/* Binary payloads retain embedded zero bytes. Network callback never waits on
 * application locks; task owns validation/application and mapping writes. */
static void on_mqtt_command(const char *topic, const void *payload, UW size) {
    RobotCommand decoded;
    if ((strcmp(topic,"robocar/cmd") == 0 || strcmp(topic,"robocar/config") == 0) &&
        robot_command_decode(payload,size,&decoded) && command_buffer > 0)
        (void)tk_snd_mbf(command_buffer,payload,size,TMO_POL);
}
static uint32_t ip_from_text(const char *text) {
    uint32_t address = 0;
    for (unsigned i=0; i<4; ++i) {
        unsigned octet = 0, digits = 0;
        while (*text >= '0' && *text <= '9') {
            octet = octet*10U + (unsigned)(*text++ - '0');
            if (++digits > 3 || octet > 255) return 0;
        }
        if (!digits || (i < 3 ? *text++ != '.' : *text != 0)) return 0;
        address = (address<<8U) | octet;
    }
    return address;
}
void telemetry_mqtt_task(INT stacd, void *exinf) {
    (void)stacd; (void)exinf;
    T_CMBF mbf = {0};
    mbf.bufsz = 128; mbf.maxmsz = 2;
    command_buffer = tk_cre_mbf(&mbf);
    if (command_buffer <= 0) { tm_printf((UB *)"[MQTT] Command queue failed\n"); return; }
    tk_dly_tsk(1000);
    mqtt_init(MQTT_BROKER_IP,MQTT_BROKER_PORT,"RoboCarPicoW");
    mqtt_set_callback(on_mqtt_command);
    UW boot_ms = (UW)(buddy4_time_us()/1000U);
    uint16_t sequence = 0;
    struct { unsigned char subscribed : 1; } history = {0};
    while (1) {
        uint8_t command[2]; INT size;
        while ((size=tk_rcv_mbf(command_buffer,command,TMO_POL)) > 0) {
            RobotCommand decoded;
            if (robot_command_decode(command,(size_t)size,&decoded)) {
                robot_state_lock(); robot_command_apply(&decoded,robot_state_get()); robot_state_unlock();
            }
        }
        RobotState local;
        robot_state_lock(); local = *robot_state_get(); robot_state_unlock();
        local.wifi_elapsed_sec = ((UW)(buddy4_time_us()/1000U)-boot_ms)/1000U;
        int link = cyw43_tcpip_link_status(cyw43_state,0);
        local.wifi_connected = link == 3;
        local.ip_addr = 0;
        if (link == 3) {
            local.wifi_phase = WIFI_PHASE_CONNECTED;
            char ip[16]; wifi_get_ip_str(ip); local.ip_addr = ip_from_text(ip);
        } else if (link == 2) local.wifi_phase = WIFI_PHASE_WAIT_DHCP;
        else if (link == 1) local.wifi_phase = WIFI_PHASE_JOINING;
        else if (link == -2) local.wifi_phase = WIFI_PHASE_NO_SSID;
        else if (link == -3) local.wifi_phase = WIFI_PHASE_BAD_AUTH;
        else local.wifi_phase = link < 0 ? WIFI_PHASE_FAILED : WIFI_PHASE_SCANNING;
        (void)robot_shared_update_fault(FAULT_WIFI_LOSS,!local.wifi_connected);
        if (local.wifi_connected) {
            MqttStatus status = mqtt_get_status();
            local.mqtt_connected = status == MQTT_ST_CONNECTED;
            if (!local.mqtt_connected) { history.subscribed = false; mqtt_connect(); }
            else {
                if (!history.subscribed) history.subscribed = mqtt_subscribe("robocar/cmd") >= E_OK;
                buddy4_snapshot_t imu;
                uint8_t faults = 0, imu_payload[BUDDY4_WIRE_SIZE];
                uint64_t now = buddy4_time_us();
                if (robot_shared_read_imu(now,&imu,&faults) &&
                    buddy4_encode(&imu,faults,now,imu_payload,sizeof(imu_payload)))
                    (void)mqtt_publish_binary("robocar/imu",imu_payload,sizeof(imu_payload));
                uint8_t vehicle[ROBOT_TELEMETRY_BYTES];
                if (robot_telemetry_encode(&local,faults,sequence++,vehicle))
                    (void)mqtt_publish_binary("robocar/telemetry",vehicle,sizeof(vehicle));
            }
        } else { local.mqtt_connected = 0; history.subscribed = false; }
        robot_state_lock();
        RobotState *shared = robot_state_get();
        shared->wifi_connected = local.wifi_connected; shared->mqtt_connected = local.mqtt_connected;
        shared->wifi_phase = local.wifi_phase; shared->wifi_elapsed_sec = local.wifi_elapsed_sec;
        shared->ip_addr = local.ip_addr;
        robot_state_unlock();
        tk_dly_tsk(300);
    }
}
#endif /* !ROBOT_OFFLINE_TEST */
