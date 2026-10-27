/* Host state-machine test against lwIP's real public API declarations.
 * Transport callbacks are simulated; this is not Pico/broker hardware evidence. */
#include "lwip/apps/mqtt.h"
#include "lwip/dns.h"
#include "lwip/sys.h"
#include "buddy1.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
struct mqtt_client_s
{
    unsigned connected;
};
static struct mqtt_client_s instance;
static RuntimeProfile current;
static uint32_t profile_gen = 1, clock_ms = 60000, session, requests;
static uint16_t period = 200;
static Buddy1Link latest;
static mqtt_connection_cb_t connection_cb;
static mqtt_incoming_publish_cb_t incoming_publish_cb;
static mqtt_incoming_data_cb_t incoming_data_cb;
static dns_found_callback dns_cb;
static void *dns_arg;
static unsigned connects, disconnects, publishes, telemetry_count, heartbeat_count, queued;
static unsigned dns_pending;
static uint8_t snapshot[BUDDY1_SNAPSHOT_BYTES];
static uint8_t last_payload[BUDDY1_SNAPSHOT_BYTES];
static void set(uint8_t *out, unsigned offset, unsigned bits, uint32_t value)
{
    for (unsigned i = 0; i < bits; ++i)
    {
        unsigned at = offset + i;
        uint8_t mask = (uint8_t)(1U << (at % 8U));
        out[at / 8U] =
            (uint8_t)((out[at / 8U] & ~mask) | ((value & (UINT32_C(1) << i)) ? mask : 0));
    }
}
static uint32_t get(const uint8_t *in, unsigned offset, unsigned bits)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < bits; ++i)
    {
        value |= ((uint32_t)(in[(offset + i) / 8U] >> ((offset + i) % 8U)) & 1U) << i;
    }
    return value;
}
u32_t sys_now(void)
{
    return clock_ms;
}
uint64_t time_us_64(void)
{
    return (uint64_t)clock_ms * 1000U;
}
uint32_t lwip_utk_rand(void)
{
    return 1234567;
}
uint32_t buddy1_profile_generation(void)
{
    return profile_gen;
}
bool buddy1_profile_read(RuntimeProfile *out, uint32_t *generation)
{
    *out = current;
    *generation = profile_gen;
    return true;
}
void buddy1_link_publish(const Buddy1Link *link)
{
    latest = *link;
}
bool buddy1_link_read(Buddy1Link *out)
{
    *out = latest;
    return true;
}
uint32_t buddy1_session_id(void)
{
    return session;
}
void buddy1_set_session(uint32_t value)
{
    session = value;
}
uint16_t buddy1_period_ms(void)
{
    return period;
}
uint32_t buddy1_status_generation(void)
{
    return requests;
}
bool buddy1_snapshot_read(uint8_t out[BUDDY1_SNAPSHOT_BYTES])
{
    memcpy(out, snapshot, sizeof(snapshot));
    return true;
}
bool buddy1_command_queue(const uint8_t *payload, size_t size)
{
    assert(size > 0 && size <= BUDDY1_MAX_COMMAND_BYTES);
    queued++;
    assert(payload[0] == 0 || (size == 11 && payload[0] == 3));
    return true;
}
void robot_heartbeat_encode(uint32_t id, uint16_t sequence, uint32_t now, bool online, uint8_t *out)
{
    memset(out, 0, BUDDY1_HEARTBEAT_BYTES);
    out[0] = (uint8_t)(online ? 0x0a : 0x02);
    set(out, 3, 1, online);
    set(out, 4, 32, id);
    set(out, 36, 16, sequence);
    set(out, 52, 32, now);
}
mqtt_client_t *mqtt_client_new(void)
{
    return &instance;
}
void mqtt_disconnect(mqtt_client_t *client)
{
    assert(client == &instance);
    instance.connected = 0;
    disconnects++;
}
u8_t mqtt_client_is_connected(mqtt_client_t *client)
{
    assert(client == &instance);
    return (u8_t)instance.connected;
}
err_t mqtt_client_connect(mqtt_client_t *client, const ip_addr_t *address, u16_t port,
                          mqtt_connection_cb_t callback, void *arg,
                          const struct mqtt_connect_client_info_t *info)
{
    (void)address;
    (void)arg;
    assert(client == &instance && port == 1883);
    assert(info->keep_alive == 15 && info->will_msg_len == 11 && info->will_qos == 1 &&
           !info->will_retain);
    assert((info->will_msg[0] & 15) == 2);
    assert(info->client_user && !strcmp(info->client_user, "test"));
    connection_cb = callback;
    connects++;
    return ERR_OK;
}
void mqtt_set_inpub_callback(mqtt_client_t *client, mqtt_incoming_publish_cb_t publish,
                             mqtt_incoming_data_cb_t data, void *arg)
{
    (void)arg;
    assert(client == &instance);
    incoming_publish_cb = publish;
    incoming_data_cb = data;
}
err_t mqtt_sub_unsub(mqtt_client_t *client, const char *topic, u8_t qos, mqtt_request_cb_t cb,
                     void *arg, u8_t sub)
{
    assert(client == &instance && qos == 0 && sub == 1 && !strcmp(topic, current.command));
    cb(arg, ERR_OK);
    return ERR_OK;
}
err_t mqtt_publish(mqtt_client_t *client, const char *topic, const void *payload, u16_t size,
                   u8_t qos, u8_t retain, mqtt_request_cb_t cb, void *arg)
{
    (void)cb;
    (void)arg;
    assert(client == &instance && qos == 0 && retain == 0);
    publishes++;
    if (!strcmp(topic, current.heartbeat))
    {
        assert(size == 11);
        heartbeat_count++;
    }
    else
    {
        assert(!strcmp(topic, current.telemetry) && size == BUDDY1_SNAPSHOT_BYTES);
        memcpy(last_payload, payload, size);
        telemetry_count++;
    }
    return ERR_OK;
}
err_t dns_gethostbyname(const char *host, ip_addr_t *address, dns_found_callback cb, void *arg)
{
    assert(!strcmp(host, current.host));
    if (dns_pending)
    {
        dns_cb = cb;
        dns_arg = arg;
        return ERR_INPROGRESS;
    }
    ip_addr_set_ip4_u32(address, 0x0101a8c0);
    return ERR_OK;
}
static void accept(void)
{
    instance.connected = 1;
    connection_cb(&instance, NULL, MQTT_CONNECT_ACCEPTED);
}
int main(void)
{
    strcpy(current.ssid, "test-network");
    strcpy(current.wifi_password, "test-password");
    current.auth = 1;
    strcpy(current.host, "192.168.1.1");
    strcpy(current.user, "test");
    strcpy(current.password, "test-pass");
    strcpy(current.telemetry, "robot/telemetry");
    strcpy(current.heartbeat, "robot/heartbeat");
    strcpy(current.command, "robot/command");
    current.port = 1883;
    set(snapshot, 0, 2, 2);
    set(snapshot, 51, 32, clock_ms);
    buddy1_network_link(false, 0, 1);
    buddy1_network_poll();
    assert(session && !latest.mqtt_connected && !connects);
    buddy1_network_link(true, 0xc0a80102, 3);
    buddy1_network_poll();
    assert(connects == 1);
    accept();
    buddy1_network_poll();
    assert(latest.mqtt_connected && latest.wifi_connected && telemetry_count == 1 &&
           heartbeat_count == 1);
    assert(get(last_payload, 35, 16) == 0 && get(last_payload, 83, 14) == 100);
    clock_ms += 10;
    period = 10000;
    requests++;
    buddy1_network_poll();
    assert(telemetry_count == 2 && get(last_payload, 35, 16) == 1 &&
           get(last_payload, 83, 14) == 9900);
    incoming_publish_cb(NULL, current.command, 2);
    uint8_t zero[2] = {0, 0};
    incoming_data_cb(NULL, zero, 1, 0);
    assert(!queued);
    incoming_data_cb(NULL, zero + 1, 1, MQTT_DATA_FLAG_LAST);
    assert(queued == 1);
    incoming_publish_cb(NULL, current.command, 3);
    incoming_data_cb(NULL, zero, 2, MQTT_DATA_FLAG_LAST);
    assert(queued == 1);
    unsigned previous = telemetry_count;
#if ROBOT_MQTT_MANUAL_TEST
    uint8_t drive[11] = {3};
    incoming_publish_cb(NULL, current.command, sizeof(drive));
    incoming_data_cb(NULL, drive, 4, 0);
    assert(queued == 1);
    incoming_data_cb(NULL, drive + 4, 7, MQTT_DATA_FLAG_LAST);
    assert(queued == 2);
#endif
    clock_ms += 2000;
    requests++;
    buddy1_network_poll();
    assert(telemetry_count == previous);
    buddy1_network_link(false, 0, 0);
    buddy1_network_poll();
    assert(!latest.mqtt_connected && disconnects);
    /* Old profile DNS completion cannot connect the new broker profile. */
    dns_pending = 1;
    clock_ms += 3000;
    buddy1_network_link(true, 0xc0a80102, 3);
    buddy1_network_poll();
    assert(dns_cb);
    dns_found_callback old_cb = dns_cb;
    void *old_arg = dns_arg;
    profile_gen++;
    strcpy(current.host, "192.168.1.2");
    buddy1_network_poll();
    unsigned before = connects;
    ip_addr_t address;
    ip_addr_set_ip4_u32(&address, 0x0101a8c0);
    old_cb("192.168.1.1", &address, old_arg);
    assert(connects == before);
    dns_cb(current.host, &address, dns_arg);
    assert(connects == before + 1);
    accept();
    buddy1_network_poll();
    assert(latest.mqtt_connected);
    /* A stalled connection observes timeout and a real backoff. */
    instance.connected = 0;
    connection_cb(&instance, NULL, MQTT_CONNECT_DISCONNECTED);
    clock_ms += 2000;
    dns_pending = 0;
    buddy1_network_poll();
    unsigned attempt = connects;
    clock_ms += 5000;
    buddy1_network_poll();
    assert(connects == attempt);
    clock_ms += 1000;
    buddy1_network_poll();
    assert(connects == attempt);
    clock_ms += 1000;
    buddy1_network_poll();
    assert(connects == attempt + 1);
    puts("Buddy1 network: owner callbacks, binary LWT/telemetry, bounded commands, stale "
         "snapshots, profile switch, DNS generation, timeout/backoff passed (mock transport).");
}
