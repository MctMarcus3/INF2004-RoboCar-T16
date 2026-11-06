/* The pinned CYW43 owner task is the only execution context allowed to call
 * lwIP, DNS or MQTT. Task/USB communication goes through buddy1_kernel.c. */
#if BUDDY1
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "lwip/apps/mqtt.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
#include "lwip/sys.h"
#include "buddy1.h"
#include "robot_diagnostics_wire.h"
#include "robot_time.h"
extern uint64_t time_us_64(void);
extern uint32_t lwip_utk_rand(void);
extern void robot_heartbeat_encode(uint32_t, uint16_t, uint32_t, bool, uint8_t *);

static RuntimeProfile profile;
static uint32_t dns_generation, generation, retry_at, connect_at, next_telemetry, next_heartbeat,
    request_generation;
static uint16_t sequence, heartbeat_sequence;
static uint32_t next_diagnostics;
static mqtt_client_t *client;
static char session_name[24];
static uint8_t will_message[BUDDY1_HEARTBEAT_BYTES];
static uint8_t command_buffer[BUDDY1_MAX_COMMAND_BYTES];
static struct
{
    unsigned int configured : 1;
    unsigned int resolving : 1;
    unsigned int connecting : 1;
    unsigned int connected : 1;
    unsigned int subscribed : 1;
    unsigned int heartbeat_retrying : 1;
    unsigned int telemetry_retrying : 1;
    unsigned int command_used : BUDDY1_COMMAND_LENGTH_BITS;
    unsigned int command_expected : BUDDY1_COMMAND_LENGTH_BITS;
} state;
static Buddy1Link link_snapshot;

static uint32_t boot_session(void)
{
    uint32_t value = lwip_utk_rand() ^ (uint32_t)time_us_64();
#if defined(__arm__)
    /* ROSC's asynchronous random bit prevents a deterministic boot schedule
     * from reusing a telemetry session. This is a liveness nonce, not a key. */
    volatile const uint32_t *random_bit = (volatile const uint32_t *)UINT32_C(0x4006001c);
    for (unsigned sample = 0; sample < 64U; ++sample)
    {
        value = (value << 1U) | (value >> 31U);
        value ^= *random_bit & 1U;
        for (unsigned delay = 0; delay < 32U; ++delay)
        {
            __asm__ volatile("nop");
        }
    }
#endif
    return value ? value : 1U;
}

void buddy1_network_link(bool wifi, uint32_t ip, unsigned phase)
{
    link_snapshot.wifi_connected = wifi;
    link_snapshot.ip_addr = ip;
    link_snapshot.wifi_phase = phase & 7U;
}
int buddy1_connected(void)
{
    Buddy1Link copy;
    return buddy1_link_read(&copy) && copy.mqtt_connected;
}

static uint32_t get_bits(const uint8_t *p, unsigned offset, unsigned bits)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < bits; ++i)
    {
        value |= ((uint32_t)(p[(offset + i) / 8U] >> ((offset + i) % 8U)) & 1U) << i;
    }
    return value;
}
static void set_bits(uint8_t *p, unsigned offset, unsigned bits, uint32_t value)
{
    for (unsigned i = 0; i < bits; ++i)
    {
        unsigned at = offset + i;
        uint8_t mask = (uint8_t)(1U << (at % 8U));
        p[at / 8U] = (uint8_t)((p[at / 8U] & ~mask) | ((value & (UINT32_C(1) << i)) ? mask : 0));
    }
}
static void incoming_publish(void *arg, const char *topic, uint32_t length)
{
    (void)arg;
    state.command_used = 0;
    state.command_expected =
        !strcmp(topic, profile.command) &&
                (length == 1U || length == 2U ||
                 (ROBOT_MQTT_MANUAL_TEST && length == BUDDY1_MAX_COMMAND_BYTES))
            ? (unsigned)length
            : 0U;
}
static void incoming_data(void *arg, const uint8_t *data, uint16_t length, uint8_t flags)
{
    (void)arg;
    if (!state.command_expected || state.command_used + length > state.command_expected)
    {
        state.command_expected = 0;
        return;
    }
    memcpy(command_buffer + state.command_used, data, length);
    state.command_used += length;
    if ((flags & MQTT_DATA_FLAG_LAST) && state.command_used == state.command_expected)
    {
        (void)buddy1_command_queue(command_buffer, state.command_expected);
        state.command_expected = 0;
    }
}
static void subscription_done(void *arg, err_t error)
{
    (void)arg;
    state.subscribed = error == ERR_OK;
    if (error != ERR_OK)
    {
        mqtt_disconnect(client);
        state.connected = 0;
        retry_at = sys_now() + 2000U;
    }
}
static void connection_changed(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
    (void)arg;
    state.connecting = 0;
    state.connected = status == MQTT_CONNECT_ACCEPTED;
    state.subscribed = 0;
    state.heartbeat_retrying = 0;
    state.telemetry_retrying = 0;
    retry_at = sys_now() + 2000U;
    if (state.connected)
    {
        mqtt_set_inpub_callback(c, incoming_publish, incoming_data, NULL);
        if (mqtt_subscribe(c, profile.command, 0, subscription_done, NULL) != ERR_OK)
        {
            mqtt_disconnect(c);
            state.connected = 0;
        }
        next_heartbeat = next_telemetry = sys_now();
    }
}
static void connect_ip(const ip_addr_t *address)
{
    struct mqtt_connect_client_info_t info = {0};
    info.client_id = session_name;
    info.client_user = profile.user[0] ? profile.user : NULL;
    info.client_pass = profile.user[0] ? profile.password : NULL;
    info.keep_alive = 15;
    info.will_topic = profile.heartbeat;
    /* lwIP 2.2.1 has will_msg_len, so embedded zero bytes remain intact. */
    info.will_msg = (const char *)will_message;
    info.will_msg_len = sizeof(will_message);
    info.will_qos = 1;
    info.will_retain = 0;
    if (mqtt_client_connect(client, address, profile.port, connection_changed, NULL, &info) ==
        ERR_OK)
    {
        state.connecting = 1;
        connect_at = sys_now();
    }
    else
    {
        retry_at = sys_now() + 2000U;
    }
}
static void resolved(const char *name, const ip_addr_t *address, void *arg)
{
    (void)name;
    if ((uintptr_t)arg != dns_generation)
    {
        return;
    }
    state.resolving = 0;
    if (address)
    {
        connect_ip(address);
    }
    else
    {
        retry_at = sys_now() + 2000U;
    }
}
static void reconfigure(uint32_t now)
{
    RuntimeProfile candidate;
    uint32_t next_generation;
    if (buddy1_profile_generation() == generation ||
        !buddy1_profile_read(&candidate, &next_generation))
    {
        return;
    }
    if (client)
    {
        mqtt_disconnect(client);
    }
    state.resolving = state.connecting = state.connected = state.subscribed =
        state.heartbeat_retrying = state.telemetry_retrying = 0;
    profile = candidate;
    memset(&candidate, 0, sizeof(candidate));
    generation = next_generation;
    dns_generation++;
    state.configured = 1;
    retry_at = now;
}
void buddy1_network_poll(void)
{
    uint32_t now = sys_now();
    reconfigure(now);
    link_snapshot.configured = state.configured;
    if (!state.configured)
    {
        buddy1_link_publish(&link_snapshot);
        return;
    }
    if (!client)
    {
        client = mqtt_client_new();
        if (!client)
        {
            buddy1_link_publish(&link_snapshot);
            return;
        }
        uint32_t session = boot_session();
        buddy1_set_session(session);
        snprintf(session_name, sizeof(session_name), "csc16-%08lx", (unsigned long)session);
        robot_heartbeat_encode(session, 0, 0, false, will_message);
    }
    if (!link_snapshot.wifi_connected)
    {
        if (state.connected || state.connecting)
        {
            mqtt_disconnect(client);
        }
        state.connected = state.connecting = state.subscribed = 0;
        if (state.resolving)
        {
            state.resolving = 0;
            dns_generation++;
        }
        link_snapshot.mqtt_connected = 0;
        buddy1_link_publish(&link_snapshot);
        return;
    }
    if ((state.connecting || state.resolving) && now - connect_at >= 5000U)
    {
        mqtt_disconnect(client);
        state.connecting = state.resolving = state.connected = 0;
        /* Invalidate pending DNS responses without changing the profile's
         * committed generation: a new request is not started until backoff. */
        dns_generation++;
        retry_at = now + 2000U;
    }
    if (!state.connected && !state.connecting && !state.resolving && (int32_t)(now - retry_at) >= 0)
    {
        ip_addr_t address;
        state.resolving = 1;
        connect_at = now;
        err_t result =
            dns_gethostbyname(profile.host, &address, resolved, (void *)(uintptr_t)dns_generation);
        if (result == ERR_OK)
        {
            state.resolving = 0;
            connect_ip(&address);
        }
        else if (result != ERR_INPROGRESS)
        {
            state.resolving = 0;
            retry_at = now + 2000U;
        }
    }
    if (state.connected && !mqtt_client_is_connected(client))
    {
        state.connected = state.subscribed = 0;
        retry_at = now + 2000U;
    }
    if (state.connected && state.subscribed)
    {
        if ((int32_t)(now - next_heartbeat) >= 0)
        {
            uint8_t heartbeat[BUDDY1_HEARTBEAT_BYTES];
            robot_heartbeat_encode(buddy1_session_id(), heartbeat_sequence, now, true, heartbeat);
            if (mqtt_publish(client, profile.heartbeat, heartbeat, sizeof(heartbeat), 0, 0, NULL,
                             NULL) == ERR_OK)
            {
                heartbeat_sequence++;
                state.heartbeat_retrying = 0;
                next_heartbeat = now + 1000U;
            }
            else
            {
                /* A full lwIP output ring must not silently lose a complete
                 * one-second liveness period. Retry at a bounded cadence and
                 * leave room for this small packet ahead of bulk diagnostics. */
                state.heartbeat_retrying = 1;
                next_heartbeat = now + 50U;
            }
        }
        uint32_t request = buddy1_status_generation();
        if (!state.heartbeat_retrying &&
            ((int32_t)(now - next_telemetry) >= 0 ||
             (!state.telemetry_retrying && request != request_generation)))
        {
            uint8_t payload[BUDDY1_SNAPSHOT_BYTES];
            state.telemetry_retrying = 0;
            /* The owner may be preempted while reading the bridge. A producer
             * can then publish after poll-start; validate using the later clock. */
            if (buddy1_snapshot_read(payload) &&
                robot_sample_age_ms(sys_now(), get_bits(payload, 51U, 32U)) <= 1000U)
            {
                /* Sequence advances per MQTT publication, not per 20 ms sensor
                 * snapshot; otherwise the GUI would report fictional losses. */
                set_bits(payload, 35U, 16U, sequence);
                set_bits(payload, 83U, 14U, buddy1_period_ms() - 100U);
                if (mqtt_publish(client, profile.telemetry, payload, sizeof(payload), 0, 0, NULL,
                                 NULL) == ERR_OK)
                {
                    sequence++;
                    request_generation = request;
                }
                else
                {
                    /* Small debug records can fit when the larger full frame
                     * cannot. Do not let them starve control feedback/ACKs. */
                    state.telemetry_retrying = 1;
                }
            }
            next_telemetry = now + (state.telemetry_retrying ? 50U : buddy1_period_ms());
        }
        if (!state.heartbeat_retrying && !state.telemetry_retrying &&
            (int32_t)(now - next_diagnostics) >= 0)
        {
            /* Debug traffic has a separate sequence and never replaces a live
             * full snapshot/heartbeat. Bound work and bandwidth per radio release. */
            for (unsigned budget = 0; budget < 2U; ++budget)
            {
                uint8_t debug[ROBOT_DIAGNOSTIC_BYTES];
                size_t bytes = robot_diagnostics_take(debug, now);
                if (!bytes)
                {
                    break;
                }
                if (mqtt_publish(client, profile.telemetry, debug, (u16_t)bytes, 0, 0, NULL,
                                 NULL) != ERR_OK)
                {
                    robot_diagnostics_publish_failed();
                }
            }
            next_diagnostics = now + 50U;
        }
    }
    link_snapshot.mqtt_connected = state.connected && state.subscribed;
    buddy1_link_publish(&link_snapshot);
}
#endif
