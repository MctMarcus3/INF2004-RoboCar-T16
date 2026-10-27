#include "robot_hardware.h"
#include "mqtt_client.h"
#if !ROBOT_OFFLINE_TEST && !BUDDY1
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include "lwip_raw.h"
#include "mqtt_client.h"
#include "mqtt_publish_packet.h"
#include "mqtt_receive.h"
#include <stdatomic.h>

#define RP_TIMER_RAWL 0x40054028

static inline UW get_time_ms(void)
{
    return in_w(RP_TIMER_RAWL) / 1000;
}

static void mem_copy(void *dest, const void *src, UW n)
{
    UB *d = (UB *)dest;
    const UB *s = (const UB *)src;
    while (n--)
    {
        *d++ = *s++;
    }
}

static UW str_length(const char *s)
{
    UW len = 0;
    while (*s++)
    {
        len++;
    }
    return len;
}

static void parse_ipv4(const char *str, ip_addr_t *ip)
{
    UB *b = (UB *)&ip->addr;
    UW val = 0;
    int idx = 0;
    while (*str)
    {
        if (*str >= '0' && *str <= '9')
        {
            val = val * 10 + (*str - '0');
        }
        else if (*str == '.')
        {
            if (idx < 4)
            {
                b[idx++] = (UB)val;
            }
            val = 0;
        }
        str++;
    }
    if (idx < 4)
    {
        b[idx] = (UB)val;
    }
}

BOOL wifi_is_connected(void)
{
    return (netif_default != NULL && netif_default->ip_addr.addr != 0);
}

void wifi_get_ip_str(char *buf)
{
    if (!wifi_is_connected())
    {
        buf[0] = 'N';
        buf[1] = 'O';
        buf[2] = ' ';
        buf[3] = 'I';
        buf[4] = 'P';
        buf[5] = '\0';
        return;
    }
    UB *ip = (UB *)&netif_default->ip_addr.addr;
    tm_sprintf((UB *)buf, (UB *)"%d.%d.%d.%d", (INT)ip[0], (INT)ip[1], (INT)ip[2], (INT)ip[3]);
}

static struct tcp_pcb *mqtt_pcb = NULL;
static ip_addr_t broker_ip_addr;
static UH broker_port_num = 1883;
static char client_id_str[24];
static mqtt_msg_cb_t on_message_cb = NULL;
/* Atomic byte container, status uses bits 1:0 only. */
static atomic_uchar current_status = MQTT_ST_DISCONNECTED;
static MqttReceiver receiver;
static UW connect_start_ms = 0;

MqttStatus mqtt_get_status(void)
{
    return (MqttStatus)(atomic_load(&current_status) & 3U);
}

static void write_mqtt_string(UB *buf, INT *idx, const char *str)
{
    UW len = str_length(str);
    buf[(*idx)++] = (len >> 8) & 0xFF;
    buf[(*idx)++] = len & 0xFF;
    mem_copy(&buf[*idx], str, len);
    *idx += len;
}

static void mqtt_packet(const uint8_t *packet, size_t size, size_t body, void *context)
{
    (void)context;
    unsigned kind = packet[0] & 0xf0U;
    if (kind == 0x20U)
    {
        if (size - body == 2 && packet[body + 1] == 0)
        {
            current_status = MQTT_ST_CONNECTED;
            mqtt_subscribe("robocar/cmd");
            mqtt_subscribe("robocar/config");
        }
    }
    else if (kind == 0x30U && !(packet[0] & 6U) && size - body >= 2)
    {
        size_t tlen = ((size_t)packet[body] << 8U) | packet[body + 1];
        body += 2;
        if (!tlen || tlen >= 48 || tlen > size - body)
        {
            return;
        }
        char topic[48];
        mem_copy(topic, packet + body, (UW)tlen);
        topic[tlen] = 0;
        body += tlen;
        if (on_message_cb)
        {
            on_message_cb(topic, packet + body, (UW)(size - body));
        }
    }
}
static err_t mqtt_tcp_recv_cb(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    (void)arg;
    (void)err;
    if (!p)
    {
        current_status = MQTT_ST_DISCONNECTED;
        tcp_close(tpcb);
        mqtt_pcb = NULL;
        mqtt_receive_reset(&receiver);
        return ERR_OK;
    }
    bool valid = true;
    for (struct pbuf *part = p; part; part = part->next)
    {
        if (!mqtt_receive_feed(&receiver, part->payload, part->len, mqtt_packet, NULL))
        {
            valid = false;
            break;
        }
    }
    tcp_recved(tpcb, p->tot_len);
    pbuf_free(p);
    if (!valid)
    {
        mqtt_receive_reset(&receiver);
        current_status = MQTT_ST_DISCONNECTED;
        mqtt_pcb = NULL;
        tcp_abort(tpcb);
        return (err_t)-13; /* lwIP ERR_ABRT after tcp_abort inside callback */
    }
    return ERR_OK;
}

static err_t mqtt_tcp_connect_cb(void *arg, struct tcp_pcb *tpcb, err_t err)
{
    if (err != ERR_OK)
    {
        current_status = MQTT_ST_DISCONNECTED;
        return err;
    }

    /* Send MQTT CONNECT Packet */
    UB pkt[64];
    INT vidx = 2;
    UB var_hdr[10] = {0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0x02, 0x00, 0x3C};
    mem_copy(&pkt[vidx], var_hdr, 10);
    vidx += 10;
    write_mqtt_string(pkt, &vidx, client_id_str);

    pkt[0] = 0x10;
    pkt[1] = vidx - 2;

    tcp_write(tpcb, pkt, vidx, TCP_WRITE_FLAG_COPY);
    tcp_output(tpcb);
    return ERR_OK;
}

static void mqtt_tcp_err_cb(void *arg, err_t err)
{
    current_status = MQTT_ST_DISCONNECTED;
    mqtt_pcb = NULL;
}

ER mqtt_init(const char *broker_ip, UH broker_port, const char *client_id)
{
    parse_ipv4(broker_ip, &broker_ip_addr);
    broker_port_num = broker_port;
    UW len = str_length(client_id);
    if (len > 23)
    {
        len = 23;
    }
    mem_copy(client_id_str, client_id, len);
    client_id_str[len] = '\0';
    return E_OK;
}

void mqtt_set_callback(mqtt_msg_cb_t cb)
{
    on_message_cb = cb;
}

ER mqtt_connect(void)
{
    if (current_status == MQTT_ST_CONNECTED && mqtt_pcb != NULL)
    {
        return E_OK;
    }

    UW now = get_time_ms();

    /* If connection is in progress, allow a 6-second timeout before aborting */
    if (current_status == MQTT_ST_CONNECTING)
    {
        if (now - connect_start_ms < 6000)
        {
            return E_BUSY;
        }
        if (mqtt_pcb != NULL)
        {
            tcp_abort(mqtt_pcb);
            mqtt_pcb = NULL;
        }
        current_status = MQTT_ST_DISCONNECTED;
    }

    if (!wifi_is_connected())
    {
        return E_SYS;
    }

    mqtt_pcb = tcp_new();
    if (!mqtt_pcb)
    {
        return E_NOMEM;
    }

    tcp_arg(mqtt_pcb, NULL);
    mqtt_receive_reset(&receiver);
    tcp_recv(mqtt_pcb, mqtt_tcp_recv_cb);
    tcp_err(mqtt_pcb, mqtt_tcp_err_cb);

    current_status = MQTT_ST_CONNECTING;
    connect_start_ms = now;

    err_t err = tcp_connect(mqtt_pcb, &broker_ip_addr, broker_port_num, mqtt_tcp_connect_cb);
    if (err != ERR_OK)
    {
        current_status = MQTT_ST_DISCONNECTED;
        tcp_abort(mqtt_pcb);
        mqtt_pcb = NULL;
        return E_SYS;
    }

    return E_OK;
}

ER mqtt_subscribe(const char *topic)
{
    if (!mqtt_pcb || current_status != MQTT_ST_CONNECTED)
    {
        return E_SYS;
    }
    if (topic == NULL || str_length(topic) > 47U)
    {
        return E_PAR;
    }

    UB pkt[64];
    INT idx = 2;
    pkt[idx++] = 0x00;
    pkt[idx++] = 0x01;
    write_mqtt_string(pkt, &idx, topic);
    pkt[idx++] = 0x00;

    pkt[0] = 0x82;
    pkt[1] = idx - 2;

    tcp_write(mqtt_pcb, pkt, idx, TCP_WRITE_FLAG_COPY);
    tcp_output(mqtt_pcb);
    return E_OK;
}

ER mqtt_publish_binary(const char *topic, const void *payload, UW length)
{
    UB packet[64];
    size_t size;
    if (!mqtt_pcb || current_status != MQTT_ST_CONNECTED)
    {
        return E_SYS;
    }
    size = mqtt_build_publish(packet, sizeof(packet), topic, payload, length);
    if (size == 0)
    {
        return E_PAR;
    }
    if (tcp_write(mqtt_pcb, packet, (u16_t)size, TCP_WRITE_FLAG_COPY) != ERR_OK)
    {
        return E_BUSY;
    }
    return tcp_output(mqtt_pcb) == ERR_OK ? E_OK : E_BUSY;
}
ER mqtt_publish(const char *topic, const char *payload)
{
    if (payload == NULL)
    {
        return E_PAR;
    }
    return mqtt_publish_binary(topic, payload, str_length(payload));
}
#endif /* !ROBOT_OFFLINE_TEST */
