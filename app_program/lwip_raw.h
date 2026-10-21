#ifndef LWIP_RAW_H_
#define LWIP_RAW_H_

#include "buddy4_kernel.h"

typedef signed char    err_t;
typedef unsigned short u16_t;
typedef unsigned char  u8_t;
typedef unsigned int   u32_t;

#define ERR_OK              0
#define TCP_WRITE_FLAG_COPY 0x01

struct tcp_pcb;

struct pbuf {
    struct pbuf *next;
    void *payload;
    u16_t tot_len;
    u16_t len;
    u8_t type_internal;
    u8_t flags;
    u16_t ref;
    u32_t if_idx;
};

typedef struct ip4_addr {
    u32_t addr;
} ip4_addr_t;
typedef ip4_addr_t ip_addr_t;

struct netif {
    struct netif *next;
    ip4_addr_t ip_addr;
    ip4_addr_t netmask;
    ip4_addr_t gw;
};

IMPORT struct netif *netif_default;

typedef err_t (*tcp_connected_fn)(void *arg, struct tcp_pcb *tpcb, err_t err);
typedef err_t (*tcp_recv_fn)(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err);
typedef void  (*tcp_err_fn)(void *arg, err_t err);

IMPORT struct tcp_pcb *tcp_new(void);
IMPORT void tcp_arg(struct tcp_pcb *pcb, void *arg);
IMPORT void tcp_recv(struct tcp_pcb *pcb, tcp_recv_fn recv);
IMPORT void tcp_err(struct tcp_pcb *pcb, tcp_err_fn err);
IMPORT err_t tcp_connect(struct tcp_pcb *pcb, const ip_addr_t *ipaddr, u16_t port, tcp_connected_fn connected);
IMPORT err_t tcp_write(struct tcp_pcb *pcb, const void *dataptr, u16_t len, u8_t apiflags);
IMPORT err_t tcp_output(struct tcp_pcb *pcb);
IMPORT void tcp_recved(struct tcp_pcb *pcb, u16_t len);
IMPORT err_t tcp_close(struct tcp_pcb *pcb);
IMPORT void tcp_abort(struct tcp_pcb *pcb);
IMPORT u8_t pbuf_free(struct pbuf *p);

#endif /* LWIP_RAW_H_ */
