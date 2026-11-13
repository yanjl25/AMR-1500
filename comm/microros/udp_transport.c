#include "udp_transport.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "lwip/errno.h"

#include <string.h>

#ifndef AMR_MICROROS_AGENT_IP
#error "Set AMR_MICROROS_AGENT_IP to the RK3576 wired-interface address"
#endif

#define AMR_MICROROS_AGENT_PORT 8888u

static int s_socket = -1;
static struct sockaddr_in s_agent;
static amr_udp_trace_t s_trace;
void amr_microros_udp_trace(amr_udp_trace_t *out){if(out)*out=s_trace;}

bool amr_microros_udp_open(struct uxrCustomTransport *transport)
{
    struct sockaddr_in local;
    (void)transport;
    if (s_socket >= 0) {
        return true;
    }

    memset(&s_agent, 0, sizeof(s_agent));
    s_agent.sin_family = AF_INET;
    s_agent.sin_port = htons(AMR_MICROROS_AGENT_PORT);
    s_agent.sin_addr.s_addr = inet_addr(AMR_MICROROS_AGENT_IP);
    if (s_agent.sin_addr.s_addr == INADDR_NONE) {
        return false;
    }

    s_socket = lwip_socket(AF_INET, SOCK_DGRAM, 0);
    if (s_socket < 0) {
        return false;
    }
    memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(0u); /* Dedicated ephemeral source port. */
    if (lwip_bind(s_socket, (const struct sockaddr *)&local, sizeof(local)) < 0) {
        (void)lwip_close(s_socket);
        s_socket = -1;
        return false;
    }
    return true;
}

bool amr_microros_udp_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    if (s_socket >= 0) {
        (void)lwip_close(s_socket);
        s_socket = -1;
    }
    return true;
}

size_t amr_microros_udp_write(struct uxrCustomTransport *transport,
                              const uint8_t *buf, size_t len, uint8_t *err)
{
    int sent;
    (void)transport;
    if (err != NULL) { *err = 0u; }
    if ((s_socket < 0) || (buf == NULL) || (len == 0u)) {
        if (err != NULL) { *err = 1u; }
        return 0u;
    }
    sent = lwip_sendto(s_socket, buf, len, 0,
                       (const struct sockaddr *)&s_agent, sizeof(s_agent));
    if (sent < 0) {
        s_trace.writes_failed++;s_trace.last_errno=errno;s_trace.last_operation=1;
        if (err != NULL) { *err = 1u; }
        return 0u;
    }
    return (size_t)sent;
}

size_t amr_microros_udp_read(struct uxrCustomTransport *transport,
                             uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
    struct timeval tv;
    int received;
    (void)transport;
    if (err != NULL) { *err = 0u; }
    if ((s_socket < 0) || (buf == NULL) || (len == 0u)) {
        if (err != NULL) { *err = 1u; }
        return 0u;
    }
    if (timeout < 0) { timeout = 0; }
    tv.tv_sec = timeout / 1000;
    tv.tv_usec = (timeout % 1000) * 1000;
    if (lwip_setsockopt(s_socket, SOL_SOCKET, SO_RCVTIMEO,
                        &tv, sizeof(tv)) < 0) {
        if (err != NULL) { *err = 1u; }
        return 0u;
    }
    /* SO_RCVTIMEO=0 means "wait forever" in LwIP. A zero XRCE timeout must
     * therefore use MSG_DONTWAIT or the low-priority ROS task can hang. */
    received = lwip_recv(s_socket, buf, len,
                         timeout == 0 ? MSG_DONTWAIT : 0);
    if (received < 0) {
        const int cause=errno;
        if(cause==EAGAIN || cause==EWOULDBLOCK || cause==ETIMEDOUT){s_trace.read_timeouts++;}
        else{s_trace.reads_failed++;s_trace.last_errno=cause;s_trace.last_operation=2;}
        /* A receive timeout is normal; the XRCE session retries as needed. */
        return 0u;
    }
    return (size_t)received;
}
