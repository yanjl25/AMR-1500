/** 目标端LwIP TCP适配；仅由低优先级DevicePoll任务调用。 */
#include "bms_tcp.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include <string.h>

#if !LWIP_TCP || !LWIP_SOCKET || !LWIP_SO_LINGER
#error "BMS TCP requires LWIP_TCP, LWIP_SOCKET and LWIP_SO_LINGER"
#endif
static void close_link(void *ctx)
{
    bms_tcp_t *s = ctx;
    if (s->socket >= 0) { (void)lwip_close(s->socket); s->socket = -1; }
    s->connecting = false;
}
static bool busy_error(int error)
{
    return error == EWOULDBLOCK || error == EAGAIN || error == EINPROGRESS || error == EALREADY;
}
static amr_rc_t connect_link(void *ctx)
{
    bms_tcp_t *s = ctx;
    if (s->socket < 0) {
        struct sockaddr_in address;
        struct linger linger = {1, 0};
        int nonblock = 1, nodelay = 1;
        s->socket = lwip_socket(AF_INET, SOCK_STREAM, 0);
        if (s->socket < 0) { return AMR_ERR_IO; }
        if (lwip_ioctl(s->socket, FIONBIO, &nonblock) < 0 ||
            lwip_setsockopt(s->socket, SOL_SOCKET, SO_LINGER, &linger, sizeof(linger)) < 0 ||
            lwip_setsockopt(s->socket, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay)) < 0) {
            close_link(s); return AMR_ERR_IO;
        }
        memset(&address, 0, sizeof(address)); address.sin_family = AF_INET;
        address.sin_addr.s_addr = s->address; address.sin_port = htons(s->port);
        if (lwip_connect(s->socket, (const struct sockaddr *)&address, sizeof(address)) == 0) {
            return AMR_OK;
        }
        if (!busy_error(errno)) { close_link(s); return AMR_ERR_IO; }
        s->connecting = true; return AMR_ERR_BUSY;
    }
    if (s->connecting) {
        fd_set write_set, error_set;
        struct timeval zero = {0, 0};
        int error = 0, ready;
        socklen_t size = sizeof(error);
        FD_ZERO(&write_set); FD_ZERO(&error_set);
        FD_SET(s->socket, &write_set); FD_SET(s->socket, &error_set);
        ready = lwip_select(s->socket + 1, NULL, &write_set, &error_set, &zero);
        if (ready < 0) { return AMR_ERR_IO; }
        if (ready == 0) { return AMR_ERR_BUSY; }
        if (lwip_getsockopt(s->socket, SOL_SOCKET, SO_ERROR, &error, &size) < 0 || error != 0) {
            return AMR_ERR_IO;
        }
        if (!FD_ISSET(s->socket, &write_set)) { return AMR_ERR_IO; }
        s->connecting = false;
    }
    return AMR_OK;
}
static amr_rc_t send_link(void *ctx, const uint8_t *p, unsigned n, unsigned *sent)
{
    bms_tcp_t *s = ctx; int result;
    *sent = 0u;
    if (s->socket < 0) { return AMR_ERR_IO; }
    result = lwip_send(s->socket, p, n, MSG_DONTWAIT);
    if (result < 0) { return busy_error(errno) ? AMR_ERR_BUSY : AMR_ERR_IO; }
    *sent = (unsigned)result; return AMR_OK;
}
static amr_rc_t recv_link(void *ctx, uint8_t *p, unsigned cap, unsigned *received)
{
    bms_tcp_t *s = ctx; int result;
    *received = 0u;
    if (s->socket < 0) { return AMR_ERR_IO; }
    result = lwip_recv(s->socket, p, cap, MSG_DONTWAIT);
    if (result < 0) { return busy_error(errno) ? AMR_ERR_BUSY : AMR_ERR_IO; }
    *received = (unsigned)result; return AMR_OK;
}
amr_rc_t amr_bms_tcp_init(bms_tcp_t *tcp, const char *ip, uint16_t port, bms_link_t *out)
{
    uint32_t address;
    if (tcp == NULL || ip == NULL || out == NULL || port == 0u) { return AMR_ERR_PARAM; }
    address = inet_addr(ip);
    if (address == INADDR_NONE || address == INADDR_ANY) { return AMR_ERR_PARAM; }
    memset(tcp, 0, sizeof(*tcp)); tcp->socket = -1; tcp->address = address; tcp->port = port;
    out->ctx = tcp; out->connect = connect_link; out->send = send_link;
    out->recv = recv_link; out->close = close_link; return AMR_OK;
}
