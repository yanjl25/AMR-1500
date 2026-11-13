#ifndef AMR_MICROROS_UDP_TRANSPORT_H
#define AMR_MICROROS_UDP_TRANSPORT_H

#include <uxr/client/transport.h>
typedef struct {uint32_t writes_failed,reads_failed,read_timeouts;int32_t last_errno;uint32_t last_operation;} amr_udp_trace_t;
/* MicroRosTask owner only. Observation does not alter socket error semantics. */
void amr_microros_udp_trace(amr_udp_trace_t *out);

bool amr_microros_udp_open(struct uxrCustomTransport *transport);
bool amr_microros_udp_close(struct uxrCustomTransport *transport);
size_t amr_microros_udp_write(struct uxrCustomTransport *transport,
                              const uint8_t *buf, size_t len, uint8_t *err);
size_t amr_microros_udp_read(struct uxrCustomTransport *transport,
                             uint8_t *buf, size_t len, int timeout, uint8_t *err);

#endif
