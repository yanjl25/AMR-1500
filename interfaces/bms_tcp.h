#ifndef AMR_BMS_TCP_H
#define AMR_BMS_TCP_H
#include "bms_link.h"
#define AMR_BMS_TCP_IP "192.168.58.102"
#define AMR_BMS_TCP_PORT 1001u
/** 仅在 AMR_ENABLE_BMS_TCP 构建启用；init一次，close可重复调用。 */
typedef struct { int socket; bool connecting; uint32_t address; uint16_t port; } bms_tcp_t;
amr_rc_t amr_bms_tcp_init(bms_tcp_t *tcp, const char *ip, uint16_t port, bms_link_t *out);
#endif
