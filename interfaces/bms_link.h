#ifndef AMR_BMS_LINK_H
#define AMR_BMS_LINK_H
#include "amr_types.h"
/** 非阻塞网络等待：BUSY表示稍后再试，其他错误触发断线重连。
 * send/recv必须填写实际字节数；recv=OK,n=0表示对端关闭。
 * 仅由设备轮询任务调用，禁止ISR/控制环使用。 */
typedef struct {
    void *ctx;
    amr_rc_t (*connect)(void *ctx);
    amr_rc_t (*send)(void *ctx, const uint8_t *p, unsigned n, unsigned *sent);
    amr_rc_t (*recv)(void *ctx, uint8_t *p, unsigned cap, unsigned *received);
    void (*close)(void *ctx);
} bms_link_t;
#endif
