#ifndef AMR_OTA_COOPERATE_POLICY_H
#define AMR_OTA_COOPERATE_POLICY_H
#include <stdbool.h>
#include <stdint.h>
/* Private worker scheduling policy, not a watchdog feed. Higher-priority
 * control remains preemptive. Yield every 16 payload bytes; block one tick
 * only at released CS, after a 5ms scheduling budget. No IO or safety cache. */
typedef struct { uint32_t last_delay_ms; uint8_t bytes; } ota_cooperate_policy_t;
static inline void ota_cooperate_init(ota_cooperate_policy_t *p,uint32_t now)
{p->last_delay_ms=now;p->bytes=0;}
static inline bool ota_cooperate_byte(ota_cooperate_policy_t *p)
{if(++p->bytes<16u)return false;p->bytes=0;return true;}
static inline bool ota_cooperate_delay(ota_cooperate_policy_t *p,uint32_t now)
{if((uint32_t)(now-p->last_delay_ms)<5u)return false;p->last_delay_ms=now;return true;}
#endif
