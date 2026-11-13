#ifndef AMR_TRACE_HISTORY_H
#define AMR_TRACE_HISTORY_H
#include "amr_types.h"
#include <stddef.h>
/* IF-TRACE-01: no HAL/RTOS/Flash. Task calls bounded and internally locked.
 * Packet ATRC v1: magic4, version1, kind1, payload_len LE16, boot LE64,
 * sequence LE32, uptime_us LE64, payload<=384, CRC32(all previous bytes).
 * Normal ring payload<=64, 64 slots. Frozen payload: event_len LE16,
 * sample_len LE16, environment_len LE16,reserved LE16, then these three blobs.
 * Batch ATB1: magic4,count LE16,{length LE16,ATRC packet}*, <=512 bytes.
 * ACK is exact (fault boot, fault sequence), never a cumulative snapshot ACK.
 */
enum { AMR_TRACE_BOOT=1,AMR_TRACE_EVENT,AMR_TRACE_SAMPLE,
       AMR_TRACE_DISCONNECT,AMR_TRACE_WATCHDOG,AMR_TRACE_CPU,AMR_TRACE_FAULT,AMR_TRACE_ENVIRONMENT };
#define AMR_TRACE_TX_MAX 512u
/* cold_nonce: nonzero hardware RNG seed for cold-boot counter separation. */
void amr_trace_init(uint32_t device_hash,uint32_t reset_cause,uint32_t cold_nonce);
uint64_t amr_trace_boot_id(void);
void amr_trace_record(uint8_t kind,const void *payload,uint16_t length,uint32_t now_us);
void amr_trace_freeze(uint8_t kind,const void *payload,uint16_t length,uint32_t now_us);
/* CPU trap only, caller has disabled IRQ. No critical/RTOS/clock dependency. */
void amr_trace_cpu_fault(const uint32_t registers[5]);
bool amr_trace_next(uint8_t out[AMR_TRACE_TX_MAX],size_t *length);
bool amr_trace_ack(uint64_t boot,uint32_t sequence);
void amr_trace_reconnect(void);
uint32_t amr_trace_overwritten(void);
#endif
