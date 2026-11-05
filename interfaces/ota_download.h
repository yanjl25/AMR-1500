#ifndef AMR_OTA_DOWNLOAD_H
#define AMR_OTA_DOWNLOAD_H
#include "ota_update.h"

#define AMR_OTA_WIRE_HEADER 32u
#define AMR_OTA_WIRE_PAYLOAD 256u
typedef enum { AMR_UP_BEGIN=1,AMR_UP_DATA,AMR_UP_FINISH,AMR_UP_STAGE,
               AMR_UP_ABORT,AMR_UP_QUERY,AMR_UP_REBOOT,
               AMR_UP_ENTER_MAINTENANCE,AMR_UP_EXIT_MAINTENANCE,
               AMR_UP_MAINTENANCE_STATUS } amr_ota_opcode_t;
typedef struct {
    uint32_t session,sequence,offset;
    uint16_t flags,length;
    uint8_t opcode;
    const uint8_t *payload; /* borrowed until caller discards frame buffer */
} amr_ota_frame_t;
bool amr_ota_frame_encode(const amr_ota_frame_t *,uint8_t *,size_t,size_t *);
bool amr_ota_frame_decode(const uint8_t *,size_t,amr_ota_frame_t *);

typedef enum { AMR_UP_IDLE,AMR_UP_RECEIVING,AMR_UP_VERIFIED,AMR_UP_STAGED,
               AMR_UP_FAILED,AMR_UP_RECONCILE } amr_ota_upload_state_t;
typedef enum { AMR_UP_OK,AMR_UP_ARGUMENT,AMR_UP_STATE,AMR_UP_GUARD,
               AMR_UP_ORDER,AMR_UP_IO,AMR_UP_BAD_IMAGE,AMR_UP_TIMEOUT } amr_ota_upload_rc_t;

/* Passive RAM evidence, no wire/Flash changes. phase: 0 none, 1 admission,
 * 2 header, 3 body CRC, 4 returned. result UINT32_MAX means not returned.
 * bytes counts body bytes incorporated into CRC, never bytes merely received. */
typedef struct {
    uint32_t started_ms,ended_ms,bytes,crc,result,phase;
} amr_ota_finish_trace_t;
typedef struct {
    amr_ota_io_t nor;
    void *context;
    /* Required before BEGIN and EVERY mutation: maintenance inhibition is
     * latched, fresh stationary proof, local safety healthy as policy allows,
     * persistent metadata CONFIRMED and active image verified under exclusive
     * internal-Flash ownership (verification may be cached only while immutable).
     * Never default
     * to true in an actual adapter. Single owner; not callable from ISR. */
    bool (*permitted)(void *);
    uint32_t (*millis)(void *);
    /* Production bridge calls amr_ota_boot_stage, not a RAM state override.
     * IO failure may mean committed: caller MUST reconcile persistent state. */
    amr_ota_rc_t (*stage)(void *);
} amr_ota_download_io_t;
typedef struct {
    amr_ota_download_io_t io;
    amr_ota_image_t image;
    uint8_t header[64];
    uint32_t session,received,next_sequence,last_offset,last_length,last_sequence;
    uint32_t last_activity_ms,idle_timeout_ms;
    amr_ota_upload_state_t state;
    bool unsigned_lab;
    volatile amr_ota_finish_trace_t finish;
} amr_ota_download_t;
/* Fixed allocation, synchronous backend operations. Each backend call must be
 * bounded; BEGIN erases all required sectors and FINISH reads the whole image.
 * Run in a dedicated maintenance worker, never a real-time/network callback.
 * No TCP, task,
 * reset, internal Flash or rollback-slot writes. Session is scoped to one
 * authenticated connection by adapter; ID/CRC are NOT authentication.
 * disconnect/ABORT during transfer discard RAM session without erasing data;
 * reconnect starts from BEGIN after persistent guard. Never resume old bytes. */
bool amr_ota_download_init(amr_ota_download_t *,const amr_ota_download_io_t *,bool,uint32_t);
/* timeout is monotonic milliseconds, 1..INT32_MAX. false lab rejects current
 * unsigned lab packages. Nonzero session belongs to exactly one connection.
 * BEGIN accepts only IDLE/FAILED; validates header before candidate erase.
 * DATA offset is payload bytes (excludes header); sequence starts at 1.
 * Only the immediately preceding identical DATA can be retried without writes.
 * Wrong order/argument/state is nonterminal; IO/guard/image/timeout during an
 * active operation is terminal. Buffers are borrowed only during the call.
 * FINISH never writes metadata. STAGE never resets; any stage IO error enters
 * RECONCILE and requires persistent readback, not an automatic stage retry.
 * ABORT leaves candidate bytes untouched; no API releases motion inhibition. */
amr_ota_upload_rc_t amr_ota_download_begin(amr_ota_download_t *,uint32_t,const uint8_t[64]);
amr_ota_upload_rc_t amr_ota_download_data(amr_ota_download_t *,uint32_t,uint32_t,uint32_t,const uint8_t *,size_t);
amr_ota_upload_rc_t amr_ota_download_finish(amr_ota_download_t *,uint32_t);
amr_ota_upload_rc_t amr_ota_download_stage(amr_ota_download_t *,uint32_t);
amr_ota_upload_rc_t amr_ota_download_abort(amr_ota_download_t *,uint32_t);
amr_ota_upload_rc_t amr_ota_download_poll(amr_ota_download_t *);
#endif
