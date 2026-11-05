#ifndef AMR_OTA_PROTOCOL_H
#define AMR_OTA_PROTOCOL_H
#include "ota_download.h"

#define AMR_OTA_QUERY_SIZE 64u
#define AMR_OTA_REBOOT_SIZE 20u

/* Optional OTA-IF18 control plane. All callbacks share the protocol context;
 * status is 12 copied u32 words, no borrowed pointers. read_allowed must not
 * touch Flash. begin/end bracket a whole synchronous operation, including
 * error paths. lost never releases motion. NULL preserves legacy semantics. */
typedef struct {
    bool (*enter)(void *,uint32_t);
    bool (*exit)(void *,uint32_t);
    void (*status)(void *,uint32_t[12]);
    bool (*read_allowed)(void *);
    bool (*begin)(void *,uint32_t);
    void (*end)(void *,bool);
    void (*lost)(void *,uint32_t);
    bool stage_enabled;
} amr_ota_maintenance_ops_t;
typedef struct {
    void *context;
    bool (*snapshot)(void *, amr_ota_metadata_t *);
    /* Must check live maintenance inhibition, fresh stationary evidence and
     * matching staged image. Neither callback may default to true on target. */
    bool (*reboot_allowed)(void *, const amr_ota_image_t *);
    void (*reset)(void *);
    uint32_t frame_timeout_ms; /* 1..INT32_MAX, absolute partial-frame deadline */
    bool query_only; /* explicit commissioning whitelist, independent of package format */
    const amr_ota_maintenance_ops_t *maintenance;
} amr_ota_protocol_io_t;
/* Passive per-request RAM trace. phase 1 dispatch, 2 dispatched, 3 emit,
 * 4 returned. emitted means transport accepted bytes, NOT peer received ACK.
 * Initialization resets it; target adapter preserves FINISH across connections. */
typedef struct {
    uint32_t opcode,session,started_ms,dispatch_done_ms,ended_ms,result,phase,emitted;
} amr_ota_reply_trace_t;
typedef struct {
    amr_ota_download_t *download;
    amr_ota_protocol_io_t io;
    uint8_t buffer[AMR_OTA_WIRE_HEADER + AMR_OTA_WIRE_PAYLOAD];
    size_t used, expected;
    uint32_t bound_session;
    uint32_t frame_started_ms;
    bool closed, reset_pending, close_after_response;
    uint32_t maintenance_session;
    volatile amr_ota_reply_trace_t reply_trace;
} amr_ota_protocol_t;
/* One owner/connection; no heap, sockets, HAL, ROS or internal Flash writes.
 * emit must synchronously COPY/send the borrowed response (<=96 bytes).
 * false from feed means close the connection, never resynchronize arbitrary
 * bytes after a corrupt header. Already dispatched earlier frames remain valid.
 * Caller must enforce a finite partial-frame deadline; QUERY does not renew
 * the download idle deadline. Work runs outside real-time/network callbacks. */
typedef bool (*amr_ota_emit_fn)(void *, const uint8_t *, size_t);
bool amr_ota_protocol_init(amr_ota_protocol_t *, amr_ota_download_t *,
                          const amr_ota_protocol_io_t *);
bool amr_ota_protocol_feed(amr_ota_protocol_t *, const uint8_t *, size_t,
                          amr_ota_emit_fn, void *);
/* Call regularly even with no RX. False requires disconnecting the transport. */
bool amr_ota_protocol_poll(amr_ota_protocol_t *);
void amr_ota_protocol_disconnect(amr_ota_protocol_t *);
/* Only call after the successful REBOOT response has actually drained to the
 * transport. Rechecks current persistent image + live permission. On failed
 * delivery call disconnect instead. This is the sole route to reset callback. */
bool amr_ota_protocol_response_sent(amr_ota_protocol_t *);
#endif
