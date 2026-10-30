#ifndef AMR_OTA_PROTOCOL_H
#define AMR_OTA_PROTOCOL_H
#include "ota_download.h"

#define AMR_OTA_QUERY_SIZE 64u
#define AMR_OTA_REBOOT_SIZE 20u
typedef struct {
    void *context;
    bool (*snapshot)(void *, amr_ota_metadata_t *);
    /* Must check live maintenance inhibition, fresh stationary evidence and
     * matching staged image. Neither callback may default to true on target. */
    bool (*reboot_allowed)(void *, const amr_ota_image_t *);
    void (*reset)(void *);
    uint32_t frame_timeout_ms; /* 1..INT32_MAX, absolute partial-frame deadline */
    bool query_only; /* explicit commissioning whitelist, independent of package format */
} amr_ota_protocol_io_t;
typedef struct {
    amr_ota_download_t *download;
    amr_ota_protocol_io_t io;
    uint8_t buffer[AMR_OTA_WIRE_HEADER + AMR_OTA_WIRE_PAYLOAD];
    size_t used, expected;
    uint32_t bound_session;
    uint32_t frame_started_ms;
    bool closed, reset_pending;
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
