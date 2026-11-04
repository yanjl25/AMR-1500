#ifndef AMR_OTA_WORKER_H
#define AMR_OTA_WORKER_H
#include "ota_protocol.h"

typedef struct {
    void *context;
    /* Platform lease must be a real nonrecursive mutex, shared by ALL users
     * of this Flash/SPI peripheral. No critical section around long Flash IO. */
    bool (*try_lock)(void *);
    void (*unlock)(void *);
    uintptr_t (*owner_id)(void *); /* nonzero task identity; never ISR */
    /* Legacy profiles: permanent readonly + fresh physical gate. Maintenance
     * profile: confirmed application/task context only; RAM controls remain
     * reachable under failed admission. Every storage operation separately
     * checks fresh safety; mutation additionally checks ACTIVE owner. */
    bool (*readonly_allowed)(void *);
    /* Legacy: initialize/verify Flash. Maintenance: reserve without touching
     * pins; Flash is initialized lazily for an admitted command. */
    bool (*prepare)(void *);
    amr_ota_download_io_t download;
    amr_ota_protocol_io_t protocol;
    uint32_t idle_timeout_ms;
    uint32_t lease_timeout_ms; /* absolute 1..INT32_MAX; QUERY cannot renew */
    bool unsigned_lab;
} amr_ota_worker_io_t;
typedef struct {
    amr_ota_worker_io_t io;
    amr_ota_download_t download;
    amr_ota_protocol_t protocol;
    uintptr_t owner;
    uint32_t opened_ms;
    bool active;
} amr_ota_worker_t;
/* APIs are serialized by one designated worker; not a concurrent job queue.
 * Wrong-task checks are defensive diagnostics, not synchronization for callers.
 * Fixed storage. No task/socket/Flash operations at init. The SAME task must
 * open/feed/poll/response_sent/close; no queued borrowed buffers. lease spans
 * prepare and the whole connection. Busy open never retries or blocks.
 * Closing releases only the peripheral lease, NEVER motion inhibition.
 * Underlying callbacks retain their existing timeout/ownership contracts.
 * Target binding is not supplied by this module; do not replace callbacks
 * with constant permission or a fake mutex on a target. */
bool amr_ota_worker_init(amr_ota_worker_t *, const amr_ota_worker_io_t *);
bool amr_ota_worker_open(amr_ota_worker_t *);
bool amr_ota_worker_feed(amr_ota_worker_t *, const uint8_t *, size_t, amr_ota_emit_fn, void *);
bool amr_ota_worker_poll(amr_ota_worker_t *);
bool amr_ota_worker_response_sent(amr_ota_worker_t *);
bool amr_ota_worker_close(amr_ota_worker_t *);
#endif
