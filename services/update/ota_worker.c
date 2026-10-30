#include "ota_worker.h"
#include <string.h>

static bool owns(amr_ota_worker_t *w)
{
    return w && w->active && w->owner && w->owner==w->io.owner_id(w->io.context);
}
bool amr_ota_worker_init(amr_ota_worker_t *w,const amr_ota_worker_io_t *io)
{
    if (!w || !io || !io->try_lock || !io->unlock || !io->owner_id ||
        !io->readonly_allowed || !io->prepare || !io->lease_timeout_ms ||
        io->lease_timeout_ms>=0x80000000u) return false;
    amr_ota_download_t d;amr_ota_protocol_t p;
    if (!amr_ota_download_init(&d,&io->download,io->unsigned_lab,io->idle_timeout_ms) ||
        !amr_ota_protocol_init(&p,&d,&io->protocol)) return false;
    memset(w,0,sizeof *w);w->io=*io;
    return true;
}
bool amr_ota_worker_open(amr_ota_worker_t *w)
{
    if (!w || w->active || !w->io.owner_id(w->io.context) ||
        !w->io.readonly_allowed(w->io.context) || !w->io.try_lock(w->io.context)) return false;
    /* Initial acquisition must itself be serialized by the platform. */
    w->owner=w->io.owner_id(w->io.context);w->active=true;
    w->opened_ms=w->io.download.millis(w->io.download.context);
    if (!w->io.readonly_allowed(w->io.context) || !w->io.prepare(w->io.context) ||
        !amr_ota_download_init(&w->download,&w->io.download,w->io.unsigned_lab,w->io.idle_timeout_ms) ||
        !amr_ota_protocol_init(&w->protocol,&w->download,&w->io.protocol)) {
        w->active=false;w->owner=0;w->io.unlock(w->io.context);return false;
    }
    return true;
}
bool amr_ota_worker_close(amr_ota_worker_t *w)
{
    if (!owns(w)) return false;
    amr_ota_protocol_disconnect(&w->protocol);
    w->active=false;w->owner=0;w->io.unlock(w->io.context);
    return true;
}
static bool allowed(amr_ota_worker_t *w)
{
    if (!owns(w)) return false;
    if (w->io.readonly_allowed(w->io.context) &&
        (uint32_t)(w->io.download.millis(w->io.download.context)-w->opened_ms)<w->io.lease_timeout_ms) return true;
    (void)amr_ota_worker_close(w);return false;
}
bool amr_ota_worker_feed(amr_ota_worker_t *w,const uint8_t *bytes,size_t n,amr_ota_emit_fn emit,void *context)
{
    if (!allowed(w)) return false;
    if (amr_ota_protocol_feed(&w->protocol,bytes,n,emit,context)) return true;
    (void)amr_ota_worker_close(w);return false;
}
bool amr_ota_worker_poll(amr_ota_worker_t *w)
{
    if (!allowed(w)) return false;
    if (amr_ota_protocol_poll(&w->protocol)) return true;
    (void)amr_ota_worker_close(w);return false;
}
bool amr_ota_worker_response_sent(amr_ota_worker_t *w)
{
    if (!allowed(w)) return false;
    bool reset=amr_ota_protocol_response_sent(&w->protocol);
    /* Real target reset does not return; host callbacks may return. */
    if (reset) (void)amr_ota_worker_close(w);
    return reset;
}
