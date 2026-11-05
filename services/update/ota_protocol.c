#include "ota_protocol.h"
#include <string.h>

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1]<<8 |
           (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
static void put32(uint8_t *p, uint32_t v)
{
    for (unsigned i=0; i<4; ++i) p[i]=(uint8_t)(v>>(8*i));
}
static bool same_image(const amr_ota_image_t *a, const amr_ota_image_t *b)
{
    return a->size==b->size && a->crc32==b->crc32 && a->version==b->version &&
           a->interface_version==b->interface_version && a->load_address==b->load_address;
}
bool amr_ota_protocol_init(amr_ota_protocol_t *p, amr_ota_download_t *d,
                         const amr_ota_protocol_io_t *io)
{
    if (!p || !d || !io || !io->snapshot || !io->frame_timeout_ms ||
        io->frame_timeout_ms>=0x80000000u) return false;
    if(io->maintenance && (!io->maintenance->enter||!io->maintenance->exit||
       !io->maintenance->status||!io->maintenance->read_allowed||!io->maintenance->begin||
       !io->maintenance->end||!io->maintenance->lost||io->query_only))return false;
    memset(p,0,sizeof *p);
    p->download=d; p->io=*io; p->expected=32;
    return true;
}
void amr_ota_protocol_disconnect(amr_ota_protocol_t *p)
{
    if (!p) return;
    if (p->bound_session)
        (void)amr_ota_download_abort(p->download,p->bound_session);
    if(p->io.maintenance && p->maintenance_session)
        p->io.maintenance->lost(p->io.context,p->maintenance_session);
    p->maintenance_session=0;
    p->bound_session=0; p->closed=true; p->reset_pending=false;
}
bool amr_ota_protocol_poll(amr_ota_protocol_t *p)
{
    if (!p || p->closed || p->close_after_response) return false;
    if(amr_ota_download_poll(p->download)==AMR_UP_TIMEOUT && p->io.maintenance && p->maintenance_session)
        p->io.maintenance->end(p->io.context,false);
    if (p->used && (uint32_t)(p->download->io.millis(p->download->io.context)-
                             p->frame_started_ms)>=p->io.frame_timeout_ms) {
        amr_ota_protocol_disconnect(p);
        return false;
    }
    return true;
}
static amr_ota_upload_rc_t dispatch_download(amr_ota_protocol_t *p, const amr_ota_frame_t *f)
{
    amr_ota_download_t *d=p->download;
    if (f->flags || !f->session) return AMR_UP_ARGUMENT;
    if (p->io.query_only && f->opcode!=AMR_UP_QUERY) return AMR_UP_GUARD;
    if (f->opcode==AMR_UP_QUERY)
        return (!f->length && !f->offset && !f->sequence) ? AMR_UP_OK : AMR_UP_ARGUMENT;
    if (f->opcode==AMR_UP_BEGIN) {
        if (f->length!=64 || f->offset || f->sequence) return AMR_UP_ARGUMENT;
        if (p->bound_session && p->bound_session!=f->session) return AMR_UP_STATE;
        if (d->state==AMR_UP_RECONCILE) {
            /* Explicit new transfer only, never QUERY side effects. If the
             * uncertain transaction did commit, STAGED blocks all overwrite. */
            amr_ota_metadata_t m;
            if (!p->io.snapshot(p->io.context,&m)) return AMR_UP_IO;
            if (m.state!=AMR_OTA_CONFIRMED || !d->io.permitted(d->io.context)) return AMR_UP_GUARD;
            amr_ota_download_io_t io=d->io;
            bool lab=d->unsigned_lab; uint32_t timeout=d->idle_timeout_ms;
            if (!amr_ota_download_init(d,&io,lab,timeout)) return AMR_UP_ARGUMENT;
        }
        amr_ota_upload_rc_t rc=amr_ota_download_begin(d,f->session,f->payload);
        if (d->session==f->session) p->bound_session=f->session;
        return rc;
    }
    if (f->opcode==AMR_UP_REBOOT) {
        if (f->length!=AMR_OTA_REBOOT_SIZE || f->sequence || f->offset)
            return AMR_UP_ARGUMENT;
        amr_ota_metadata_t m;
        amr_ota_image_t image={get32(f->payload),get32(f->payload+4),
            get32(f->payload+8),get32(f->payload+12),get32(f->payload+16)};
        if (!p->io.snapshot(p->io.context,&m)) return AMR_UP_IO;
        if (m.state!=AMR_OTA_STAGED || !same_image(&image,&m.candidate)) return AMR_UP_STATE;
        if (!p->io.reset || !p->io.reboot_allowed ||
            !p->io.reboot_allowed(p->io.context,&image)) return AMR_UP_GUARD;
        d->image=image; p->reset_pending=true;
        return AMR_UP_OK;
    }
    if (p->bound_session!=f->session) return AMR_UP_STATE;
    if (f->opcode==AMR_UP_DATA)
        return amr_ota_download_data(d,f->session,f->sequence,f->offset,f->payload,f->length);
    if (f->length || f->offset || f->sequence!=d->next_sequence-1u) return AMR_UP_ARGUMENT;
    switch (f->opcode) {
    case AMR_UP_FINISH: return amr_ota_download_finish(d,f->session);
    case AMR_UP_STAGE: return amr_ota_download_stage(d,f->session);
    case AMR_UP_ABORT: {
        amr_ota_upload_rc_t rc=amr_ota_download_abort(d,f->session);
        if (rc==AMR_UP_OK) p->bound_session=0;
        return rc;
    }
    default: return AMR_UP_ARGUMENT;
    }
}
static amr_ota_upload_rc_t dispatch(amr_ota_protocol_t *p,const amr_ota_frame_t *f)
{
    const amr_ota_maintenance_ops_t *m=p->io.maintenance;
    if(f->flags||!f->session)return AMR_UP_ARGUMENT;
    if(p->io.query_only&&f->opcode!=AMR_UP_QUERY)return AMR_UP_GUARD;
    if(f->opcode>=AMR_UP_ENTER_MAINTENANCE){
        if(!m)return AMR_UP_GUARD;
        if(f->length||f->offset||f->sequence)return AMR_UP_ARGUMENT;
        if(f->opcode==AMR_UP_MAINTENANCE_STATUS)return AMR_UP_OK;
        if(f->opcode==AMR_UP_ENTER_MAINTENANCE){
            if(!m->enter(p->io.context,f->session))return AMR_UP_GUARD;
            p->maintenance_session=f->session;return AMR_UP_OK;
        }
        uint32_t status[12];m->status(p->io.context,status);
        if(status[3]!=f->session||!m->read_allowed(p->io.context))return AMR_UP_GUARD;
        amr_ota_metadata_t metadata;
        if(!p->io.snapshot(p->io.context,&metadata))return AMR_UP_IO;
        if(metadata.state!=AMR_OTA_CONFIRMED)return AMR_UP_STATE;
        if(!m->exit(p->io.context,f->session))return AMR_UP_GUARD;
        p->maintenance_session=0;p->close_after_response=true;return AMR_UP_OK;
    }
    if(m&&f->opcode==AMR_UP_QUERY&&!m->read_allowed(p->io.context))return AMR_UP_GUARD;
    if(m&&f->opcode==AMR_UP_REBOOT&&(!p->io.reset||!p->io.reboot_allowed))return AMR_UP_GUARD;
    if(m&&f->opcode!=AMR_UP_QUERY&&f->opcode!=AMR_UP_REBOOT){
        if(f->opcode==AMR_UP_STAGE&&!m->stage_enabled)return AMR_UP_GUARD;
        if(!m->begin(p->io.context,f->session))return AMR_UP_GUARD;
        p->maintenance_session=f->session;
        amr_ota_upload_rc_t rc=dispatch_download(p,f);
        bool terminal=rc==AMR_UP_IO||rc==AMR_UP_GUARD||rc==AMR_UP_BAD_IMAGE||rc==AMR_UP_TIMEOUT;
        m->end(p->io.context,!terminal);return rc;
    }
    return dispatch_download(p,f);
}
static bool reply(amr_ota_protocol_t *p, const amr_ota_frame_t *request,
                  amr_ota_emit_fn emit, void *context)
{
    uint8_t data[AMR_OTA_QUERY_SIZE]={0}, wire[32+AMR_OTA_QUERY_SIZE];
    p->reply_trace=(amr_ota_reply_trace_t){.opcode=request->opcode,.session=request->session,
        .started_ms=p->download->io.millis(p->download->io.context),.result=UINT32_MAX,.phase=1};
    if(amr_ota_download_poll(p->download)==AMR_UP_TIMEOUT && p->io.maintenance && p->maintenance_session)
        p->io.maintenance->end(p->io.context,false);
    amr_ota_upload_rc_t rc=dispatch(p,request);
    p->reply_trace.result=(uint32_t)rc;
    p->reply_trace.dispatch_done_ms=p->download->io.millis(p->download->io.context);
    p->reply_trace.phase=2;
    amr_ota_download_t *d=p->download;
    put32(data+4,d->state); put32(data+8,d->received); put32(data+12,d->next_sequence);
    uint16_t length=16;
    if (request->opcode==AMR_UP_QUERY && rc==AMR_UP_OK) {
        amr_ota_metadata_t m;
        length=AMR_OTA_QUERY_SIZE;
        if (!p->io.snapshot(p->io.context,&m)) rc=AMR_UP_IO;
        else {
            put32(data+16,m.state); put32(data+20,m.generation);
            put32(data+24,m.active.version); put32(data+28,m.active.crc32);
            put32(data+32,m.candidate.version); put32(data+36,m.candidate.crc32);
            put32(data+40,m.candidate.size); put32(data+44,AMR_OTA_INTERFACE);
            put32(data+48,AMR_OTA_APP_BASE); put32(data+52,AMR_OTA_BOOT_ABI);
            put32(data+56,AMR_OTA_BOARD_CLASS);
            put32(data+60,p->io.query_only ? 1u : 3u | (p->io.reset && p->io.reboot_allowed ? 4u : 0u) |
                                  (d->unsigned_lab ? 8u : 0u) |
                                  (p->io.maintenance ? 16u | (p->io.maintenance->stage_enabled?32u:0u) : 0u));
        }
    }
    if(request->opcode>=AMR_UP_ENTER_MAINTENANCE && p->io.maintenance){
        uint32_t words[12];p->io.maintenance->status(p->io.context,words);
        length=64;for(unsigned i=0;i<12;i++)put32(data+16+4*i,words[i]);
    }
    put32(data,rc);
    amr_ota_frame_t response={request->session,request->sequence,0,1,length,request->opcode,data};
    size_t used;
    p->reply_trace.result=(uint32_t)rc;p->reply_trace.phase=3;
    bool sent=amr_ota_frame_encode(&response,wire,sizeof wire,&used) && emit(context,wire,used);
    p->reply_trace.emitted=sent;p->reply_trace.ended_ms=d->io.millis(d->io.context);
    p->reply_trace.phase=4;return sent;
}
bool amr_ota_protocol_feed(amr_ota_protocol_t *p, const uint8_t *bytes, size_t length,
                          amr_ota_emit_fn emit, void *context)
{
    if (!p || (!bytes && length) || !emit || p->reset_pending || !amr_ota_protocol_poll(p)) return false;
    while (length) {
        if (!p->used) p->frame_started_ms=p->download->io.millis(p->download->io.context);
        size_t n=p->expected-p->used;
        if (n>length) n=length;
        memcpy(p->buffer+p->used,bytes,n);
        bytes+=n; length-=n; p->used+=n;
        if (p->used==32 && p->expected==32) {
            uint8_t *b=p->buffer;
            uint16_t size=(uint16_t)((uint16_t)b[20] | (uint16_t)b[21]<<8);
            if (memcmp(b,"AU01",4) || b[4]!=1 || b[5]<1 || b[5]>10 || b[6]>1 ||
                b[7] || b[22] || b[23] || size>256 ||
                get32(b+28)!=amr_ota_crc32(b,28)) goto close;
            p->expected=32u+size;
        }
        if (p->used==p->expected) {
            amr_ota_frame_t f;
            if (!amr_ota_frame_decode(p->buffer,p->used,&f) || !reply(p,&f,emit,context)) goto close;
            p->used=0; p->expected=32;
            /* REBOOT is terminal. Never process coalesced commands after it. */
            if (p->reset_pending || p->close_after_response) {
                if (length) goto close;
                return true;
            }
        }
    }
    return true;
close:
    amr_ota_protocol_disconnect(p);
    return false;
}
bool amr_ota_protocol_response_sent(amr_ota_protocol_t *p)
{
    if (!p || p->closed || !p->reset_pending) return false;
    amr_ota_metadata_t m;
    p->reset_pending=false;
    if (!p->io.snapshot(p->io.context,&m) || m.state!=AMR_OTA_STAGED ||
        !same_image(&m.candidate,&p->download->image) ||
        !p->io.reboot_allowed || !p->io.reset ||
        !p->io.reboot_allowed(p->io.context,&m.candidate)) return false;
    p->closed=true;
    p->io.reset(p->io.context);
    return true;
}
