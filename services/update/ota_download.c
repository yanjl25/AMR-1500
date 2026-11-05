#include "ota_download.h"
#include <string.h>
static uint32_t get(const uint8_t *p){return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static void put(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
bool amr_ota_frame_encode(const amr_ota_frame_t *f,uint8_t *out,size_t capacity,size_t *used)
{
    if(!f||!out||!used||f->opcode<1||f->opcode>10||f->flags>1||
       f->length>256||(!f->payload&&f->length)||capacity<32u+f->length)return false;
    memset(out,0,32);memcpy(out,"AU01",4);out[4]=1;out[5]=f->opcode;out[6]=(uint8_t)f->flags;
    put(out+8,f->session);put(out+12,f->sequence);put(out+16,f->offset);
    out[20]=(uint8_t)f->length;out[21]=(uint8_t)(f->length>>8);
    put(out+24,amr_ota_crc32(f->payload,f->length));put(out+28,amr_ota_crc32(out,28));
    if(f->length)memcpy(out+32,f->payload,f->length);
    *used=32u+f->length;return true;
}
bool amr_ota_frame_decode(const uint8_t *p,size_t size,amr_ota_frame_t *out)
{
    if(!p||!out||size<32||memcmp(p,"AU01",4)||p[4]!=1||p[5]<1||p[5]>10||
       p[6]>1||p[7]||p[22]||p[23]||get(p+28)!=amr_ota_crc32(p,28))return false;
    uint16_t n=(uint16_t)((uint16_t)p[20]|(uint16_t)p[21]<<8);
    if(n>256||size!=32u+n||get(p+24)!=amr_ota_crc32(p+32,n))return false;
    amr_ota_frame_t f={get(p+8),get(p+12),get(p+16),p[6],n,p[5],p+32};*out=f;return true;
}
static amr_ota_upload_rc_t fail(amr_ota_download_t *d,amr_ota_upload_rc_t rc)
{d->state=AMR_UP_FAILED;return rc;}
static void touch(amr_ota_download_t *d){d->last_activity_ms=d->io.millis(d->io.context);}
static bool guard(amr_ota_download_t *d){return d->io.permitted(d->io.context);}
static amr_ota_upload_rc_t program(amr_ota_download_t *d,uint32_t address,const uint8_t *p,size_t size)
{
    while(size){
        size_t n=256u-(address&255u);if(n>size)n=size;
        if(!guard(d))return AMR_UP_GUARD;
        if(!amr_ota_range_contains(AMR_OTA_CANDIDATE,64u+d->image.size,address,(uint32_t)n))return AMR_UP_ARGUMENT;
        if(!d->io.nor.program(d->io.nor.context,address,p,n))return AMR_UP_IO;
        address+=(uint32_t)n;p+=n;size-=n;
    }return AMR_UP_OK;
}
bool amr_ota_download_init(amr_ota_download_t *d,const amr_ota_download_io_t *io,bool lab,uint32_t timeout)
{
    if(!d||!io||!io->nor.read||!io->nor.program||!io->nor.erase_sector||!io->permitted||!io->millis||!io->stage||!timeout||timeout>=0x80000000u)return false;
    memset(d,0,sizeof *d);d->io=*io;d->unsigned_lab=lab;d->idle_timeout_ms=timeout;return true;
}
amr_ota_upload_rc_t amr_ota_download_poll(amr_ota_download_t *d)
{
    if(!d)return AMR_UP_ARGUMENT;
    if((d->state==AMR_UP_RECEIVING||d->state==AMR_UP_VERIFIED)&&
       (uint32_t)(d->io.millis(d->io.context)-d->last_activity_ms)>=d->idle_timeout_ms)return fail(d,AMR_UP_TIMEOUT);
    return AMR_UP_OK;
}
amr_ota_upload_rc_t amr_ota_download_begin(amr_ota_download_t *d,uint32_t session,const uint8_t h[64])
{
    if(!d||!h||!session)return AMR_UP_ARGUMENT;
    if(d->state!=AMR_UP_IDLE&&d->state!=AMR_UP_FAILED)return AMR_UP_STATE;
    amr_ota_image_t image;
    if(amr_ota_header_decode(h,d->unsigned_lab,&image)!=AMR_OTA_OK)return AMR_UP_BAD_IMAGE;
    if(!guard(d))return AMR_UP_GUARD;
    d->image=image;d->session=session;d->received=0;d->next_sequence=1;d->last_sequence=0;
    memcpy(d->header,h,64);d->state=AMR_UP_RECEIVING;touch(d);
    for(uint32_t n=0;n<64u+image.size;n+=4096u){
        if(!guard(d))return fail(d,AMR_UP_GUARD);
        if(!d->io.nor.erase_sector(d->io.nor.context,AMR_OTA_CANDIDATE+n))return fail(d,AMR_UP_IO);
    }
    amr_ota_upload_rc_t rc=program(d,AMR_OTA_CANDIDATE,h,64);
    if(rc!=AMR_UP_OK)return fail(d,rc);
    touch(d);return AMR_UP_OK;
}
amr_ota_upload_rc_t amr_ota_download_data(amr_ota_download_t *d,uint32_t session,uint32_t seq,uint32_t offset,const uint8_t *p,size_t size)
{
    if(!d||!p||!size||size>256)return AMR_UP_ARGUMENT;
    if(d->state!=AMR_UP_RECEIVING||session!=d->session)return AMR_UP_STATE;
    amr_ota_upload_rc_t rc=amr_ota_download_poll(d);if(rc!=AMR_UP_OK)return rc;
    if(!guard(d))return fail(d,AMR_UP_GUARD);
    if(seq==d->last_sequence&&d->last_sequence&&offset==d->last_offset&&size==d->last_length){
        uint8_t readback[256];
        if(!d->io.nor.read(d->io.nor.context,AMR_OTA_CANDIDATE+64u+offset,readback,size))return fail(d,AMR_UP_IO);
        if(memcmp(p,readback,size))return AMR_UP_ORDER;
        touch(d);return AMR_UP_OK;
    }
    if(seq!=d->next_sequence||seq==UINT32_MAX||offset!=d->received||size>d->image.size-d->received)return AMR_UP_ORDER;
    rc=program(d,AMR_OTA_CANDIDATE+64u+offset,p,size);
    if(rc!=AMR_UP_OK)return fail(d,rc);
    d->last_sequence=seq;d->last_offset=offset;d->last_length=(uint32_t)size;
    d->received+=(uint32_t)size;d->next_sequence++;touch(d);return AMR_UP_OK;
}
static amr_ota_upload_rc_t finish_return(amr_ota_download_t *d,amr_ota_upload_rc_t rc)
{
    d->finish.result=(uint32_t)rc;d->finish.ended_ms=d->io.millis(d->io.context);
    d->finish.phase=4;return rc;
}
static amr_ota_upload_rc_t finish_fail(amr_ota_download_t *d,amr_ota_upload_rc_t rc)
{return finish_return(d,fail(d,rc));}
amr_ota_upload_rc_t amr_ota_download_finish(amr_ota_download_t *d,uint32_t session)
{
    if(!d)return AMR_UP_ARGUMENT;
    if(d->state!=AMR_UP_RECEIVING||session!=d->session)return AMR_UP_STATE;
    d->finish=(amr_ota_finish_trace_t){.started_ms=d->io.millis(d->io.context),
        .result=UINT32_MAX,.phase=1};
    amr_ota_upload_rc_t rc=amr_ota_download_poll(d);if(rc!=AMR_UP_OK)return finish_return(d,rc);
    if(!guard(d))return finish_fail(d,AMR_UP_GUARD);
    if(d->received!=d->image.size)return finish_return(d,AMR_UP_ORDER);
    uint8_t b[256];uint32_t crc=UINT32_MAX;
    d->finish.phase=2;
    if(!d->io.nor.read(d->io.nor.context,AMR_OTA_CANDIDATE,b,64))return finish_fail(d,AMR_UP_IO);
    if(memcmp(b,d->header,64))return finish_fail(d,AMR_UP_BAD_IMAGE);
    d->finish.phase=3;
    for(uint32_t n=0;n<d->image.size;){
        uint32_t count=d->image.size-n;if(count>256)count=256;
        if(!guard(d))return finish_fail(d,AMR_UP_GUARD);
        if(!d->io.nor.read(d->io.nor.context,AMR_OTA_CANDIDATE+64u+n,b,count))return finish_fail(d,AMR_UP_IO);
        if(!n&&!amr_ota_vectors_valid(&d->image,b))return finish_fail(d,AMR_UP_BAD_IMAGE);
        crc=amr_ota_crc32_update(crc,b,count);n+=count;
        d->finish.bytes=n;d->finish.crc=crc^UINT32_MAX;
    }
    if((crc^UINT32_MAX)!=d->image.crc32)return finish_fail(d,AMR_UP_BAD_IMAGE);
    d->state=AMR_UP_VERIFIED;touch(d);return finish_return(d,AMR_UP_OK);
}
amr_ota_upload_rc_t amr_ota_download_stage(amr_ota_download_t *d,uint32_t session)
{
    if(!d)return AMR_UP_ARGUMENT;
    if(d->state==AMR_UP_STAGED&&session==d->session)return AMR_UP_OK;
    if(d->state!=AMR_UP_VERIFIED||session!=d->session)return AMR_UP_STATE;
    amr_ota_upload_rc_t rc=amr_ota_download_poll(d);if(rc!=AMR_UP_OK)return rc;
    if(!guard(d))return fail(d,AMR_UP_GUARD);
    d->state=AMR_UP_RECONCILE;
    if(d->io.stage(d->io.context)!=AMR_OTA_OK)return AMR_UP_IO;
    d->state=AMR_UP_STAGED;return AMR_UP_OK;
}
amr_ota_upload_rc_t amr_ota_download_abort(amr_ota_download_t *d,uint32_t session)
{
    if(!d)return AMR_UP_ARGUMENT;
    if(session!=d->session||d->state==AMR_UP_STAGED||d->state==AMR_UP_RECONCILE)return AMR_UP_STATE;
    d->state=AMR_UP_IDLE;d->session=0;return AMR_UP_OK;
}
