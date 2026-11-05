#include "ota_download.h"
#include "ota_boot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
typedef struct {
    uint8_t nor[AMR_OTA_END-AMR_OTA_META_A],app[512];
    uint32_t now;
    unsigned operations,fail_at,mutations,stage_calls,guards,deny_guard;
    bool allow,uncertain;
} fixture_t;
static fixture_t f;
static uint8_t payload[512],header[64];
static void put(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(i*8));}
static bool operation(fixture_t *x){return ++x->operations!=x->fail_at;}
static size_t index_of(uint32_t a,size_t n)
{
    CHECK(n<=UINT32_MAX);
    CHECK(amr_ota_range_contains(AMR_OTA_META_A,sizeof f.nor,a,(uint32_t)n));
    return a-AMR_OTA_META_A;
}
static bool read_nor(void *c,uint32_t a,uint8_t *p,size_t n)
{fixture_t *x=c;size_t i=index_of(a,n);if(!operation(x))return false;memcpy(p,x->nor+i,n);return true;}
static bool erase_nor(void *c,uint32_t a)
{
    fixture_t *x=c;size_t i=index_of(a,4096);CHECK(!(a&4095));
    CHECK(a==AMR_OTA_META_A||a==AMR_OTA_META_B||
        amr_ota_range_contains(AMR_OTA_CANDIDATE,AMR_OTA_ROLLBACK-AMR_OTA_CANDIDATE,a,4096));
    if(!operation(x))return false;
    memset(x->nor+i,255,4096);x->mutations++;return true;
}
static bool write_nor(void *c,uint32_t a,const uint8_t *p,size_t n)
{
    fixture_t *x=c;size_t i=index_of(a,n);CHECK(n&&n<=256&&((a&255)+n<=256));
    if(!operation(x))return false;
    for(size_t k=0;k<n;k++){CHECK((x->nor[i+k]&p[k])==p[k]);x->nor[i+k]&=p[k];}
    x->mutations++;return true;
}
static bool app_read(void *c,uint32_t a,uint8_t *p,size_t n)
{
    fixture_t *x=c;CHECK(amr_ota_range_contains(AMR_OTA_APP_BASE,512,a,(uint32_t)n));
    if(!operation(x))return false;
    memcpy(p,x->app+a-AMR_OTA_APP_BASE,n);return true;
}
static amr_ota_io_t nor_io(void){amr_ota_io_t io={&f,read_nor,erase_nor,write_nor};return io;}
static bool permitted(void *c)
{
    fixture_t *x=c;amr_ota_metadata_t m;amr_ota_io_t io=nor_io();unsigned slot;
    if(++x->guards==x->deny_guard)return false;
    return x->allow&&amr_ota_metadata_load(&io,&m,&slot)==AMR_OTA_OK&&m.state==AMR_OTA_CONFIRMED&&
        amr_ota_image_check(&m.active,x->app,sizeof x->app);
}
static uint32_t millis(void *c){return ((fixture_t *)c)->now;}
static bool forbidden_erase(void *c){(void)c;CHECK(false);return false;}
static bool forbidden_write(void *c,uint32_t a,const uint8_t *p,size_t n)
{(void)c;(void)a;(void)p;(void)n;CHECK(false);return false;}
static void feed(void *c){(void)c;}
static amr_ota_rc_t stage(void *c)
{
    fixture_t *x=c;x->stage_calls++;
    amr_ota_boot_io_t io={0};io.nor=nor_io();io.context=x;io.app_read=app_read;
    io.app_erase=forbidden_erase;io.app_program=forbidden_write;io.feed=feed;
    amr_ota_rc_t rc=amr_ota_boot_stage(&io,true);
    return x->uncertain?AMR_OTA_IO_ERROR:rc;
}
static amr_ota_download_t setup(bool lab)
{
    memset(&f,0,sizeof f);memset(f.nor,255,sizeof f.nor);f.allow=true;
    memset(payload,0x36,sizeof payload);put(payload,AMR_OTA_HANDOFF_BASE);put(payload+4,AMR_OTA_APP_BASE+257);
    memcpy(f.app,payload,512);f.app[100]^=1;
    amr_ota_metadata_t m={0};m.state=AMR_OTA_CONFIRMED;
    m.active=(amr_ota_image_t){512,amr_ota_crc32(f.app,512),1,AMR_OTA_INTERFACE,AMR_OTA_APP_BASE};
    amr_ota_io_t nor=nor_io();CHECK(amr_ota_metadata_store(&nor,&m)==AMR_OTA_OK);
    memset(header,0,64);memcpy(header,"AMR1",4);put(header+4,0x00400001);
    put(header+8,AMR_OTA_BOARD_CLASS);put(header+12,AMR_OTA_BOOT_ABI);put(header+16,AMR_OTA_INTERFACE);
    put(header+20,AMR_OTA_APP_BASE);put(header+24,512);put(header+28,amr_ota_crc32(payload,512));
    put(header+32,2);put(header+36,1);put(header+60,amr_ota_crc32(header,60));
    amr_ota_download_io_t io={nor,&f,permitted,millis,stage};amr_ota_download_t d;
    CHECK(amr_ota_download_init(&d,&io,lab,1000));f.operations=f.mutations=0;return d;
}
static void upload(amr_ota_download_t *d)
{
    CHECK(amr_ota_download_begin(d,42,header)==AMR_UP_OK);
    CHECK(amr_ota_download_data(d,42,1,0,payload,256)==AMR_UP_OK);
    CHECK(amr_ota_download_data(d,42,2,256,payload+256,256)==AMR_UP_OK);
    CHECK(amr_ota_download_finish(d,42)==AMR_UP_OK);
    CHECK(d->finish.phase==4&&d->finish.result==AMR_UP_OK&&d->finish.bytes==512);
    CHECK(d->finish.crc==amr_ota_crc32(payload,512));
}
static void test_success(void)
{
    amr_ota_download_t d=setup(true);uint8_t metadata[8192],app[512];
    memcpy(metadata,f.nor,8192);memcpy(app,f.app,512);upload(&d);
    CHECK(d.state==AMR_UP_VERIFIED&&!memcmp(metadata,f.nor,8192));CHECK(!memcmp(app,f.app,512));
    for(size_t k=0x3000;k<sizeof f.nor;k++)CHECK(f.nor[k]==255);
    CHECK(amr_ota_download_stage(&d,42)==AMR_UP_OK&&d.state==AMR_UP_STAGED);
    amr_ota_metadata_t m;amr_ota_io_t io=nor_io();unsigned slot;CHECK(amr_ota_metadata_load(&io,&m,&slot)==AMR_OTA_OK);
    CHECK(m.state==AMR_OTA_STAGED&&m.candidate.version==2&&!memcmp(app,f.app,512));
    CHECK(amr_ota_download_stage(&d,42)==AMR_UP_OK&&f.stage_calls==1);
    CHECK(amr_ota_download_abort(&d,42)==AMR_UP_STATE);
    amr_ota_download_io_t dio=d.io;CHECK(amr_ota_download_init(&d,&dio,true,1000));
    CHECK(amr_ota_download_begin(&d,43,header)==AMR_UP_GUARD);
}
static void test_rejection(void)
{
    amr_ota_download_t d=setup(false);CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_BAD_IMAGE&&f.mutations==0);
    d=setup(true);header[8]^=1;put(header+60,amr_ota_crc32(header,60));
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_BAD_IMAGE&&f.mutations==0);
    d=setup(true);f.allow=false;CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_GUARD&&f.mutations==0);
    d=setup(true);CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);
    CHECK(amr_ota_download_finish(&d,42)==AMR_UP_ORDER);
    CHECK(amr_ota_download_stage(&d,42)==AMR_UP_STATE);
    CHECK(amr_ota_download_data(&d,41,1,0,payload,256)==AMR_UP_STATE);
    CHECK(amr_ota_download_data(&d,42,2,0,payload,256)==AMR_UP_ORDER);
    CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_OK);
    unsigned writes=f.mutations;
    CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_OK&&writes==f.mutations);
    payload[40]^=1;CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_ORDER);payload[40]^=1;
    CHECK(amr_ota_download_data(&d,42,2,256,payload+256,256)==AMR_UP_OK);
    f.nor[AMR_OTA_CANDIDATE-AMR_OTA_META_A+100]^=1;
    CHECK(amr_ota_download_finish(&d,42)==AMR_UP_BAD_IMAGE&&f.stage_calls==0);
    d=setup(true);put(payload,0);put(header+28,amr_ota_crc32(payload,512));put(header+60,amr_ota_crc32(header,60));
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);
    CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_OK);
    CHECK(amr_ota_download_data(&d,42,2,256,payload+256,256)==AMR_UP_OK);
    CHECK(amr_ota_download_finish(&d,42)==AMR_UP_BAD_IMAGE);
}
static void test_lifecycle(void)
{
    amr_ota_download_t d=setup(true);f.now=UINT32_MAX-200;
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);f.now+=999;
    CHECK(amr_ota_download_poll(&d)==AMR_UP_OK);f.now++;
    CHECK(amr_ota_download_poll(&d)==AMR_UP_TIMEOUT&&d.state==AMR_UP_FAILED);
    CHECK(amr_ota_download_abort(&d,42)==AMR_UP_OK);
    CHECK(amr_ota_download_begin(&d,43,header)==AMR_UP_OK);
    f.allow=false;unsigned writes=f.mutations;
    CHECK(amr_ota_download_data(&d,43,1,0,payload,256)==AMR_UP_GUARD&&f.mutations==writes);
    d=setup(true);upload(&d);f.uncertain=true;
    CHECK(amr_ota_download_stage(&d,42)==AMR_UP_IO&&d.state==AMR_UP_RECONCILE);
    CHECK(amr_ota_download_abort(&d,42)==AMR_UP_STATE);
    CHECK(amr_ota_download_begin(&d,43,header)==AMR_UP_STATE);
    CHECK(amr_ota_download_stage(&d,42)==AMR_UP_STATE&&f.stage_calls==1);
    d=setup(true);CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);
    /* DATA begins at candidate+64 and spans two NOR pages. Reject the second
     * page after the first has completed: no accepted-byte progress or stage. */
    f.deny_guard=f.guards+3;
    CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_GUARD);
    CHECK(d.received==0&&d.state==AMR_UP_FAILED&&f.stage_calls==0);
    d=setup(true);put(header+24,AMR_OTA_APP_SIZE+1);put(header+60,amr_ota_crc32(header,60));
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_BAD_IMAGE&&f.mutations==0);
    put(header+24,AMR_OTA_APP_SIZE);put(header+60,amr_ota_crc32(header,60));
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);
    for(size_t k=AMR_OTA_ROLLBACK-AMR_OTA_META_A;k<sizeof f.nor;k++)CHECK(f.nor[k]==255);
}
static void test_io_failures(void)
{
    amr_ota_download_t d=setup(true);upload(&d);unsigned count=f.operations;
    for(unsigned n=1;n<=count;n++){
        d=setup(true);uint8_t metadata[8192],app[512];memcpy(metadata,f.nor,8192);memcpy(app,f.app,512);
        f.fail_at=n;amr_ota_upload_rc_t rc=amr_ota_download_begin(&d,42,header);
        if(rc==AMR_UP_OK)rc=amr_ota_download_data(&d,42,1,0,payload,256);
        if(rc==AMR_UP_OK)rc=amr_ota_download_data(&d,42,2,256,payload+256,256);
        if(rc==AMR_UP_OK)rc=amr_ota_download_finish(&d,42);
        CHECK(rc!=AMR_UP_OK&&d.state!=AMR_UP_VERIFIED&&f.stage_calls==0);
        CHECK(!memcmp(metadata,f.nor,8192)&&!memcmp(app,f.app,512));
    }
    d=setup(true);upload(&d);f.operations=0;CHECK(amr_ota_download_stage(&d,42)==AMR_UP_OK);count=f.operations;
    for(unsigned n=1;n<=count;n++){
        d=setup(true);upload(&d);uint8_t app[512];memcpy(app,f.app,512);
        f.operations=0;f.fail_at=n;
        CHECK(amr_ota_download_stage(&d,42)!=AMR_UP_OK);
        CHECK(d.state==AMR_UP_FAILED||d.state==AMR_UP_RECONCILE);
        amr_ota_metadata_t m;unsigned slot;amr_ota_io_t io=nor_io();
        CHECK(amr_ota_metadata_load(&io,&m,&slot)==AMR_OTA_OK);
        CHECK(m.state==AMR_OTA_CONFIRMED||m.state==AMR_OTA_STAGED);
        CHECK(!memcmp(app,f.app,512));
    }
}
static void test_finish_failure_trace(void)
{
    amr_ota_download_t d=setup(true);
    CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);
    CHECK(amr_ota_download_data(&d,42,1,0,payload,256)==AMR_UP_OK);
    CHECK(amr_ota_download_data(&d,42,2,256,payload+256,256)==AMR_UP_OK);
    f.nor[AMR_OTA_CANDIDATE-AMR_OTA_META_A+64+300]^=1;
    CHECK(amr_ota_download_finish(&d,42)==AMR_UP_BAD_IMAGE);
    CHECK(d.finish.phase==4&&d.finish.result==AMR_UP_BAD_IMAGE&&d.finish.bytes==512);
    CHECK(d.state==AMR_UP_FAILED);
    d=setup(true);CHECK(amr_ota_download_begin(&d,42,header)==AMR_UP_OK);f.allow=false;
    CHECK(amr_ota_download_finish(&d,42)==AMR_UP_GUARD);
    CHECK(d.finish.phase==4&&d.finish.result==AMR_UP_GUARD&&d.finish.bytes==0);
}
static void test_wire(void)
{
    uint8_t b[289];size_t used;amr_ota_frame_t out;
    amr_ota_frame_t frame={42,1,0,0,256,AMR_UP_DATA,payload};
    CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&used)&&used==288);
    CHECK(amr_ota_frame_decode(b,used,&out)&&out.session==42&&out.length==256&&!memcmp(out.payload,payload,256));
    for(size_t n=0;n<used;n++)CHECK(!amr_ota_frame_decode(b,n,&out));
    CHECK(!amr_ota_frame_decode(b,289,&out));b[33]^=1;CHECK(!amr_ota_frame_decode(b,used,&out));b[33]^=1;
    b[7]=1;put(b+28,amr_ota_crc32(b,28));CHECK(!amr_ota_frame_decode(b,used,&out));
    CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&used));b[5]=11;put(b+28,amr_ota_crc32(b,28));
    CHECK(!amr_ota_frame_decode(b,used,&out));
    frame.length=0;frame.payload=NULL;CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&used)&&used==32);
    CHECK(amr_ota_frame_decode(b,used,&out)&&out.length==0);
    frame.length=257;CHECK(!amr_ota_frame_encode(&frame,b,sizeof b,&used));
}
int main(void)
{test_success();test_rejection();test_lifecycle();test_io_failures();test_finish_failure_trace();test_wire();printf("ota_download: %u checks passed\n",checks);return 0;}
