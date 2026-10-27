#include "ota_boot.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"%d: %s\n",__LINE__,#x); exit(1); } } while (0)
typedef struct {
    uint8_t nor[0x200000], app[AMR_OTA_APP_SIZE];
    unsigned calls, fail_at, erases, feeds;
} model_t;
static model_t live, saved, trial_saved;
static amr_ota_image_t old_image, new_image;
static bool fault(model_t *m) { return ++m->calls == m->fail_at; }
static size_t nor_pos(uint32_t a, size_t n)
{
    CHECK(n <= UINT32_MAX && amr_ota_range_contains(AMR_OTA_META_A, 0x200000, a, (uint32_t)n));
    return a - AMR_OTA_META_A;
}
static bool nr(void *p, uint32_t a, uint8_t *b, size_t n)
{ model_t *m=p;size_t pos=nor_pos(a,n);if(fault(m))return false;memcpy(b,m->nor+pos,n);return true; }
static bool ne(void *p, uint32_t a)
{
    model_t *m=p;size_t pos=nor_pos(a,4096);CHECK(!(a&4095));bool bad=fault(m);
    memset(m->nor+pos,0xFF,bad?2048:4096);return !bad;
}
static bool np(void *p,uint32_t a,const uint8_t *b,size_t n)
{
    model_t *m=p;size_t pos=nor_pos(a,n);CHECK(n<=256&&(a&255u)+n<=256);
    bool bad=fault(m);size_t count=bad?n/2:n;
    for(size_t i=0;i<count;++i){CHECK((m->nor[pos+i]&b[i])==b[i]);m->nor[pos+i]&=b[i];}return !bad;
}
static bool ar(void *p,uint32_t a,uint8_t *b,size_t n)
{
    model_t *m=p;CHECK(n<=256&&amr_ota_range_contains(AMR_OTA_APP_BASE,AMR_OTA_APP_SIZE,a,(uint32_t)n));
    if(fault(m))return false;
    memcpy(b,m->app+a-AMR_OTA_APP_BASE,n);return true;
}
static bool ae(void *p)
{
    model_t *m=p;amr_ota_metadata_t a,b;bool av=amr_ota_metadata_decode(m->nor,&a)==AMR_OTA_OK;
    bool bv=amr_ota_metadata_decode(m->nor+4096,&b)==AMR_OTA_OK;
    CHECK(av||bv);amr_ota_metadata_t latest=(!av||(bv&&b.generation>a.generation))?b:a;
    CHECK(latest.state==AMR_OTA_INSTALLING||latest.state==AMR_OTA_RESTORING);
    CHECK(amr_ota_image_check(&latest.rollback,m->nor+AMR_OTA_ROLLBACK-AMR_OTA_META_A,latest.rollback.size));
    bool bad=fault(m);memset(m->app,0xFF,bad?AMR_OTA_APP_SIZE/2:AMR_OTA_APP_SIZE);m->erases++;return !bad;
}
static bool ap(void *p,uint32_t a,const uint8_t *b,size_t n)
{
    model_t *m=p;CHECK(n<=256&&amr_ota_range_contains(AMR_OTA_APP_BASE,AMR_OTA_APP_SIZE,a,(uint32_t)n));
    bool bad=fault(m);size_t count=bad?n/2:n;
    for(size_t i=0;i<count;++i){size_t pos=a-AMR_OTA_APP_BASE+i;CHECK((m->app[pos]&b[i])==b[i]);m->app[pos]&=b[i];}return !bad;
}
static void feed(void *p){((model_t *)p)->feeds++;}
static amr_ota_boot_io_t io_for(model_t *m)
{ amr_ota_boot_io_t io={{m,nr,ne,np},m,ar,ae,ap,feed};return io; }
static void put32(uint8_t *p,uint32_t v){for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(v>>(8*i));}
static amr_ota_image_t make_image(uint8_t *b,unsigned size,unsigned version)
{
    memset(b,(int)version,size);put32(b,AMR_OTA_HANDOFF_BASE);put32(b+4,AMR_OTA_APP_BASE+257);
    amr_ota_image_t img={size,amr_ota_crc32(b,size),version,401,AMR_OTA_APP_BASE};return img;
}
static void prepare(void)
{
    memset(&live,0,sizeof live);memset(live.nor,0xFF,sizeof live.nor);memset(live.app,0xFF,sizeof live.app);
    old_image=make_image(live.app,1024,1);
    size_t pos=AMR_OTA_CANDIDATE-AMR_OTA_META_A;
    new_image=make_image(live.nor+pos+64,1536,2);
    uint8_t *h=live.nor+pos;memset(h,0,64);memcpy(h,"AMR1",4);put32(h+4,0x00400001);
    put32(h+8,AMR_OTA_BOARD_CLASS);put32(h+12,AMR_OTA_BOOT_ABI);put32(h+16,401);put32(h+20,AMR_OTA_APP_BASE);
    put32(h+24,new_image.size);put32(h+28,new_image.crc32);put32(h+32,2);put32(h+36,1);
    put32(h+60,amr_ota_crc32(h,60));
    amr_ota_boot_io_t io=io_for(&live);
    CHECK(amr_ota_boot_run(&io,true).error==AMR_OTA_EMPTY);
    CHECK(amr_ota_boot_initialize(&io,&old_image)==AMR_OTA_OK);
    CHECK(amr_ota_boot_initialize(&io,&old_image)==AMR_OTA_CONFLICT);
    CHECK(amr_ota_boot_stage(&io,false)==AMR_OTA_AUTH_REQUIRED);
    CHECK(amr_ota_boot_stage(&io,true)==AMR_OTA_OK);
    live.calls=0;live.erases=0;live.feeds=0;saved=live;
}
static void valid_boot(amr_ota_boot_result_t r)
{
    CHECK(r.error==AMR_OTA_OK);
    CHECK(r.action==AMR_OTA_BOOT_ACTIVE||r.action==AMR_OTA_BOOT_TRIAL);
    CHECK(amr_ota_image_check(r.action==AMR_OTA_BOOT_TRIAL?&new_image:&old_image,
                             live.app,r.action==AMR_OTA_BOOT_TRIAL?new_image.size:old_image.size));
}
int main(void)
{
    prepare();amr_ota_boot_io_t io=io_for(&live);
    amr_ota_boot_result_t r=amr_ota_boot_run(&io,true);valid_boot(r);CHECK(r.action==AMR_OTA_BOOT_TRIAL);
    unsigned install_calls=live.calls;trial_saved=live;
    amr_ota_metadata_t metadata;unsigned slot;
    CHECK(amr_ota_metadata_load(&io.nor,&metadata,&slot)==AMR_OTA_OK);
    amr_ota_handoff_t h={AMR_OTA_HANDOFF_TRIAL,17,metadata.generation,new_image,123,true};
    amr_ota_confirm_request_t request={17,metadata.generation,new_image.crc32,new_image.version,1000,2000};
    CHECK(amr_ota_boot_accept_request(&io,&h,&request,false,true)==AMR_OTA_INVALID);
    CHECK(amr_ota_boot_accept_request(&io,&h,&request,true,false)==AMR_OTA_AUTH_REQUIRED);
    ++request.epoch;CHECK(amr_ota_boot_accept_request(&io,&h,&request,true,true)==AMR_OTA_INVALID);--request.epoch;
    live.calls=0;
    CHECK(amr_ota_boot_accept_request(&io,&h,&request,true,true)==AMR_OTA_OK);
    unsigned confirm_calls=live.calls;
    CHECK(amr_ota_boot_accept_request(&io,&h,&request,true,true)==AMR_OTA_INVALID);
    r=amr_ota_boot_run(&io,true);CHECK(r.action==AMR_OTA_BOOT_ACTIVE&&r.error==AMR_OTA_OK);
    CHECK(amr_ota_image_check(&new_image,live.app,new_image.size));
    live=trial_saved;live.calls=0;r=amr_ota_boot_run(&io,true);valid_boot(r);CHECK(r.action==AMR_OTA_BOOT_ACTIVE);
    unsigned restore_calls=live.calls;
    for(unsigned fail=1;fail<=confirm_calls;++fail){
        live=trial_saved;live.calls=0;live.fail_at=fail;
        CHECK(amr_ota_boot_accept_request(&io,&h,&request,true,true)!=AMR_OTA_OK);
        live.fail_at=0;live.calls=0;r=amr_ota_boot_run(&io,true);
        CHECK(r.error==AMR_OTA_OK&&r.action==AMR_OTA_BOOT_ACTIVE);
        CHECK(amr_ota_image_check(&old_image,live.app,old_image.size)||amr_ota_image_check(&new_image,live.app,new_image.size));
    }
    for(unsigned mode=0;mode<2;++mode){
        unsigned calls=mode?restore_calls:install_calls;
        for(unsigned fail=1;fail<=calls;++fail){
            live=mode?trial_saved:saved;live.calls=0;live.fail_at=fail;
            r=amr_ota_boot_run(&io,true);CHECK(r.action==AMR_OTA_MAINTENANCE);
            live.fail_at=0;live.calls=0;r=amr_ota_boot_run(&io,true);valid_boot(r);
            if(r.action==AMR_OTA_BOOT_TRIAL){r=amr_ota_boot_run(&io,true);valid_boot(r);}
            CHECK(amr_ota_image_check(&old_image,live.app,old_image.size));
        }
    }
    live=saved;r=amr_ota_boot_run(&io,false);valid_boot(r);CHECK(live.erases==0);
    live=trial_saved;r=amr_ota_boot_run(&io,false);valid_boot(r);CHECK(r.action==AMR_OTA_BOOT_ACTIVE);
    live=saved;live.nor[AMR_OTA_CANDIDATE-AMR_OTA_META_A+100]^=1;
    r=amr_ota_boot_run(&io,true);valid_boot(r);CHECK(live.erases==0);
    live=trial_saved;live.nor[AMR_OTA_ROLLBACK-AMR_OTA_META_A+100]^=1;
    r=amr_ota_boot_run(&io,true);CHECK(r.action==AMR_OTA_MAINTENANCE);
    live=trial_saved;live.app[100]^=1;CHECK(amr_ota_boot_confirm(&io)==AMR_OTA_CORRUPT);
    r=amr_ota_boot_run(&io,true);valid_boot(r);
    printf("Boot executor: %u install, %u restore, %u confirmation IO fault points recovered; backup and request gates PASS\n",install_calls,restore_calls,confirm_calls);
    return 0;
}
