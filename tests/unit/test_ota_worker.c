#include "ota_worker.h"
#include "../../app/ota_tcp_board.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"line %d\n",__LINE__);exit(1);}}while(0)
typedef struct {uintptr_t task;bool locked,gate,prepared;unsigned takes,gives,prepares;uint32_t now;} env_t;
static bool lock(void *c){env_t *e=c;e->takes++;if(e->locked)return false;e->locked=true;return true;}
static void unlock(void *c){env_t *e=c;CHECK(e->locked);e->locked=false;e->gives++;}
static uintptr_t owner(void *c){return ((env_t *)c)->task;}
static bool gate(void *c){return ((env_t *)c)->gate;}
static bool prepare(void *c){env_t *e=c;CHECK(e->locked);e->prepares++;return e->prepared;}
static uint32_t millis(void *c){return ((env_t *)c)->now;}
static bool read_nor(void *c,uint32_t a,uint8_t *p,size_t n){(void)c;(void)a;(void)p;(void)n;CHECK(false);return false;}
static bool erase(void *c,uint32_t a){(void)c;(void)a;CHECK(false);return false;}
static bool write_nor(void *c,uint32_t a,const uint8_t *p,size_t n){(void)c;(void)a;(void)p;(void)n;CHECK(false);return false;}
static amr_ota_rc_t stage(void *c){(void)c;CHECK(false);return AMR_OTA_IO_ERROR;}
static bool snapshot(void *c,amr_ota_metadata_t *m)
{CHECK(((env_t *)c)->locked);memset(m,0,sizeof *m);m->state=AMR_OTA_CONFIRMED;return true;}
static bool emit(void *c,const uint8_t *p,size_t n){(void)c;CHECK(n==96&&p[6]==1);return true;}
static bool no_emit(void *c,const uint8_t *p,size_t n){(void)c;(void)p;(void)n;return false;}
int main(void)
{
    env_t e={1,false,false,true,0,0,0,0};
    amr_ota_worker_io_t io={0};io.context=&e;io.try_lock=lock;io.unlock=unlock;io.owner_id=owner;
    io.readonly_allowed=gate;io.prepare=prepare;io.idle_timeout_ms=30000;io.lease_timeout_ms=60000;
    io.download=(amr_ota_download_io_t){{&e,read_nor,erase,write_nor},&e,gate,millis,stage};
    io.protocol=(amr_ota_protocol_io_t){&e,snapshot,NULL,NULL,5000,false,NULL};
    amr_ota_worker_t w,other;CHECK(amr_ota_worker_init(&w,&io));CHECK(e.takes==0&&e.prepares==0);
    CHECK(!amr_ota_worker_open(&w)&&e.takes==0);
    e.gate=true;e.prepared=false;CHECK(!amr_ota_worker_open(&w)&&!e.locked&&e.gives==1);
    e.prepared=true;CHECK(amr_ota_worker_open(&w)&&e.locked);
    unsigned prepares=e.prepares;CHECK(!amr_ota_worker_open(&w)&&e.prepares==prepares);
    CHECK(amr_ota_worker_init(&other,&io));CHECK(!amr_ota_worker_open(&other)&&e.prepares==prepares);
    e.task=2;CHECK(!amr_ota_worker_close(&w)&&e.locked);CHECK(!amr_ota_worker_poll(&w)&&e.locked);
    e.task=1;uint8_t wire[32];size_t used;amr_ota_frame_t q={42,0,0,0,0,AMR_UP_QUERY,NULL};
    CHECK(amr_ota_frame_encode(&q,wire,sizeof wire,&used));
    CHECK(amr_ota_worker_feed(&w,wire,used,emit,NULL));
    e.gate=false;CHECK(!amr_ota_worker_poll(&w)&&!e.locked&&!w.active);
    e.gate=true;CHECK(amr_ota_worker_open(&w));
    CHECK(amr_ota_worker_feed(&w,wire,1,emit,NULL));e.now=5000;
    CHECK(!amr_ota_worker_poll(&w)&&!e.locked);
    CHECK(amr_ota_worker_open(&w));CHECK(!amr_ota_worker_feed(&w,wire,used,no_emit,NULL)&&!e.locked);
    CHECK(amr_ota_worker_open(&w));e.now+=59999;
    CHECK(amr_ota_worker_feed(&w,wire,used,emit,NULL));e.now++;
    CHECK(!amr_ota_worker_poll(&w)&&!e.locked); /* QUERY never extends lease */
    /* Exercise the real lab budget beyond the previous 120s cutoff, including
     * uint32 clock wrap. A last-millisecond request must not renew the lease. */
    io.lease_timeout_ms=AMR_OTA_TCP_UPLOAD_LEASE_MS;
    io.idle_timeout_ms=AMR_OTA_TCP_IDLE_MS;
    CHECK(amr_ota_worker_init(&w,&io));
    e.now=UINT32_MAX-100000u;uint32_t began=e.now;
    CHECK(amr_ota_worker_open(&w));
    e.now=began+120001u;CHECK(amr_ota_worker_feed(&w,wire,used,emit,NULL));
    e.now=began+299999u;CHECK(amr_ota_worker_feed(&w,wire,used,emit,NULL));
    e.now=began+300000u;CHECK(!amr_ota_worker_poll(&w)&&!e.locked&&!w.active);
    CHECK(amr_ota_worker_open(&w));e.now+=1000u;e.gate=false;
    CHECK(!amr_ota_worker_poll(&w)&&!e.locked); /* 300s never bypasses gate loss */
    e.gate=true;
    e.task=0;unsigned takes=e.takes;CHECK(!amr_ota_worker_open(&w)&&e.takes==takes);
    puts("ota_worker: lease, competing owner, wrong task, gate loss, timeout and TX failure passed");return 0;
}
