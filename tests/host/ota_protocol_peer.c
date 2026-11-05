/* Host-only real C protocol peer. Never built into target firmware. */
#include "ota_protocol.h"
#include "ota_boot.h"
#include "ota_maintenance.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"check failed at line %d\n",__LINE__); abort(); } } while (0)
static uint8_t nor[AMR_OTA_END-AMR_OTA_META_A],app[512];
static amr_ota_download_t download;
static amr_ota_protocol_t protocol;
static unsigned resets, responses;
static unsigned candidate_programs, candidate_program_bytes, metadata_read_bytes;
static uint32_t now_ms=100;
static bool allow_reboot=true;
static bool maintenance_model,read_admitted=true;
static amr_ota_maintenance_t maintenance;
static uint8_t last_response[96];
static uint32_t get32(const uint8_t *p)
{return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
static void put32(uint8_t *p,uint32_t v)
{for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
static size_t pos(uint32_t a,size_t n)
{CHECK(n<=UINT32_MAX&&amr_ota_range_contains(AMR_OTA_META_A,sizeof nor,a,(uint32_t)n));return a-AMR_OTA_META_A;}
static bool read_nor(void *c,uint32_t a,uint8_t *p,size_t n)
{(void)c;if(a>=AMR_OTA_META_A&&a<AMR_OTA_CANDIDATE)metadata_read_bytes+=(unsigned)n;
 memcpy(p,nor+pos(a,n),n);return true;}
static bool erase_nor(void *c,uint32_t a)
{(void)c;CHECK(!(a&4095));
 if(maintenance_model)CHECK(amr_ota_maintenance_write_allowed(&maintenance,now_ms)&&
     amr_ota_range_contains(AMR_OTA_CANDIDATE,AMR_OTA_ROLLBACK-AMR_OTA_CANDIDATE,a,4096));
 memset(nor+pos(a,4096),255,4096);return true;}
static bool write_nor(void *c,uint32_t a,const uint8_t *p,size_t n)
{
    (void)c;CHECK(n&&((a&255)+n<=256));size_t offset=pos(a,n);
    if(a>=AMR_OTA_CANDIDATE&&a<AMR_OTA_ROLLBACK){candidate_programs++;candidate_program_bytes+=(unsigned)n;}
    if(maintenance_model)CHECK(amr_ota_maintenance_write_allowed(&maintenance,now_ms)&&
        amr_ota_range_contains(AMR_OTA_CANDIDATE,AMR_OTA_ROLLBACK-AMR_OTA_CANDIDATE,a,(uint32_t)n));
    for(size_t i=0;i<n;i++){CHECK((nor[offset+i]&p[i])==p[i]);nor[offset+i]&=p[i];}
    return true;
}
static amr_ota_io_t nor_io(void)
{amr_ota_io_t io={NULL,read_nor,erase_nor,write_nor};return io;}
static bool snapshot(void *c,amr_ota_metadata_t *m)
{(void)c;unsigned slot;amr_ota_io_t io=nor_io();return amr_ota_metadata_load(&io,m,&slot)==AMR_OTA_OK;}
static bool permitted(void *c)
{amr_ota_metadata_t m;return snapshot(c,&m)&&m.state==AMR_OTA_CONFIRMED;}
static uint32_t millis(void *c){(void)c;return now_ms;}
static bool read_app(void *c,uint32_t a,uint8_t *p,size_t n)
{(void)c;CHECK(amr_ota_range_contains(AMR_OTA_APP_BASE,sizeof app,a,(uint32_t)n));memcpy(p,app+a-AMR_OTA_APP_BASE,n);return true;}
static bool forbidden_erase(void *c){(void)c;abort();return false;}
static bool forbidden_program(void *c,uint32_t a,const uint8_t *p,size_t n)
{(void)c;(void)a;(void)p;(void)n;abort();return false;}
static void feed(void *c){(void)c;}
static amr_ota_rc_t stage(void *c)
{
    (void)c;amr_ota_boot_io_t io={nor_io(),NULL,read_app,forbidden_erase,forbidden_program,feed};
    return amr_ota_boot_stage(&io,true);
}
static bool reboot_allowed(void *c,const amr_ota_image_t *image)
{(void)c;(void)image;return allow_reboot; /* HOST MODEL ONLY; no target safety claim. */}
static void reset(void *c){(void)c;resets++;}
/* HOST MODEL ONLY: observations are generated here, never a target adapter. */
static void observe(void)
{
    amr_ota_maintenance_input_t in={.now_ms=now_ms,.fresh=true,.physical_estop=true,
        .stationary=true,.holding=true,.zero_targets=true,.charging_known=true,.confirmed_application=true};
    amr_ota_maintenance_observe(&maintenance,&in);
}
static bool m_enter(void *c,uint32_t s)
{(void)c;return !amr_ota_maintenance_enter(&maintenance,s,now_ms);}
static bool m_exit(void *c,uint32_t s)
{(void)c;return !amr_ota_maintenance_exit(&maintenance,s,now_ms,true);}
static void m_status(void *c,uint32_t w[12])
{(void)c;memset(w,0,48);w[0]=maintenance.state;w[1]=maintenance.reason;w[2]=maintenance.epoch;
 w[3]=maintenance.owner_session;w[4]=maintenance.eligible;w[5]=maintenance.busy;
 w[6]=maintenance.state==AMR_MAINT_RECOVERY;w[8]=maintenance.accepted;w[9]=maintenance.rejected;w[10]=maintenance.stamp_ms;}
static bool m_read(void *c){(void)c;return read_admitted;}
static bool m_begin(void *c,uint32_t s)
{(void)c;return read_admitted&&amr_ota_maintenance_begin_io(&maintenance,s,now_ms);}
static void m_end(void *c,bool ok){(void)c;amr_ota_maintenance_end_io(&maintenance,ok);}
static void m_lost(void *c,uint32_t s){(void)c;amr_ota_maintenance_lost(&maintenance,s);}
static const amr_ota_maintenance_ops_t maintenance_ops={m_enter,m_exit,m_status,m_read,m_begin,m_end,m_lost,false};
static void connection(void)
{
    amr_ota_protocol_io_t io={NULL,snapshot,reboot_allowed,reset,5000,false,NULL};
    if(maintenance_model){io.maintenance=&maintenance_ops;io.reset=NULL;io.reboot_allowed=NULL;}
    CHECK(amr_ota_protocol_init(&protocol,&download,&io));
}
static void initialize(void)
{
    maintenance_model=false;read_admitted=true;
    memset(nor,255,sizeof nor);memset(app,0,sizeof app);
    put32(app,AMR_OTA_HANDOFF_BASE);put32(app+4,AMR_OTA_APP_BASE+257);
    amr_ota_metadata_t m={0};m.state=AMR_OTA_CONFIRMED;
    m.active=(amr_ota_image_t){512,amr_ota_crc32(app,512),1,AMR_OTA_INTERFACE,AMR_OTA_APP_BASE};
    amr_ota_io_t io=nor_io();CHECK(amr_ota_metadata_store(&io,&m)==AMR_OTA_OK);
    amr_ota_download_io_t dio={io,NULL,permitted,millis,stage};
    CHECK(amr_ota_download_init(&download,&dio,true,30000));connection();
}
static void initialize_maintenance(void)
{
    initialize();maintenance_model=true;amr_ota_maintenance_init(&maintenance);
    for(unsigned i=0;i<=100;i++){observe();now_ms+=10;}
    observe();connection();
}
static bool emit(void *c,const uint8_t *p,size_t n)
{(void)c;return fwrite(p,1,n,stdout)==n&&fflush(stdout)==0;}
static bool capture(void *c,const uint8_t *p,size_t n)
{(void)c;CHECK(n<=sizeof last_response);memcpy(last_response,p,n);responses++;return true;}
static bool reject_emit(void *c,const uint8_t *p,size_t n)
{(void)c;(void)p;(void)n;return false;}
static void request(uint8_t opcode,uint32_t session,uint32_t sequence,const uint8_t *data,uint16_t n,uint32_t offset)
{
    uint8_t wire[288];size_t size;
    amr_ota_frame_t frame={session,sequence,offset,0,n,opcode,data};
    CHECK(amr_ota_frame_encode(&frame,wire,sizeof wire,&size));
    CHECK(amr_ota_protocol_feed(&protocol,wire,size,capture,NULL));
}
static void self_test(void)
{
    initialize();uint8_t b[576];size_t size;
    amr_ota_frame_t frame={99,0,0,0,0,AMR_UP_QUERY,NULL};
    CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&size));memcpy(b+size,b,size);
    for(size_t i=0;i<2*size;i++)CHECK(amr_ota_protocol_feed(&protocol,b+i,1,capture,NULL));
    CHECK(responses==2&&get32(last_response+32)==AMR_UP_OK&&get32(last_response+48)==AMR_OTA_CONFIRMED);
    CHECK(amr_ota_protocol_feed(&protocol,b,2*size,capture,NULL)&&responses==4);
    b[0]^=1;CHECK(!amr_ota_protocol_feed(&protocol,b,size,capture,NULL)&&protocol.closed);connection();b[0]^=1;
    CHECK(!amr_ota_protocol_feed(&protocol,b,size,reject_emit,NULL)&&protocol.closed);
    CHECK(protocol.reply_trace.phase==4&&protocol.reply_trace.result==AMR_UP_OK&&
          !protocol.reply_trace.emitted);connection();
    frame.flags=1;CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&size));
    CHECK(amr_ota_protocol_feed(&protocol,b,size,capture,NULL)&&get32(last_response+32)==AMR_UP_ARGUMENT);
    protocol.io.query_only=true;
    request(AMR_UP_QUERY,99,0,NULL,0,0);CHECK(get32(last_response+92)==1u);
    for(uint8_t op=1;op<=7;op++){
        if(op==AMR_UP_QUERY)continue;
        request(op,99,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD&&download.state==AMR_UP_IDLE);
    }
    protocol.io.query_only=false;
    /* Explicit pending reset still cannot execute if state changed before TX drain. */
    protocol.reset_pending=true;
    CHECK(!amr_ota_protocol_response_sent(&protocol)&&resets==0);
    protocol.reset_pending=true;amr_ota_protocol_disconnect(&protocol);
    CHECK(!amr_ota_protocol_response_sent(&protocol)&&resets==0);
    connection();now_ms=UINT32_MAX-100;
    frame.flags=0;CHECK(amr_ota_frame_encode(&frame,b,sizeof b,&size));
    CHECK(amr_ota_protocol_feed(&protocol,b,1,capture,NULL));now_ms+=4999;
    CHECK(amr_ota_protocol_poll(&protocol));now_ms++;
    CHECK(!amr_ota_protocol_poll(&protocol)&&protocol.closed);now_ms=100;connection();
    uint8_t payload[512],header[64]={0};memcpy(payload,app,sizeof payload);payload[100]=7;
    memcpy(header,"AMR1",4);put32(header+4,0x00400001);put32(header+8,AMR_OTA_BOARD_CLASS);
    put32(header+12,AMR_OTA_BOOT_ABI);put32(header+16,AMR_OTA_INTERFACE);put32(header+20,AMR_OTA_APP_BASE);
    put32(header+24,512);put32(header+28,amr_ota_crc32(payload,512));put32(header+32,7);put32(header+36,1);
    put32(header+60,amr_ota_crc32(header,60));
    /* Uncommitted uncertain stage can only be discarded by explicit BEGIN
     * after persistent CONFIRMED and the active-image maintenance guard. */
    download.state=AMR_UP_RECONCILE;
    request(AMR_UP_BEGIN,99,0,header,64,0);CHECK(get32(last_response+32)==AMR_UP_OK);
    request(AMR_UP_DATA,100,1,payload,256,0);CHECK(get32(last_response+32)==AMR_UP_STATE&&download.received==0);
    request(AMR_UP_DATA,99,1,payload,256,0);request(AMR_UP_DATA,99,2,payload+256,256,256);
    request(AMR_UP_FINISH,99,2,NULL,0,0);CHECK(download.state==AMR_UP_VERIFIED);
    CHECK(protocol.reply_trace.opcode==AMR_UP_FINISH&&protocol.reply_trace.phase==4&&
          protocol.reply_trace.result==AMR_UP_OK&&protocol.reply_trace.emitted);
    CHECK(download.finish.bytes==512&&download.finish.result==AMR_UP_OK);
    request(AMR_UP_STAGE,99,2,NULL,0,0);CHECK(download.state==AMR_UP_STAGED&&resets==0);
    download.state=AMR_UP_RECONCILE;
    request(AMR_UP_BEGIN,99,0,header,64,0);
    CHECK(get32(last_response+32)==AMR_UP_GUARD&&download.state==AMR_UP_RECONCILE);
    uint8_t image[20];put32(image,512);put32(image+4,amr_ota_crc32(payload,512));
    put32(image+8,8);put32(image+12,AMR_OTA_INTERFACE);put32(image+16,AMR_OTA_APP_BASE);
    request(AMR_UP_REBOOT,99,0,image,20,0);CHECK(get32(last_response+32)==AMR_UP_STATE&&!protocol.reset_pending);
    put32(image+8,7);request(AMR_UP_REBOOT,99,0,image,20,0);
    CHECK(protocol.reset_pending&&resets==0);allow_reboot=false;
    CHECK(!amr_ota_protocol_response_sent(&protocol)&&resets==0);
    allow_reboot=true;request(AMR_UP_REBOOT,99,0,image,20,0);
    CHECK(protocol.reset_pending&&resets==0);
    CHECK(amr_ota_protocol_response_sent(&protocol)&&resets==1&&protocol.closed);
    puts("ota_protocol: stream/session/deadline/real-stage/TX-drain reset and live recheck passed");
}
static void maintenance_test(void)
{
    initialize_maintenance();uint8_t metadata[8192],original[512];
    memcpy(metadata,nor,sizeof metadata);memcpy(original,app,sizeof original);
    request(AMR_UP_QUERY,99,0,NULL,0,0);CHECK(get32(last_response+92)==27u);
    request(AMR_UP_MAINTENANCE_STATUS,99,0,NULL,0,0);CHECK(get32(last_response+48)==AMR_MAINT_NORMAL);
    request(AMR_UP_BEGIN,99,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    request(AMR_UP_ENTER_MAINTENANCE,99,1,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_ARGUMENT);
    request(AMR_UP_ENTER_MAINTENANCE,99,0,NULL,0,0);CHECK(maintenance.state==AMR_MAINT_ACTIVE);
    request(AMR_UP_ENTER_MAINTENANCE,100,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    uint8_t payload[512],header[64]={0};memcpy(payload,app,sizeof payload);payload[100]=7;
    memcpy(header,"AMR1",4);put32(header+4,0x00400001);put32(header+8,AMR_OTA_BOARD_CLASS);
    put32(header+12,AMR_OTA_BOOT_ABI);put32(header+16,AMR_OTA_INTERFACE);put32(header+20,AMR_OTA_APP_BASE);
    put32(header+24,512);put32(header+28,amr_ota_crc32(payload,512));put32(header+32,7);put32(header+36,1);
    put32(header+60,amr_ota_crc32(header,60));
    request(AMR_UP_BEGIN,100,0,header,64,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    request(AMR_UP_BEGIN,99,0,header,64,0);CHECK(get32(last_response+32)==AMR_UP_OK);
    request(AMR_UP_DATA,99,1,payload,256,0);CHECK(get32(last_response+32)==AMR_UP_OK);
    request(AMR_UP_DATA,99,1,payload,256,0);CHECK(download.received==256); /* duplicate */
    request(AMR_UP_DATA,99,2,payload+256,256,256);CHECK(get32(last_response+32)==AMR_UP_OK);
    request(AMR_UP_FINISH,99,2,NULL,0,0);CHECK(download.state==AMR_UP_VERIFIED);
    request(AMR_UP_STAGE,99,2,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    request(AMR_UP_REBOOT,99,0,payload,20,0);CHECK(!protocol.reset_pending&&resets==0);
    CHECK(!memcmp(metadata,nor,sizeof metadata)&&!memcmp(original,app,sizeof app));
    request(AMR_UP_ABORT,99,2,NULL,0,0);CHECK(maintenance.state==AMR_MAINT_ACTIVE);
    amr_ota_protocol_disconnect(&protocol);CHECK(maintenance.state==AMR_MAINT_FAULT);
    connection();read_admitted=false;
    request(AMR_UP_MAINTENANCE_STATUS,100,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_OK);
    request(AMR_UP_QUERY,100,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    request(AMR_UP_EXIT_MAINTENANCE,99,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    read_admitted=true;request(AMR_UP_EXIT_MAINTENANCE,100,0,NULL,0,0);CHECK(get32(last_response+32)==AMR_UP_GUARD);
    request(AMR_UP_EXIT_MAINTENANCE,99,0,NULL,0,0);CHECK(maintenance.state==AMR_MAINT_RECOVERY&&protocol.close_after_response);
    CHECK(!amr_ota_protocol_poll(&protocol));amr_ota_protocol_disconnect(&protocol);
    CHECK(maintenance.state==AMR_MAINT_RECOVERY); /* disconnect never releases inhibit */
    initialize_maintenance();request(AMR_UP_ENTER_MAINTENANCE,99,0,NULL,0,0);
    request(AMR_UP_BEGIN,99,0,header,64,0);now_ms+=30000;
    CHECK(amr_ota_protocol_poll(&protocol)&&maintenance.state==AMR_MAINT_FAULT);
    puts("maintenance_protocol: candidate-only upload, ownership, gate, timeout, disconnect, explicit exit passed");
}
int main(int argc,char **argv)
{
    if(argc==2&&!strcmp(argv[1],"--self-test")){self_test();return 0;}
    if(argc==2&&!strcmp(argv[1],"--maintenance-self-test")){maintenance_test();return 0;}
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
#endif
    if(argc==2&&!strcmp(argv[1],"--maintenance"))initialize_maintenance();else initialize();
    uint8_t prefix[4],b[4096];
    while(fread(prefix,1,4,stdin)==4){
        uint32_t n=get32(prefix);
        if(n==UINT32_MAX){connection();continue;}
        if(!n){amr_ota_protocol_disconnect(&protocol);continue;}
        if(n>sizeof b||fread(b,1,n,stdin)!=n)return 2;
        if(maintenance_model){now_ms+=10;observe();}
        if(!amr_ota_protocol_feed(&protocol,b,n,emit,NULL))return 3;
        if(protocol.reset_pending){CHECK(amr_ota_protocol_response_sent(&protocol));}
    }
    fprintf(stderr,"{\"candidate_programs\":%u,\"candidate_program_bytes\":%u,\"metadata_read_bytes\":%u}\n",
            candidate_programs,candidate_program_bytes,metadata_read_bytes);
    return ferror(stdin)?4:0;
}
