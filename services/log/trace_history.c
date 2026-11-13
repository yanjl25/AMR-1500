#include "trace_history.h"
#include "critical.h"
#include <string.h>

typedef struct { uint16_t length;uint8_t bytes[96]; } entry_t;
/* Retained journal is a separate NOLOAD CCM section. Boot/application BSS
 * initialization must not touch it. No DMA or backup-SRAM ownership conflict. */
typedef struct {uint32_t magic,generation,counter,pending,overflow;uint16_t length;
    uint8_t packet[416];uint32_t crc,committed;} retained_t;
_Static_assert(sizeof(retained_t)==448,"Journal v1 layout changed; migrate/version explicitly");
#if defined(__arm__) || defined(__thumb__)
__attribute__((section(".trace_retained"),aligned(8),used))
#endif
static volatile retained_t retained[2];
static entry_t ring[64];
static uint32_t write_count,read_count,overwritten,sequence,last_us;
static uint64_t boot,extended_us;
static bool initialized,have_time,fault_turn;
static unsigned active_slot;

static uint32_t crc32(const uint8_t *p,size_t n)
{uint32_t c=UINT32_MAX;for(size_t i=0;i<n;i++){c^=p[i];for(unsigned b=0;b<8;b++)c=(c>>1)^((0u-(c&1u))&UINT32_C(0xedb88320));}return ~c;}
static void put(uint8_t *p,uint64_t x,unsigned n)
{for(unsigned i=0;i<n;i++){p[i]=(uint8_t)x;x>>=8;}}
static uint64_t get(const uint8_t *p,unsigned n)
{uint64_t x=0;for(unsigned i=0;i<n;i++){x|=(uint64_t)p[i]<<(8*i);}return x;}
static bool valid(unsigned i)
{retained_t c=retained[i];return c.magic==UINT32_C(0x31524854)&&c.committed==UINT32_C(0x54494d43)&&
 c.length<=sizeof(c.packet)&&c.crc==crc32((const uint8_t*)&c,offsetof(retained_t,crc));}
static void commit(retained_t *c)
{
    unsigned next=active_slot^1u;
    c->magic=UINT32_C(0x31524854);c->generation++;c->committed=0;
    c->crc=crc32((const uint8_t*)c,offsetof(retained_t,crc));
    retained[next].committed=0;
    const uint8_t *src=(const uint8_t*)c;volatile uint8_t *dst=(volatile uint8_t*)&retained[next];
    for(size_t i=0;i<offsetof(retained_t,committed);i++){dst[i]=src[i];}
    __sync_synchronize();retained[next].committed=UINT32_C(0x54494d43);__sync_synchronize();active_slot=next;
}
static uint16_t packet(uint8_t *out,uint8_t kind,const void *payload,uint16_t n,uint32_t now)
{
    uint64_t event_time;
    if(!have_time){extended_us=now;last_us=now;have_time=true;}
    const uint32_t forward=(uint32_t)(now-last_us);
    if(forward<=INT32_MAX){extended_us+=forward;last_us=now;event_time=extended_us;}
    else{const uint32_t back=(uint32_t)(last_us-now);event_time=extended_us>=back?extended_us-back:0;}
    memcpy(out,"ATRC",4);out[4]=1;out[5]=kind;put(out+6,n,2);put(out+8,boot,8);
    put(out+16,++sequence,4);put(out+20,event_time,8);
    if(n && payload!=out+28)memcpy(out+28,payload,n);
    put(out+28+n,crc32(out,28+n),4);return (uint16_t)(32+n);
}
void amr_trace_init(uint32_t device_hash,uint32_t reset_cause,uint32_t cold_nonce)
{
    amr_critical_enter();
    const bool a=valid(0),b=valid(1);
    active_slot=b&&(!a||(int32_t)(retained[1].generation-retained[0].generation)>0)?1u:0u;
    retained_t c={0};if(a||b)c=retained[active_slot];else c.counter=cold_nonce;
    if(++c.counter==0)c.counter=1;
    commit(&c);boot=((uint64_t)device_hash<<32)|c.counter;
    write_count=read_count=overwritten=sequence=last_us=0;extended_us=0;have_time=false;
    initialized=true;fault_turn=true;memset(ring,0,sizeof(ring));
    const uint32_t info[2]={reset_cause,(a||b)?1u:(cold_nonce?2u:0u)};
    amr_critical_exit();amr_trace_record(AMR_TRACE_BOOT,info,sizeof(info),0);
}
uint64_t amr_trace_boot_id(void)
{amr_critical_enter();uint64_t v=boot;amr_critical_exit();return v;}
void amr_trace_record(uint8_t kind,const void *p,uint16_t n,uint32_t now)
{
    if(!initialized||n>64||(n&&!p))return;
    amr_critical_enter();
    if(write_count-read_count>=64){read_count++;overwritten++;}
    entry_t *e=&ring[write_count%64];e->length=packet(e->bytes,kind,p,n,now);write_count++;
    amr_critical_exit();
}
static void freeze_unlocked(uint8_t kind,const void *p,uint16_t n,uint32_t now)
{
    if(!initialized||n>376||(n&&!p)||kind<AMR_TRACE_DISCONNECT||kind>AMR_TRACE_FAULT)return;
    retained_t c=retained[active_slot];
    if(c.pending){
        /* Preserve first packet, but make subsequent unretained faults visible.
         * This also works in CPU trap: caller excludes all IRQ/task writers. */
        if(c.overflow!=UINT32_MAX)c.overflow++;
        commit(&c);
        const uint32_t loss[3]={0x0f01u,kind,c.overflow};
        if(write_count-read_count>=64){read_count++;overwritten++;}
        entry_t *e=&ring[write_count%64];e->length=packet(e->bytes,AMR_TRACE_EVENT,loss,sizeof(loss),now);write_count++;
        return;
    }
    const entry_t *sample=NULL,*environment=NULL;
    for(uint32_t back=0;back<write_count&&back<64;back++){
        const entry_t *e=&ring[(write_count-1-back)%64];
        if(!sample && e->bytes[5]==AMR_TRACE_SAMPLE)sample=e;
        if(!environment && e->bytes[5]==AMR_TRACE_ENVIRONMENT)environment=e;
        if(sample&&environment)break;
    }
    memset(c.packet,0,sizeof(c.packet));
    const uint16_t sample_len=sample&&8u+n+sample->length<=384u?sample->length:0;
    const uint16_t env_len=environment&&8u+n+sample_len+environment->length<=384u?environment->length:0;
    put(c.packet+28,n,2);put(c.packet+30,sample_len,2);put(c.packet+32,env_len,2);
    if(n)memcpy(c.packet+36,p,n);
    if(sample_len)memcpy(c.packet+36+n,sample->bytes,sample_len);
    if(env_len)memcpy(c.packet+36+n+sample_len,environment->bytes,env_len);
    c.length=packet(c.packet,kind,c.packet+28,(uint16_t)(8+n+sample_len+env_len),now);
    c.pending=1;commit(&c);fault_turn=true;
}
void amr_trace_freeze(uint8_t kind,const void *p,uint16_t n,uint32_t now)
{amr_critical_enter();freeze_unlocked(kind,p,n,now);amr_critical_exit();}
void amr_trace_cpu_fault(const uint32_t registers[5])
{freeze_unlocked(AMR_TRACE_CPU,registers,20,last_us);}
bool amr_trace_next(uint8_t out[AMR_TRACE_TX_MAX],size_t *length)
{
    if(!out||!length||!initialized)return false;
    amr_critical_enter();retained_t c=retained[active_slot];
    if(c.pending&&(fault_turn||read_count==write_count)){
        memcpy(out,c.packet,c.length);*length=c.length;fault_turn=false;amr_critical_exit();return true;
    }
    fault_turn=true;
    if(read_count==write_count){amr_critical_exit();return false;}
    memcpy(out,"ATB1",4);size_t at=6;unsigned count=0;
    while(read_count!=write_count&&count<5){
        entry_t *e=&ring[read_count%64];put(out+at,e->length,2);at+=2;
        memcpy(out+at,e->bytes,e->length);at+=e->length;read_count++;count++;
    }
    put(out+4,count,2);*length=at;amr_critical_exit();return true;
}
bool amr_trace_ack(uint64_t identity,uint32_t seq)
{
    amr_critical_enter();retained_t c=retained[active_slot];
    bool ok=c.pending&&get(c.packet+8,8)==identity&&get(c.packet+16,4)==seq;
    if(ok){c.pending=0;commit(&c);}amr_critical_exit();return ok;
}
void amr_trace_reconnect(void)
{amr_critical_enter();read_count=write_count>64?write_count-64:0;fault_turn=true;amr_critical_exit();}
uint32_t amr_trace_overwritten(void)
{amr_critical_enter();uint32_t n=overwritten;amr_critical_exit();return n;}
#ifdef AMR_TRACE_TESTING
void amr_trace_test_damage_latest(bool torn)
{if(torn)retained[active_slot].committed=0;else retained[active_slot].crc^=1;}
#endif
