#include "trace_history.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
extern void amr_trace_test_damage_latest(bool torn);
static uint64_t get(const uint8_t *p,unsigned n)
{uint64_t r=0;for(unsigned i=0;i<n;i++)r|=(uint64_t)p[i]<<(8*i);return r;}
int main(int argc,char **argv)
{
    uint8_t out[AMR_TRACE_TX_MAX];size_t len;uint32_t words[5]={1,2,3,4,5};
    if(argc==2 && strcmp(argv[1],"--packet")==0){
        uint32_t state[16]={1,2,3,4,5};uint32_t env[8]={48000,100,500,25000,0,7,123,1};
        amr_trace_init(123,4,567);
        amr_trace_record(AMR_TRACE_SAMPLE,state,sizeof(state),100);
        amr_trace_record(AMR_TRACE_ENVIRONMENT,env,sizeof(env),101);
        amr_trace_freeze(AMR_TRACE_DISCONNECT,words,sizeof(words),102);
        assert(amr_trace_next(out,&len));
        for(size_t i=0;i<len;i++)printf("%02x",out[i]);
        puts("");return 0;
    }
    amr_trace_init(123,4,567);uint64_t first=amr_trace_boot_id();
    assert(amr_trace_next(out,&len)&&memcmp(out,"ATB1",4)==0);
    amr_trace_freeze(AMR_TRACE_DISCONNECT,words,20,100);
    assert(amr_trace_next(out,&len)&&out[5]==AMR_TRACE_DISCONNECT&&len==60);
    const uint32_t seq=(uint32_t)get(out+16,4);assert(get(out+8,8)==first);
    uint8_t frozen[416];memcpy(frozen,out,len);
    amr_trace_freeze(AMR_TRACE_WATCHDOG,words,20,200);
    assert(amr_trace_next(out,&len)&&memcmp(out,"ATB1",4)==0); /* lost later fault count */
    assert(amr_trace_next(out,&len)&&memcmp(out,frozen,len)==0);
    assert(!amr_trace_ack(first+1,seq)&&!amr_trace_ack(first,seq+1));
    amr_trace_init(123,16,789);assert(amr_trace_boot_id()!=first);
    assert(amr_trace_next(out,&len)&&memcmp(out,frozen,len)==0);
    assert(amr_trace_ack(first,seq));assert(!amr_trace_ack(first,seq));
    for(unsigned i=0;i<200;i++)amr_trace_record(AMR_TRACE_SAMPLE,words,20,i*100000);
    assert(amr_trace_overwritten()>0);
    while(amr_trace_next(out,&len)){assert(len<=AMR_TRACE_TX_MAX&&get(out+4,2)<=5);}
    amr_trace_reconnect();assert(amr_trace_next(out,&len));
    amr_trace_init(123,4,567);while(amr_trace_next(out,&len)){}
    amr_trace_record(AMR_TRACE_EVENT,words,20,INT32_MAX);
    amr_trace_record(AMR_TRACE_EVENT,words,20,UINT32_MAX-10);
    amr_trace_record(AMR_TRACE_EVENT,words,20,10);
    amr_trace_record(AMR_TRACE_EVENT,words,20,8); /* preempted source clock */
    assert(amr_trace_next(out,&len));
    /* Each record 52 bytes + length2, first begins at8. */
    assert(get(out+8+108+20,8)==UINT64_C(4294967306));
    assert(get(out+8+162+20,8)==UINT64_C(4294967304));
    amr_trace_cpu_fault(words);assert(amr_trace_next(out,&len)&&out[5]==AMR_TRACE_CPU);
    memcpy(frozen,out,len);
    amr_trace_init(123,4,999);amr_trace_test_damage_latest(false);
    amr_trace_init(123,4,999);assert(amr_trace_next(out,&len)&&memcmp(frozen,out,len)==0);
    amr_trace_init(123,4,999);amr_trace_test_damage_latest(true);
    amr_trace_init(123,4,999);assert(amr_trace_next(out,&len)&&memcmp(frozen,out,len)==0);
    puts("trace: bounded replay, immutable reset evidence, exact ACK, overflow, wrap and preemption PASS");
    return 0;
}
