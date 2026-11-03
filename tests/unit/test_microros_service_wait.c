#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
typedef int rcl_ret_t;
enum {RCL_RET_OK=0,RCL_RET_ERROR=1,RCL_RET_TIMEOUT=2};
typedef struct {unsigned id;} rcl_service_t;
typedef struct {
    size_t size_of_subscriptions,size_of_guard_conditions,size_of_timers;
    size_t size_of_clients,size_of_events,size_of_services;
    const rcl_service_t **services;
} rcl_wait_set_t;
static const rcl_service_t *slots[2];
static bool queued[2];
static unsigned added,takes,stage,fail_stage,resize_calls;
static rcl_ret_t rcl_wait_set_resize(rcl_wait_set_t *s,size_t sub,size_t guard,
    size_t timer,size_t client,size_t service,size_t event)
{
    assert(sub==3 && guard==1 && timer==0 && client==0 && event==0 && service==2);
    s->size_of_services=service;++resize_calls;return RCL_RET_OK;
}
static rcl_ret_t rcl_wait_set_clear(rcl_wait_set_t *s)
{
    stage=1;added=0;s->services[0]=s->services[1]=NULL;
    return fail_stage==stage?RCL_RET_ERROR:RCL_RET_OK;
}
static rcl_ret_t rcl_wait_set_add_service(rcl_wait_set_t *s,const rcl_service_t *v,size_t *index)
{
    ++stage;if(fail_stage==stage){return RCL_RET_ERROR;}
    assert(added<2);*index=added;s->services[added++]=v;return RCL_RET_OK;
}
static rcl_ret_t rcl_wait(rcl_wait_set_t *s,int64_t timeout)
{
    ++stage;assert(timeout==0 && added==2);
    if(fail_stage==stage){return RCL_RET_ERROR;}
    for(unsigned i=0;i<2;i++){if(!queued[i]){s->services[i]=NULL;}}
    return queued[0] || queued[1]?RCL_RET_OK:RCL_RET_TIMEOUT;
}
/* The actual Humble micro-RMW returns ERROR (not TAKE_FAILED) on an empty
 * Service queue. This fake deliberately reproduces that troublesome contract. */
static rcl_ret_t sdk_take(unsigned id)
{++takes;if(!queued[id]){return RCL_RET_ERROR;}queued[id]=false;return RCL_RET_OK;}
#include "../../app/microros_service_wait.h"
int main(void)
{
    rcl_service_t emergency={0},reset={1};
    rcl_wait_set_t set={.size_of_subscriptions=3,.size_of_guard_conditions=1,.services=slots};
    assert(sdk_take(0)==RCL_RET_ERROR);takes=0;
    assert(amr_service_wait_reserve(&set)==RCL_RET_OK);
    for(unsigned n=0;n<10000;n++){
        bool a=true,b=true;
        assert(amr_service_wait_ready(&set,&emergency,&reset,&a,&b)==RCL_RET_OK);
        assert(!a && !b);
        if(a){assert(sdk_take(0)==RCL_RET_OK);}if(b){assert(sdk_take(1)==RCL_RET_OK);}
    }
    assert(takes==0 && resize_calls==1);
    for(unsigned mask=1;mask<4;mask++){
        queued[0]=(mask&1)!=0;queued[1]=(mask&2)!=0;bool a=false,b=false;
        assert(amr_service_wait_ready(&set,&emergency,&reset,&a,&b)==RCL_RET_OK);
        assert(a==queued[0] && b==queued[1]);
        if(a){assert(sdk_take(0)==RCL_RET_OK);}if(b){assert(sdk_take(1)==RCL_RET_OK);}
    }
    for(fail_stage=1;fail_stage<=4;fail_stage++){
        bool a=true,b=true;
        assert(amr_service_wait_ready(&set,&emergency,&reset,&a,&b)==RCL_RET_ERROR);
        assert(!a && !b);
    }
    puts("service wait: 10000 idle polls, real SDK empty-error contract, both queues and genuine errors PASS");
    return 0;
}
