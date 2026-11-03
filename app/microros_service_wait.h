#ifndef AMR_MICROROS_SERVICE_WAIT_H
#define AMR_MICROROS_SERVICE_WAIT_H
/* Include RCL wait/service types first. One task owns both the executor and
 * these manual asynchronous services. Reuse its existing wait set: no extra
 * RMW wait-set pool entry and no per-tick allocation. */
static inline rcl_ret_t amr_service_wait_reserve(rcl_wait_set_t *set)
{
    return rcl_wait_set_resize(set,set->size_of_subscriptions,
        set->size_of_guard_conditions,set->size_of_timers,
        set->size_of_clients,2u,set->size_of_events);
}
static inline rcl_ret_t amr_service_wait_ready(rcl_wait_set_t *set,
    const rcl_service_t *emergency,const rcl_service_t *reset,
    bool *emergency_ready,bool *reset_ready)
{
    *emergency_ready=false;*reset_ready=false;
    rcl_ret_t rc=rcl_wait_set_clear(set);
    if(rc!=RCL_RET_OK){return rc;}
    size_t stop_index=0,reset_index=0;
    rc=rcl_wait_set_add_service(set,emergency,&stop_index);
    if(rc!=RCL_RET_OK){return rc;}
    rc=rcl_wait_set_add_service(set,reset,&reset_index);
    if(rc!=RCL_RET_OK){return rc;}
    rc=rcl_wait(set,0); /* Zero timeout: empty request queues are normal. */
    if(rc==RCL_RET_TIMEOUT){return RCL_RET_OK;}
    if(rc!=RCL_RET_OK){return rc;}
    *emergency_ready=set->services[stop_index]!=NULL;
    *reset_ready=set->services[reset_index]!=NULL;
    return RCL_RET_OK;
}
#endif
