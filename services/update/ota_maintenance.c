#include "ota_maintenance.h"
#include <string.h>

static void advance(uint32_t *v) { if (++*v == 0u) ++*v; }
static void freeze_fault(amr_ota_maintenance_t *m,amr_ota_fault_source_t source,uint32_t reason)
{
    if(m->first_fault.valid)return;
    m->first_fault.input=m->last_input;
    m->first_fault.reason=reason;m->first_fault.source=source;
    m->first_fault.owner_session=m->owner_session;m->first_fault.epoch=m->epoch;
    m->first_fault.valid=true;
}
static bool fresh(const amr_ota_maintenance_t *m,uint32_t now)
{return m && m->observed && (uint32_t)(now-m->stamp_ms)<30u;}
static uint32_t admission(const amr_ota_maintenance_t *m,uint32_t now)
{
    if(!fresh(m,now))return AMR_MAINT_B_STALE;
    return m->eligible?0u:(m->reason?m->reason:AMR_MAINT_B_STABLE);
}
void amr_ota_maintenance_init(amr_ota_maintenance_t *m)
{if(m){memset(m,0,sizeof *m);m->epoch=1;}}
void amr_ota_maintenance_observe(amr_ota_maintenance_t *m,const amr_ota_maintenance_input_t *in)
{
    if(!m||!in)return;
    uint32_t blocks=0;
    if(!in->fresh||!in->charging_known)blocks|=AMR_MAINT_B_STALE;
    if(!in->physical_estop)blocks|=AMR_MAINT_B_ESTOP;
    if(!in->stationary)blocks|=AMR_MAINT_B_STATIONARY;
    if(!in->holding)blocks|=AMR_MAINT_B_HOLD;
    if(in->charging)blocks|=AMR_MAINT_B_CHARGING;
    if(!in->zero_targets)blocks|=AMR_MAINT_B_ZERO;
    if(!in->confirmed_application)blocks|=AMR_MAINT_B_BOOT;
    if(!m->observed||(uint32_t)(in->now_ms-m->stamp_ms)>100u)m->tracking=false;
    m->last_input=*in;
    m->observed=true;m->stamp_ms=in->now_ms;m->local_recovery_epoch=in->local_recovery_epoch;
    if(blocks)m->tracking=false;
    else if(!m->tracking){m->tracking=true;m->stable_since_ms=in->now_ms;}
    if(!blocks&&(uint32_t)(in->now_ms-m->stable_since_ms)<1000u)blocks|=AMR_MAINT_B_STABLE;
    m->eligible=blocks==0;
    if(m->state==AMR_MAINT_ACTIVE && blocks){
        freeze_fault(m,AMR_MAINT_FAULT_OBSERVE,blocks);
        m->state=AMR_MAINT_FAULT;advance(&m->epoch);
    }
    /* Preserve causal link/IO diagnostics until explicit EXIT. A recovered gate
     * does not silently restore writes or clear the motion inhibition. */
    if(m->state==AMR_MAINT_FAULT)m->reason|=blocks;
    else m->reason=blocks;
    if(m->state==AMR_MAINT_RECOVERY && in->local_recovery_epoch!=m->exit_recovery_epoch){
        m->state=AMR_MAINT_NORMAL;m->owner_session=0;advance(&m->epoch);
    }
}
uint32_t amr_ota_maintenance_enter(amr_ota_maintenance_t *m,uint32_t session,uint32_t now)
{
    if(!m)return AMR_MAINT_B_STALE;
    uint32_t why=admission(m,now);
    if(!session)why|=AMR_MAINT_B_OWNER;
    if(m->busy)why|=AMR_MAINT_B_BUSY;
    if(m->state==AMR_MAINT_ACTIVE && m->owner_session!=session)why|=AMR_MAINT_B_OWNER;
    if(m->state==AMR_MAINT_FAULT)why|=m->reason?m->reason:AMR_MAINT_B_IO;
    if(why){++m->rejected;return why;}
    if(m->state!=AMR_MAINT_ACTIVE){m->state=AMR_MAINT_ACTIVE;m->owner_session=session;advance(&m->epoch);}
    m->reason=0;++m->accepted;return 0;
}
uint32_t amr_ota_maintenance_exit(amr_ota_maintenance_t *m,uint32_t session,uint32_t now,bool confirmed)
{
    if(!m)return AMR_MAINT_B_STALE;
    /* FAULT reason is history, not a substitute for the current stable gate. */
    uint32_t why=!fresh(m,now)?AMR_MAINT_B_STALE:!m->eligible?AMR_MAINT_B_STABLE:0u;
    if((m->state!=AMR_MAINT_ACTIVE&&m->state!=AMR_MAINT_FAULT)||!session||m->owner_session!=session)why|=AMR_MAINT_B_OWNER;
    if(m->busy)why|=AMR_MAINT_B_BUSY;
    if(!confirmed)why|=AMR_MAINT_B_PERSISTENT;
    if(why){++m->rejected;return why;}
    m->state=AMR_MAINT_RECOVERY;m->exit_recovery_epoch=m->local_recovery_epoch;
    m->owner_session=0;m->reason=0;advance(&m->epoch);++m->accepted;return 0;
}
bool amr_ota_maintenance_write_allowed(const amr_ota_maintenance_t *m,uint32_t now)
{return fresh(m,now)&&m->state==AMR_MAINT_ACTIVE&&m->eligible&&m->owner_session!=0;}
bool amr_ota_maintenance_begin_io(amr_ota_maintenance_t *m,uint32_t session,uint32_t now)
{
    if(!amr_ota_maintenance_write_allowed(m,now)||m->busy||session!=m->owner_session)return false;
    m->busy=true;return true;
}
void amr_ota_maintenance_end_io(amr_ota_maintenance_t *m,bool success)
{
    if(!m)return;
    m->busy=false;
    if(!success&&m->state==AMR_MAINT_ACTIVE){
        freeze_fault(m,AMR_MAINT_FAULT_IO,AMR_MAINT_B_IO);
        m->state=AMR_MAINT_FAULT;m->reason|=AMR_MAINT_B_IO;advance(&m->epoch);
    }
}
void amr_ota_maintenance_lost(amr_ota_maintenance_t *m,uint32_t session)
{
    if(m&&m->state==AMR_MAINT_ACTIVE&&m->owner_session==session){
        freeze_fault(m,AMR_MAINT_FAULT_LINK,AMR_MAINT_B_LINK);
        m->state=AMR_MAINT_FAULT;m->reason|=AMR_MAINT_B_LINK;advance(&m->epoch);
    }
}
