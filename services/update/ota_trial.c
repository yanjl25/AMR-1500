#include "ota_trial.h"
#include <string.h>

static uint32_t get(const uint8_t *p)
{ return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24; }
static void put(uint8_t *p,uint32_t value)
{ for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(value>>(8*i)); }
static bool valid(const amr_ota_handoff_t *h)
{
    return h && (uint32_t)h->kind <= AMR_OTA_HANDOFF_RECOVERED &&
           amr_ota_image_valid(&h->image);
}

bool amr_ota_handoff_encode(const amr_ota_handoff_t *h,uint8_t out[64])
{
    if(!out || !valid(h))return false;
    memset(out,0,64);memcpy(out,"HOF2",4);put(out+4,2);put(out+8,(uint32_t)h->kind);
    put(out+12,h->epoch);put(out+16,h->generation);put(out+20,h->image.size);
    put(out+24,h->image.crc32);put(out+28,h->image.version);put(out+32,h->image.interface_version);
    put(out+36,h->image.load_address);put(out+40,h->boot_build_id);
    put(out+44,h->application_entered?1u:0u);
    put(out+60,amr_ota_crc32(out,60));return true;
}

bool amr_ota_handoff_decode(const uint8_t in[64],amr_ota_handoff_t *out)
{
    if(!in||!out||memcmp(in,"HOF2",4)||get(in+4)!=2||get(in+8)>AMR_OTA_HANDOFF_RECOVERED||
       get(in+60)!=amr_ota_crc32(in,60))return false;
    if(get(in+44)>1u)return false;
    for(unsigned i=48;i<60;++i)if(in[i])return false;
    amr_ota_handoff_t h={(amr_ota_handoff_kind_t)get(in+8),get(in+12),get(in+16),
        {get(in+20),get(in+24),get(in+28),get(in+32),get(in+36)},get(in+40),get(in+44)!=0};
    if(!valid(&h))return false;
    *out=h;return true;
}

static bool request_valid(const amr_ota_confirm_request_t *r)
{
    return r && r->healthy_ms>=AMR_OTA_HEALTHY_MS && r->elapsed_ms<AMR_OTA_CONFIRM_MS &&
           r->elapsed_ms>=r->healthy_ms;
}
bool amr_ota_request_encode(const amr_ota_confirm_request_t *r,uint8_t out[32])
{
    if(!out||!request_valid(r))return false;
    memcpy(out,"OK2!",4);put(out+4,r->epoch);put(out+8,r->generation);put(out+12,r->image_crc);
    put(out+16,r->version);put(out+20,r->healthy_ms);put(out+24,r->elapsed_ms);
    put(out+28,amr_ota_crc32(out,28));return true;
}
bool amr_ota_request_decode(const uint8_t in[32],amr_ota_confirm_request_t *out)
{
    if(!in||!out||memcmp(in,"OK2!",4)||get(in+28)!=amr_ota_crc32(in,28))return false;
    amr_ota_confirm_request_t r={get(in+4),get(in+8),get(in+12),get(in+16),get(in+20),get(in+24)};
    if(!request_valid(&r))return false;
    *out=r;return true;
}
bool amr_ota_request_matches(const amr_ota_handoff_t *h,const amr_ota_confirm_request_t *r,
                            const amr_ota_metadata_t *m,bool software)
{
    if(!software||!valid(h)||!h->application_entered||!request_valid(r)||!m||h->kind!=AMR_OTA_HANDOFF_TRIAL||
       m->state!=AMR_OTA_TRIAL||m->trial_attempts!=1)return false;
    return r->epoch==h->epoch && r->generation==h->generation && m->generation==h->generation &&
        r->image_crc==h->image.crc32 && r->version==h->image.version &&
        m->candidate.size==h->image.size && m->candidate.crc32==h->image.crc32 &&
        m->candidate.version==h->image.version && m->candidate.interface_version==h->image.interface_version &&
        m->candidate.load_address==h->image.load_address;
}

void amr_ota_trial_begin(amr_ota_trial_t *s,const amr_ota_handoff_t *h,uint32_t now)
{
    if(!s)return;
    memset(s,0,sizeof *s);s->started_ms=now;s->manual_required=true;
    if(!valid(h))return;
    s->handoff=*h;s->manual_required=h->kind!=AMR_OTA_HANDOFF_CONFIRMED;
    s->phase=h->kind==AMR_OTA_HANDOFF_TRIAL?AMR_TRIAL_OBSERVING:AMR_TRIAL_CONFIRMED;
}
amr_ota_trial_event_t amr_ota_trial_step(amr_ota_trial_t *s,uint32_t now,const amr_ota_trial_health_t *h)
{
    if(!s||s->phase==AMR_TRIAL_CONFIRMED||s->phase==AMR_TRIAL_REQUESTED||s->phase==AMR_TRIAL_EXPIRED)
        return AMR_TRIAL_WAIT;
    uint32_t elapsed=now-s->started_ms;
    if(elapsed>=AMR_OTA_CONFIRM_MS){s->phase=AMR_TRIAL_EXPIRED;return AMR_TRIAL_TIMEOUT_RESET;}
    bool healthy=s->phase==AMR_TRIAL_OBSERVING && h && h->tasks_ok && h->config_ok && h->io_ok && h->drives_ok;
    bool gap=s->have_sample && (uint32_t)(now-s->previous_ms)>AMR_OTA_SAMPLE_GAP_MS;
    s->previous_ms=now;s->have_sample=true;
    if(!healthy){s->tracking=false;return AMR_TRIAL_WAIT;}
    if(!s->tracking||gap){s->healthy_since_ms=now;s->tracking=true;}
    uint32_t duration=now-s->healthy_since_ms;
    if(duration<AMR_OTA_HEALTHY_MS)return AMR_TRIAL_WAIT;
    s->request=(amr_ota_confirm_request_t){s->handoff.epoch,s->handoff.generation,
        s->handoff.image.crc32,s->handoff.image.version,duration,elapsed};
    s->phase=AMR_TRIAL_REQUESTED;return AMR_TRIAL_CONFIRM_RESET;
}
bool amr_ota_trial_readonly(const amr_ota_trial_t *s)
{ return !s || s->phase!=AMR_TRIAL_CONFIRMED; }
