#include "lift_endpoint_reference.h"
#include <string.h>
#define BOUND INT64_C(1000000000)
static int64_t magnitude(int64_t v){return v<0?-v:v;}
static bool valid(const lift_height_map_t *m,int64_t margin)
{return amr_lift_height_map_valid(m) && margin>0 && margin<=m->points[m->count-1].height_um/2;}
/* End-segment continuation is ONLY for the bounded search/overtravel band.
 * It does not add measured calibration points outside the two endpoints. */
static amr_rc_t shape(const lift_height_map_t *m,int64_t x,int64_t v,int64_t *h,int64_t *hv)
{
    if(x < -3*BOUND || x>3*BOUND || v < -BOUND || v>BOUND){return AMR_ERR_RANGE;}
    unsigned i=0;
    while(i+2<m->count && x>m->points[i+1].encoder_um){i++;}
    const int64_t dx=m->points[i+1].encoder_um-m->points[i].encoder_um;
    const int64_t dy=m->points[i+1].height_um-m->points[i].height_um;
    *h=m->points[i].height_um+(x-m->points[i].encoder_um)*dy/dx;
    /* At a knot use the larger gain for conservative velocity protection. */
    if(i+2<m->count && x==m->points[i+1].encoder_um &&
       (m->points[i+2].height_um-m->points[i+1].height_um)*dx>
       dy*(m->points[i+2].encoder_um-m->points[i+1].encoder_um)){i++;}
    *hv=v*(m->points[i+1].height_um-m->points[i].height_um)/
        (m->points[i+1].encoder_um-m->points[i].encoder_um);
    return AMR_OK;
}
void amr_lift_reference_reset(lift_endpoint_reference_t *r)
{if(r!=NULL){memset(r,0,sizeof(*r));}}
amr_rc_t amr_lift_reference_project(const lift_height_map_t *m,
    const lift_endpoint_reference_t *r,int64_t encoder,int64_t velocity,
    int64_t margin,int64_t *height,int64_t *height_velocity)
{
    if(!valid(m,margin) || r==NULL || height==NULL || height_velocity==NULL){return AMR_ERR_PARAM;}
    if(!r->lower_valid || r->span_encoder<=0 || r->span_encoder>2*BOUND){return AMR_ERR_NOT_READY;}
    if(encoder < -INT64_C(1000000000000) || encoder>INT64_C(1000000000000) ||
       r->lower_encoder < -INT64_C(1000000000000) || r->lower_encoder>INT64_C(1000000000000) ||
       velocity < -BOUND || velocity>BOUND){return AMR_ERR_RANGE;}
    const int64_t delta=encoder-r->lower_encoder;
    /* Bound multiplication before scaling, including malformed/stale anchors. */
    const int64_t nominal=m->points[m->count-1].encoder_um;
    if(magnitude(delta)>3*r->span_encoder || r->span_encoder>2*nominal){return AMR_ERR_RANGE;}
    const int64_t x=delta*nominal/r->span_encoder;
    const int64_t v=velocity*nominal/r->span_encoder;
    const amr_rc_t rc=shape(m,x,v,height,height_velocity);
    if(rc!=AMR_OK){return rc;}
    return *height < -margin || *height>m->points[m->count-1].height_um+margin ?
        AMR_ERR_RANGE:AMR_OK;
}
amr_rc_t amr_lift_reference_anchor(const lift_height_map_t *m,
    lift_endpoint_reference_t *r,bool upper,int64_t encoder,int64_t margin)
{
    if(!valid(m,margin) || r==NULL){return AMR_ERR_PARAM;}
    if(encoder < -INT64_C(1000000000000) || encoder>INT64_C(1000000000000)){return AMR_ERR_RANGE;}
    const int64_t nominal=m->points[m->count-1].encoder_um;
    const int64_t top=m->points[m->count-1].height_um;
    lift_endpoint_reference_t next=*r;
    if(!r->lower_valid){
        if(upper){return AMR_ERR_NOT_READY;}
        next.lower_encoder=encoder;next.span_encoder=nominal;next.lower_valid=true;
    }else{
        int64_t height,velocity;
        if(amr_lift_reference_project(m,r,encoder,0,margin,&height,&velocity)!=AMR_OK ||
           magnitude(height-(upper?top:0))>margin){return AMR_ERR_RANGE;}
        if(upper){next.upper_encoder=encoder;next.upper_valid=true;}
        else{next.lower_encoder=encoder;}
        if(next.upper_valid){
            const int64_t span=next.upper_encoder-next.lower_encoder;
            /* References cannot ratchet arbitrarily far from the original
             * measured encoder span over successive trips. */
            if(span<=0 || span>2*nominal){return AMR_ERR_RANGE;}
            if(shape(m,span,0,&height,&velocity)!=AMR_OK || magnitude(height-top)>margin){return AMR_ERR_RANGE;}
            next.span_encoder=span;
        }
    }
    next.updates++;*r=next;return AMR_OK;
}
amr_rc_t amr_lift_reference_output(const lift_height_map_t *m,
    const lift_endpoint_reference_t *r,int64_t velocity,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || r==NULL || out==NULL){return AMR_ERR_PARAM;}
    if(!r->lower_valid || r->span_encoder<=0 || r->span_encoder>2*m->points[m->count-1].encoder_um){return AMR_ERR_NOT_READY;}
    int64_t nominal_velocity;
    const amr_rc_t rc=amr_lift_height_safe_output(m,velocity,&nominal_velocity);
    if(rc!=AMR_OK){return rc;}
    *out=nominal_velocity*r->span_encoder/m->points[m->count-1].encoder_um;
    return AMR_OK;
}
amr_rc_t amr_lift_reference_velocity_at(const lift_height_map_t *m,
    const lift_endpoint_reference_t *r,int64_t encoder,int64_t v,uint32_t horizon,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || r==NULL || out==NULL || horizon>1000000u){return AMR_ERR_PARAM;}
    *out=0;
    const int64_t nominal=m->points[m->count-1].encoder_um;
    if(!r->lower_valid || r->span_encoder<=0 || r->span_encoder>2*nominal){return AMR_ERR_NOT_READY;}
    if(encoder < -INT64_C(1000000000000) || encoder>INT64_C(1000000000000) ||
       r->lower_encoder < -INT64_C(1000000000000) || r->lower_encoder>INT64_C(1000000000000) ||
       v < -BOUND || v>BOUND){return AMR_ERR_RANGE;}
    const int64_t delta=encoder-r->lower_encoder;
    if(magnitude(delta)>3*r->span_encoder){return AMR_ERR_RANGE;}
    const int64_t x=delta*nominal/r->span_encoder;
    unsigned i=0;
    while(i+2<m->count && x>m->points[i+1].encoder_um){i++;}
    int64_t dx=m->points[i+1].encoder_um-m->points[i].encoder_um;
    int64_t dy=m->points[i+1].height_um-m->points[i].height_um;
    const int64_t nominal_rate=v*dx/dy;
    if(nominal_rate < -BOUND || nominal_rate>BOUND){return AMR_ERR_RANGE;}
    const int64_t ahead=nominal_rate*horizon/1000000;
    const int64_t lo=ahead<0?x+ahead:x,hi=ahead>0?x+ahead:x;
    for(unsigned j=0;j+1<m->count;j++){
        if(m->points[j+1].encoder_um<lo || m->points[j].encoder_um>hi){continue;}
        const int64_t jx=m->points[j+1].encoder_um-m->points[j].encoder_um;
        const int64_t jy=m->points[j+1].height_um-m->points[j].height_um;
        if(jy*dx>dy*jx){dx=jx;dy=jy;}
    }
    *out=(v*dx/dy)*r->span_encoder/nominal;
    return *out < -BOUND || *out>BOUND?AMR_ERR_RANGE:AMR_OK;
}
