#include "lift_height_map.h"
#define MAP_BOUND INT64_C(1000000000)
bool amr_lift_height_map_valid(const lift_height_map_t *m)
{
    if(m==NULL || m->count<2 || m->count>AMR_LIFT_HEIGHT_POINTS ||
       m->negative_encoder_margin<0 || m->negative_encoder_margin>1000 ||
       m->points[0].encoder_um!=0 || m->points[0].height_um!=0){return false;}
    for(unsigned i=1;i<m->count;i++){
        if(m->points[i].encoder_um<=m->points[i-1].encoder_um ||
           m->points[i].height_um<=m->points[i-1].height_um ||
           m->points[i].encoder_um>MAP_BOUND || m->points[i].height_um>MAP_BOUND){return false;}
    }
    return true;
}
static int64_t dx(const lift_height_map_t *m,unsigned i)
{return m->points[i+1].encoder_um-m->points[i].encoder_um;}
static int64_t dy(const lift_height_map_t *m,unsigned i)
{return m->points[i+1].height_um-m->points[i].height_um;}
static unsigned largest_gain(const lift_height_map_t *m)
{
    unsigned best=0;
    for(unsigned i=1;i+1<m->count;i++){
        if(dy(m,i)*dx(m,best)>dy(m,best)*dx(m,i)){best=i;}
    }
    return best;
}
static amr_rc_t rate(const lift_height_map_t *m,unsigned i,int64_t v,bool inverse,int64_t *out)
{
    if(v < -MAP_BOUND || v>MAP_BOUND || out==NULL){return AMR_ERR_RANGE;}
    const int64_t result=inverse?v*dx(m,i)/dy(m,i):v*dy(m,i)/dx(m,i);
    if(result < -MAP_BOUND || result>MAP_BOUND){return AMR_ERR_RANGE;}
    *out=result;return AMR_OK;
}
static amr_rc_t segment(const lift_height_map_t *m,int64_t x,unsigned *index)
{
    if(x < -m->negative_encoder_margin || x>m->points[m->count-1].encoder_um){return AMR_ERR_RANGE;}
    unsigned i=0;
    while(i+2<m->count && x>m->points[i+1].encoder_um){i++;}
    *index=i;return AMR_OK;
}
amr_rc_t amr_lift_height_forward(const lift_height_map_t *m,int64_t x,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || out==NULL){return AMR_ERR_PARAM;}
    unsigned i;const amr_rc_t rc=segment(m,x,&i);if(rc!=AMR_OK){return rc;}
    *out=m->points[i].height_um+(x-m->points[i].encoder_um)*dy(m,i)/dx(m,i);
    return AMR_OK;
}
amr_rc_t amr_lift_height_inverse(const lift_height_map_t *m,int64_t y,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || out==NULL){return AMR_ERR_PARAM;}
    if(y < -MAP_BOUND || y>m->points[m->count-1].height_um){return AMR_ERR_RANGE;}
    unsigned i=0;
    while(i+2<m->count && y>m->points[i+1].height_um){i++;}
    const int64_t x=m->points[i].encoder_um+(y-m->points[i].height_um)*dx(m,i)/dy(m,i);
    if(x < -m->negative_encoder_margin){return AMR_ERR_RANGE;}
    *out=x;return AMR_OK;
}
amr_rc_t amr_lift_height_velocity(const lift_height_map_t *m,int64_t x,int64_t v,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || out==NULL){return AMR_ERR_PARAM;}
    unsigned i;const amr_rc_t rc=segment(m,x,&i);if(rc!=AMR_OK){return rc;}
    /* At a knot report the larger one-sided gain, conservatively. */
    if(i+2<m->count && x==m->points[i+1].encoder_um &&
       dy(m,i+1)*dx(m,i)>dy(m,i)*dx(m,i+1)){i++;}
    return rate(m,i,v,false,out);
}
amr_rc_t amr_lift_height_safe_output(const lift_height_map_t *m,int64_t v,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || out==NULL){return AMR_ERR_PARAM;}
    return rate(m,largest_gain(m),v,true,out);
}
amr_rc_t amr_lift_height_unhomed_velocity(const lift_height_map_t *m,int64_t v,int64_t *out)
{
    if(!amr_lift_height_map_valid(m) || out==NULL){return AMR_ERR_PARAM;}
    return rate(m,largest_gain(m),v,false,out);
}
