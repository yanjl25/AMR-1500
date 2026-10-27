#include "planar_odometry.h"
#include <limits.h>
#include <string.h>

#define Q30 INT64_C(1073741824)
#define PI_URAD 3141593
#define TWO_PI_URAD 6283186

/* Integer CORDIC; 24 iterations, no lookup interpolation or libm in target. */
static const int32_t s_atan[24]={843314857,497837829,263043837,133525159,67021687,33543516,
    16775851,8388437,4194283,2097149,1048576,524288,262144,131072,65536,32768,
    16384,8192,4096,2048,1024,512,256,128};
static int64_t shr(int64_t v,unsigned shift) {return v<0?-((-v)>>shift):(v>>shift);}
static int32_t wrap(int64_t a)
{
    a%=TWO_PI_URAD;
    if(a>=PI_URAD){a-=TWO_PI_URAD;}
    if(a < -PI_URAD){a+=TWO_PI_URAD;}
    return (int32_t)a;
}
static void sincos_q30(int32_t angle,int64_t *sine,int64_t *cosine)
{
    int32_t a=wrap(angle),sign=1;
    if(a==0){*sine=0;*cosine=Q30;return;}
    if(a>1570796){a-=PI_URAD;sign=-1;}
    if(a < -1570796){a+=PI_URAD;sign=-1;}
    int64_t x=652032874,y=0,z=(int64_t)a*Q30/1000000;
    for(unsigned i=0;i<24u;i++){
        const int64_t old=x;
        if(z>=0){x-=shr(y,i);y+=shr(old,i);z-=s_atan[i];}
        else{x+=shr(y,i);y-=shr(old,i);z+=s_atan[i];}
    }
    *sine=y*sign;*cosine=x*sign;
}
static int64_t sinc_q30(int32_t half_urad)
{
    /* |half| <= 0.5 rad by the increment guard. Avoid dividing a quantized
     * CORDIC sine by a tiny angle: that amplifies absolute sine error into
     * systematic distance loss even on nearly straight encoder feedback.
     * The omitted x^8/9! term is < 1.1e-8 over this entire interval. */
    const int64_t x=(int64_t)half_urad*Q30/1000000;
    const int64_t x2=x*x/Q30;
    const int64_t x4=x2*x2/Q30;
    const int64_t x6=x4*x2/Q30;
    return Q30-x2/6+x4/120-x6/5040;
}
void amr_planar_odom_break(amr_planar_odometry_t *o,uint32_t reason)
{if(o!=NULL){o->continuous=false;if(o->fault==0u){o->fault=reason;}}}
bool amr_planar_odom_init(amr_planar_odometry_t *o,const amr_chassis_params_t *p)
{
    if(o==NULL){return false;}
    memset(o,0,sizeof(*o));
    if(p==NULL || !p->measured || p->wheel_radius<=0 || p->track_width<=0 ||
        p->gear_num==0u || p->gear_den==0u || p->wheel_radius>10000 || p->track_width>100000 ||
        p->gear_num>1000000u || p->gear_den>1000000u){o->fault=1u;return false;}
    o->params=*p;o->continuous=true;return true;
}
static bool travel(amr_planar_odometry_t *o,unsigned side,int32_t delta,int64_t *distance)
{
    int64_t physical=(int64_t)delta*amr_chassis_side_sign(side);
    uint64_t magnitude=(uint64_t)(physical<0?-physical:physical);
    const uint64_t factors[3]={o->params.gear_den,(uint64_t)o->params.wheel_radius,AMR_CHASSIS_TWO_PI_MILLI};
    for(unsigned i=0;i<3u;i++){
        if(magnitude>(uint64_t)INT64_MAX/factors[i]){return false;}
        magnitude*=factors[i];
    }
    int64_t numerator=physical<0?-(int64_t)magnitude:(int64_t)magnitude;
    const int64_t remainder=o->wheel_remainder[side];
    if((remainder>0 && numerator>INT64_MAX-remainder) ||
       (remainder<0 && numerator<INT64_MIN-remainder)){return false;}
    numerator+=remainder;
    const int64_t den=(int64_t)AMR_CHASSIS_INC_PER_REV*o->params.gear_num;
    *distance=numerator/den;o->wheel_remainder[side]=numerator%den;return true;
}
bool amr_planar_odom_update(amr_planar_odometry_t *o,const int32_t position[2],const amr_time_us_t stamp[2])
{
    if(o==NULL || position==NULL || stamp==NULL || !o->continuous){return false;}
    if(!o->baseline){
        memcpy(o->position,position,sizeof(o->position));memcpy(o->stamp,stamp,sizeof(o->stamp));
        o->baseline=true;return true;
    }
    /* Wait for both independent feedback streams; a cached sample is no delta. */
    if(stamp[0]==o->stamp[0] || stamp[1]==o->stamp[1]){return true;}
    int64_t wheel[2];
    for(unsigned side=0;side<2u;side++){
        const uint32_t dt=amr_time_diff(stamp[side],o->stamp[side]);
        if(dt>100000u || !amr_time_reached(stamp[side],o->stamp[side])){
            amr_planar_odom_break(o,2u);return false;
        }
        const int32_t d=(int32_t)((uint32_t)position[side]-(uint32_t)o->position[side]);
        if(!travel(o,side,d,&wheel[side])){amr_planar_odom_break(o,3u);return false;}
        const int64_t max_speed=2*((int64_t)AMR_CHASSIS_MAX_LINEAR_MM_S+
            (int64_t)AMR_CHASSIS_MAX_ANGULAR_MRAD_S*o->params.track_width/2000);
        const int64_t limit=max_speed*dt/1000+1000; /* um; 1mm quantization margin */
        if(wheel[side]>limit || wheel[side] < -limit){amr_planar_odom_break(o,4u);return false;}
    }
    const int64_t center=wheel[0]+wheel[1]+o->center_remainder;
    const int64_t ds=center/2;
    o->center_remainder=(int32_t)(center%2);
    const int64_t angle=(wheel[1]-wheel[0])*1000+o->theta_remainder;
    const int64_t da=angle/o->params.track_width;
    o->theta_remainder=angle%o->params.track_width;
    /* Exact constant-curvature increment: ds*sinc(da/2) at midpoint heading. */
    if(da>1000000 || da < -1000000){amr_planar_odom_break(o,4u);return false;}
    if(ds==0){
        o->yaw_urad=wrap((int64_t)o->yaw_urad+da);
        memcpy(o->position,position,sizeof(o->position));memcpy(o->stamp,stamp,sizeof(o->stamp));
        o->updates++;return true;
    }
    const int32_t half=(int32_t)(da/2);
    int64_t sin_mid,cos_mid;
    const int64_t sinc=sinc_q30(half);
    sincos_q30(wrap((int64_t)o->yaw_urad+half),&sin_mid,&cos_mid);
    const int64_t nx=ds*(cos_mid*sinc/Q30)+o->x_remainder;
    const int64_t ny=ds*(sin_mid*sinc/Q30)+o->y_remainder;
    const int64_t x=o->x_um+nx/Q30,y=o->y_um+ny/Q30;
    if(x>(int64_t)INT32_MAX*1000 || x<(int64_t)INT32_MIN*1000 ||
       y>(int64_t)INT32_MAX*1000 || y<(int64_t)INT32_MIN*1000){amr_planar_odom_break(o,5u);return false;}
    o->x_um=x;o->y_um=y;o->x_remainder=nx%Q30;o->y_remainder=ny%Q30;
    o->yaw_urad=wrap((int64_t)o->yaw_urad+da);
    memcpy(o->position,position,sizeof(o->position));memcpy(o->stamp,stamp,sizeof(o->stamp));
    o->updates++;return true;
}
