#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../../control/chassis/planar_odometry.c"
#include "../../services/snapshot/drive_odometry.c"
int32_t amr_chassis_side_sign(unsigned side){return side==0u?-1:side==1u?1:0;}
static const amr_chassis_params_t params={.wheel_radius=100,.track_width=785,.gear_num=227,.gear_den=100,.measured=true};
static const double um_per_count=6283.0*100.0*100.0/(65536.0*227.0);
static void trajectory(int left,int right,unsigned steps)
{
    amr_planar_odometry_t o;assert(amr_planar_odom_init(&o,&params));
    int32_t pos[2]={10000,-10000};amr_time_us_t stamps[2]={1000u,1001u};
    assert(amr_planar_odom_update(&o,pos,stamps));
    for(unsigned i=0;i<steps;i++){
        pos[0]-=left;pos[1]+=right;stamps[0]+=20000u;stamps[1]+=20000u;
        assert(amr_planar_odom_update(&o,pos,stamps));
    }
    double l=(double)left*steps*um_per_count,r=(double)right*steps*um_per_count;
    double theta=(r-l)/785000.0,ds=(l+r)/2.0;
    double x=fabs(theta)<1e-12?ds:ds*sin(theta)/theta;
    double y=fabs(theta)<1e-12?0:ds*(1-cos(theta))/theta;
    fprintf(stderr,"trajectory %d/%d n=%u: actual %.3f/%.3f expected %.3f/%.3f yaw=%ld\n",
        left,right,steps,(double)o.x_um,(double)o.y_um,x,y,(long)o.yaw_urad);
    assert(fabs(o.x_um-x)<100.0);assert(fabs(o.y_um-y)<100.0);
    double yaw=remainder(theta,2*3.141593);
    assert(fabs(o.yaw_urad-yaw*1000000)<20);
    assert(o.updates==steps && o.continuous);
}
static void producer_test(void)
{
    amr_drive_odometry_t c={0};state_drive_odometry_t out;
    amr_motor_status_t l={.online=true,.state=AMR_MOTOR_ST_READY,.fb_seen=true,.position_inc=-123456};
    amr_motor_status_t r=l;r.position_inc=654321;
    for(unsigned i=0;i<=11u;i++){
        const amr_time_us_t now=i*20000u;
        l.last_fb=r.last_fb=l.last_alive=r.last_alive=now;
        amr_drive_odom_capture(&c,&l,&r,&params,now,&out);
        if(i<10u){assert(!amr_drive_odom_valid(&out,now));}
    }
    assert(amr_drive_odom_valid(&out,220000u) && out.x==0 && out.y==0 && out.yaw==0);
    uint32_t count=out.updates;
    amr_drive_odom_capture(&c,&l,&r,&params,221000u,&out);assert(out.updates==count);
    l.position_inc-=1000;r.position_inc+=1000;
    l.last_fb=r.last_fb=l.last_alive=r.last_alive=240000u;
    amr_drive_odom_capture(&c,&l,&r,&params,240000u,&out);
    assert(out.x==4 && out.y==0 && amr_drive_odom_valid(&out,240000u));
    assert(!amr_drive_odom_valid(&out,340000u));
    amr_drive_odom_capture(&c,&l,&r,&params,340000u,&out);
    assert(!out.continuous && out.fault==6u && out.x==4);
    assert(c.first_fault.valid && c.first_fault.now==340000u && c.first_fault.fault==6u);
    assert((c.first_fault.reason_mask&(AMR_ODOM_DIAG_LEFT_INPUT|AMR_ODOM_DIAG_RIGHT_INPUT))==6u);
    amr_drive_odom_first_fault_t frozen;
    memcpy(&frozen,&c.first_fault,sizeof frozen);
    l.last_fb=r.last_fb=l.last_alive=r.last_alive=360000u;
    amr_drive_odom_capture(&c,&l,&r,&params,360000u,&out);
    assert(!amr_drive_odom_valid(&out,360000u) && out.x==4);
    assert(!memcmp(&frozen,&c.first_fault,sizeof frozen));
    for(uint32_t n=370000u;n<=600000u;n+=10000u){
        l.last_fb=r.last_fb=l.last_alive=r.last_alive=n;
        amr_drive_odom_capture(&c,&l,&r,&params,n,&out);
    }
    assert(amr_drive_odom_valid(&out,600000u) && out.x==4 && out.fault==6u);
    assert(c.first_fault.valid && c.recoveries==1u);
    assert(!memcmp(&frozen,&c.first_fault,sizeof frozen));
    l.state=r.state=AMR_MOTOR_ST_PROBING;
    l.position_inc-=1000;r.position_inc+=1000;
    l.last_fb=r.last_fb=l.last_alive=r.last_alive=610000u;
    amr_drive_odom_capture(&c,&l,&r,&params,610000u,&out);
    assert(amr_drive_odom_valid(&out,610000u) && out.x==8);
    const uint32_t first_gap=c.first_fault.now;
    /* A second true gap remains visible and cannot overwrite first evidence. */
    amr_drive_odom_capture(&c,&l,&r,&params,720000u,&out);
    assert(!out.continuous && c.first_fault.now==first_gap);
    l.position_inc-=100000;r.position_inc+=100000;
    for(uint32_t n=730000u;n<=960000u;n+=10000u){
        l.last_fb=r.last_fb=l.last_alive=r.last_alive=n;
        amr_drive_odom_capture(&c,&l,&r,&params,n,&out);
    }
    assert(out.continuous && out.x==8 && c.recoveries==2u && out.fault==6u);
    l.state=r.state=AMR_MOTOR_ST_READY;
    /* Frame skew and parameter changes cannot silently resume a pose. */
    c=(amr_drive_odometry_t){0};
    for(unsigned i=0;i<=10u;i++){
        uint32_t now=500000u+i*20000u;l.last_fb=r.last_fb=l.last_alive=r.last_alive=now;
        amr_drive_odom_capture(&c,&l,&r,&params,now,&out);
    }
    amr_chassis_params_t changed=params;changed.track_width=800;
    amr_drive_odom_capture(&c,&l,&r,&changed,700001u,&out);
    assert(!out.continuous && out.fault==7u);
    assert(c.first_fault.valid && c.first_fault.fault==7u && c.first_fault.requested_params.track_width==800);
    c=(amr_drive_odometry_t){0};l.fb_seen=r.fb_seen=false;
    l.position_sdo_seen=r.position_sdo_seen=true;
    l.position_sdo=-123456;r.position_sdo=654321;
    for(unsigned i=0;i<=10u;i++){
        uint32_t now=1000000u+i*20000u;
        l.last_position_sdo=r.last_position_sdo=l.last_alive=r.last_alive=now;
        amr_drive_odom_capture(&c,&l,&r,&params,now,&out);
    }
    assert(amr_drive_odom_valid(&out,1200000u) && out.x==0);
    l.position_sdo-=1000;r.position_sdo+=1000;
    l.last_position_sdo=r.last_position_sdo=l.last_alive=r.last_alive=1220000u;
    amr_drive_odom_capture(&c,&l,&r,&params,1220000u,&out);
    assert(out.x==4 && amr_drive_odom_valid(&out,1220000u));
    /* Intentional ESTOP release does not invalidate fresh encoder odometry. */
    l.state=r.state=AMR_MOTOR_ST_WALK_RELEASED;
    l.walk_release_inhibited=r.walk_release_inhibited=true;
    /* Two valid but too widely separated samples cannot form a pose update. */
    l.last_position_sdo=1260000u;r.last_position_sdo=1220000u;
    l.last_alive=r.last_alive=1260000u;
    amr_drive_odom_capture(&c,&l,&r,&params,1260000u,&out);
    assert(amr_drive_odom_valid(&out,1260000u) && out.x==4); /* bounded wait for partner */
    l.last_position_sdo=1320000u;r.last_position_sdo=1280000u;
    l.last_alive=r.last_alive=1320000u;
    amr_drive_odom_capture(&c,&l,&r,&params,1320000u,&out);
    assert(!out.continuous && out.fault==6u && out.x==4);
}
static void snapshot_reference_test(void)
{
    /* Replay legitimate samples acquired after a previously captured loop
     * time. Old reference fails; reference after the snapshot remains valid.
     * Exercise the same scenario across uint32 microsecond wrap. */
    const uint32_t bases[]={1000000u,0xffff0000u};
    for(unsigned k=0;k<2;k++){
        amr_drive_odometry_t c={0};state_drive_odometry_t out;
        amr_motor_status_t l={.online=true,.state=AMR_MOTOR_ST_READY,.fb_seen=true},r=l;
        for(unsigned i=0;i<=11;i++){
            uint32_t now=bases[k]+i*20000u;
            l.last_fb=r.last_fb=l.last_alive=r.last_alive=now;
            amr_drive_odom_capture(&c,&l,&r,&params,now,&out);
        }
        assert(out.continuous && !c.first_fault.valid);
        amr_drive_odometry_t old=c;
        uint32_t stale=bases[k]+240000u;
        l.last_fb=r.last_fb=l.last_alive=r.last_alive=stale+10u;
        amr_drive_odom_capture(&old,&l,&r,&params,stale,&out);
        assert(!out.continuous && old.first_fault.valid && old.first_fault.now==stale);
        assert(old.first_fault.wheel[0].last_fb==stale+10u);
        amr_drive_odom_capture(&c,&l,&r,&params,stale+20u,&out);
        assert(out.continuous && !c.first_fault.valid);
    }
}
static void turn_then_translate(int direction)
{
    amr_planar_odometry_t o;assert(amr_planar_odom_init(&o,&params));
    int32_t pos[2]={0,0};uint32_t stamp[2]={1000u,1001u};
    assert(amr_planar_odom_update(&o,pos,stamp));
    for(unsigned i=0;i<500u;i++){
        pos[0]+=400*direction;pos[1]+=400*direction;stamp[0]+=20000u;stamp[1]+=20000u;
        assert(amr_planar_odom_update(&o,pos,stamp));
    }
    const double heading=direction*400000.0*um_per_count/785000.0;
    for(unsigned i=0;i<1000u;i++){
        pos[0]-=200;pos[1]+=200;stamp[0]+=20000u;stamp[1]+=20000u;
        assert(amr_planar_odom_update(&o,pos,stamp));
    }
    assert(fabs(o.x_um-200000.0*um_per_count*cos(heading))<100);
    assert(fabs(o.y_um-200000.0*um_per_count*sin(heading))<100);
}
int main(void)
{
    /* Independent analytic check covers tiny angles and the full admitted
     * half-angle range, including signs and the zero limit. */
    assert(sinc_q30(0)==Q30);
    for(int angle=1;angle<=500000;angle+=499){
        const double x=(double)angle/1000000.0;
        assert(fabs((double)sinc_q30(angle)/Q30-sin(x)/x)<4e-8);
        assert(sinc_q30(angle)==sinc_q30(-angle));
    }
    trajectory(200,200,1000u);trajectory(-200,-200,1000u);
    trajectory(-200,200,1000u);trajectory(200,-200,1000u);
    trajectory(200,400,1000u);trajectory(400,200,1000u);
    /* Nearly straight feedback: one count of differential per pair must not
     * turn trigonometric quantization into a systematic distance loss. */
    trajectory(200,201,1000u);trajectory(-200,-201,1000u);
    trajectory(201,200,1000u);trajectory(-201,-200,1000u);
    trajectory(0,200,6000u);trajectory(1,1,10000u);
    turn_then_translate(1);turn_then_translate(-1);
    amr_planar_odometry_t o;assert(amr_planar_odom_init(&o,&params));
    int32_t pos[2]={INT32_MIN+50,INT32_MAX-50};uint32_t stamp[2]={0xfffff000u,0xfffff001u};
    assert(amr_planar_odom_update(&o,pos,stamp));
    pos[0]=(int32_t)((uint32_t)pos[0]-100u);pos[1]=(int32_t)((uint32_t)pos[1]+100u);
    stamp[0]+=20000u;stamp[1]+=20000u;assert(amr_planar_odom_update(&o,pos,stamp));
    assert(o.x_um==422 && o.y_um==0 && o.yaw_urad==0);
    uint32_t updates=o.updates;assert(amr_planar_odom_update(&o,pos,stamp));assert(o.updates==updates);
    pos[0]-=100;stamp[0]+=20000u;assert(amr_planar_odom_update(&o,pos,stamp));assert(o.updates==updates);
    pos[1]+=100;stamp[1]+=20000u;assert(amr_planar_odom_update(&o,pos,stamp));
    assert(o.x_um==844);
    stamp[0]+=200000u;stamp[1]+=200000u;assert(!amr_planar_odom_update(&o,pos,stamp));assert(o.fault==2u);
    assert(amr_planar_odom_init(&o,&params));stamp[0]=stamp[1]=1000u;pos[0]=pos[1]=0;
    assert(amr_planar_odom_update(&o,pos,stamp));stamp[0]=stamp[1]=21000u;pos[0]=100000000;
    assert(!amr_planar_odom_update(&o,pos,stamp) && o.fault==4u && o.x_um==0);
    amr_chassis_params_t bad=params;bad.gear_den=UINT32_MAX;
    assert(!amr_planar_odom_init(&o,&bad));
    producer_test();
    snapshot_reference_test();
    puts("PASS: analytic straight/reverse/spin/arcs/full turn, sub-mm accumulation, counter/time wrap, gaps, jumps, producer freshness");
    return 0;
}
