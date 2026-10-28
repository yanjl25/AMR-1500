#include "rotate_action.h"
#include "../../config/rotate_config.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static unsigned checks;
static int64_t abs_i(int64_t x){return x<0?-x:x;}
static mechanism_action_feedback_t fb(amr_time_us_t n,int64_t p,bool sensor)
{
    return (mechanism_action_feedback_t){.boot_generation=1,.sampled_at=n,.position=p,
        .position_valid=true,.zero_sensor_valid=true,.zero_active=sensor,
        .stopped_confirmed=true,.holding_verified=true};
}
static void routes(void)
{
    CHECK(amr_rotate_wrap(0)==0);
    CHECK(amr_rotate_wrap(AMR_ROTATE_TURN)==0);
    CHECK(amr_rotate_wrap(-AMR_ROTATE_TURN)==0);
    CHECK(amr_rotate_wrap(-90000000)==270000000);
    CHECK(amr_rotate_wrap(AMR_ROTATE_TURN+90000000)==90000000);
    const struct {int64_t current,command,expected;} cases[]={
        {180000000,270000000,90000000},{180000000,-90000000,-270000000},
        {350000000,10000000,20000000},{10000000,-10000000,-20000000},
        {270000000,0,90000000},{90000000,0,-90000000},{180000000,0,180000000},
        {0,180000000,180000000},{0,-180000000,-180000000},
        {270000000,-90000000,0},{-90000000,270000000,0},
        {359900000,0,0},{100000,-100000,0},
        {720000000+180000000,-90000000,-270000000}};
    int64_t d=0;
    for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++){
        CHECK(amr_rotate_route(cases[i].current,cases[i].command,300000,&d)==AMR_OK);
        CHECK(d==cases[i].expected);
    }
    CHECK(amr_rotate_route(0,360000000,1,&d)==AMR_ERR_PARAM);
    CHECK(amr_rotate_route(0,-360000000,1,&d)==AMR_ERR_PARAM);
    CHECK(amr_rotate_route(0,0,1,NULL)==AMR_ERR_PARAM);
}
static bool sensor(int64_t position)
{
    const int64_t a=amr_rotate_wrap(position);
    return a>=100000000 && a<=120000000;
}
static void simulate(rotate_action_t *c,mechanism_action_feedback_t *f,
    amr_time_us_t *n,unsigned max_ticks)
{
    for(unsigned i=0;i<max_ticks && c->status.result==MECHANISM_ACCEPTED;i++){
        const int64_t v=c->status.velocity_intent;
        f->position+=v/100;f->velocity=v;*n+=10000;f->sampled_at=*n;
        f->zero_active=sensor(f->position);
        f->stopped_confirmed=f->holding_verified=v==0;
        amr_rotate_action_step(c,f,true,*n);
    }
}
static void home_and_motion(bool inside)
{
    rotate_action_t c;amr_time_us_t n=1000;
    mechanism_action_feedback_t f=fb(n,inside?110000000:80000000,inside);
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    mechanism_action_request_t r={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=5000000,.accepted_at=n,.timeout_us=120000000};
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    if(inside){CHECK(c.status.phase==MECHANISM_HOME_CLEAR);}
    simulate(&c,&f,&n,12000);
    CHECK(c.status.result==MECHANISM_SUCCEEDED);CHECK(c.status.homed);
    CHECK(c.have_entry && c.have_exit);
    CHECK(c.exit_encoder>c.entry_encoder);
    CHECK(abs_i(c.center_encoder-110000000)<100000);
    CHECK(abs_i(c.status.position)<300000);
    /* Outside a HOME action, sensor transitions never change the origin. */
    const int64_t origin=c.origin;
    const int64_t goals[]={90000000,0,-90000000,0,180000000,0,-180000000,0};
    for(unsigned i=0;i<sizeof(goals)/sizeof(goals[0]);i++){
        r=(mechanism_action_request_t){.op=MECHANISM_POSITION,.action_id=i+2,.boot_generation=1,
            .target=goals[i],.speed_limit=100000000,.accepted_at=n,.timeout_us=20000000};
        CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
        simulate(&c,&f,&n,2000);
        CHECK(c.status.result==MECHANISM_SUCCEEDED);CHECK(c.origin==origin);
        int64_t error=amr_rotate_wrap(c.status.position-goals[i]);
        if(error>180000000){error-=AMR_ROTATE_TURN;}
        CHECK(abs_i(error)<=3000000);
    }
    r.action_id=100;r.accepted_at=n;r.target=180000000;
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    simulate(&c,&f,&n,40);
    mechanism_action_request_t cancel={.op=MECHANISM_CANCEL,.action_id=101,.boot_generation=1,
        .cancel_action_id=100,.accepted_at=n,.timeout_us=5000000};
    CHECK(amr_rotate_action_submit(&c,&cancel,&f,true,n)==AMR_OK);
    simulate(&c,&f,&n,600);
    CHECK(c.status.result==MECHANISM_CANCELED);CHECK(c.status.homed);
    CHECK(c.status.interrupted_action_id==100);
}
static void faults(void)
{
    rotate_action_t c;amr_time_us_t n=1000;
    mechanism_action_feedback_t f=fb(n,80000000,false);
    mechanism_action_request_t r={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=5000000,.accepted_at=n,.timeout_us=120000000};
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    CHECK(amr_rotate_action_submit(&c,&r,&f,false,n)==AMR_ERR_NOT_READY);
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    /* A fresh stream whose encoder never changes must not search forever. */
    for(unsigned i=0;i<210;i++){n+=10000;f.sampled_at=n;amr_rotate_action_step(&c,&f,true,n);}
    CHECK(c.status.reason==MECHANISM_REASON_NO_PROGRESS);
    CHECK(c.status.velocity_intent==0);CHECK(!c.status.homed);
    n=1000;f=fb(n,80000000,false);
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    simulate(&c,&f,&n,20);n+=10000;f.sampled_at=n;
    amr_rotate_action_step(&c,&f,false,n);
    CHECK(c.status.reason==MECHANISM_REASON_SAFETY);CHECK(c.status.velocity_intent==0);
    simulate(&c,&f,&n,600);
    CHECK(c.status.result==MECHANISM_FAILED);CHECK(!c.status.homed);
    n=1000;f=fb(n,80000000,false);
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    n+=100000;amr_rotate_action_step(&c,&f,true,n);
    CHECK(c.status.reason==MECHANISM_REASON_FEEDBACK);
    n=1000;f=fb(n,80000000,false);
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    r.speed_limit=100000001;
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_ERR_RANGE);
}
static void window_bounds_and_clock_wrap(void)
{
    rotate_action_t c;amr_time_us_t n=UINT32_MAX-50000;
    mechanism_action_feedback_t f=fb(n,80000000,false);
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    mechanism_action_request_t r={.op=MECHANISM_HOME,.action_id=1,.boot_generation=1,
        .speed_limit=5000000,.accepted_at=n,.timeout_us=120000000};
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    simulate(&c,&f,&n,12000);
    CHECK(c.status.result==MECHANISM_SUCCEEDED && c.status.homed);
    /* Stuck-active input cannot make an arbitrary point the center. */
    rotate_action_config_t cfg=amr_rotate_config.action;cfg.exit_max=2000000;
    n=1000;f=fb(n,110000000,true);r.accepted_at=n;
    CHECK(amr_rotate_action_init(&c,&cfg,1,n)==AMR_OK);
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    for(unsigned i=0;i<200;i++){
        f.position+=c.status.velocity_intent/100;n+=10000;f.sampled_at=n;
        f.zero_active=true;amr_rotate_action_step(&c,&f,true,n);
    }
    CHECK(!c.status.homed && c.status.reason==MECHANISM_REASON_TRAVEL);
    /* Stuck-inactive while the encoder advances is bounded by travel. */
    n=1000;f=fb(n,0,false);r.accepted_at=n;
    CHECK(amr_rotate_action_init(&c,&amr_rotate_config.action,1,n)==AMR_OK);
    CHECK(amr_rotate_action_submit(&c,&r,&f,true,n)==AMR_OK);
    for(unsigned i=0;i<9500 && c.status.reason==MECHANISM_REASON_NONE;i++){
        f.position+=c.status.velocity_intent/100;n+=10000;f.sampled_at=n;
        f.zero_active=false;amr_rotate_action_step(&c,&f,true,n);
    }
    CHECK(!c.status.homed && c.status.reason==MECHANISM_REASON_TRAVEL);
}
int main(void)
{routes();home_and_motion(false);home_and_motion(true);faults();window_bounds_and_clock_wrap();printf("rotate_action: %u checks passed\n",checks);return 0;}
