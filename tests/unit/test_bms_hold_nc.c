#include "bms_hold.h"
#include "shutdown.h"
#include "safety_io.h"
#include "log_service.h"
#include "task.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>

static uint32_t tick_ms,writes,delays;
static bool coil_on,fail_write;
static char events[16];
static unsigned event_count;
static void event(char c){assert(event_count<sizeof(events));events[event_count++]=c;}
uint32_t HAL_GetTick(void){return tick_ms;}
amr_rc_t amr_safety_io_write(amr_do_ch_t channel,bool on)
{
    assert(channel==AMR_DO_BMS_HOLD);
    writes++;event('W');
    if(fail_write){return AMR_ERR_IO;}
    coil_on=on;return AMR_OK;
}
void vTaskDelay(TickType_t ticks)
{assert(ticks==50);delays++;tick_ms+=ticks;event('D');}
void amr_log_write(amr_time_us_t stamp,amr_log_level_t level,uint16_t code,uint32_t a,uint32_t b)
{
    assert(stamp==3000000 && level==AMR_LOG_WARN && code==AMR_LOG_EV_SHUTDOWN);
    assert(a==3000 && b==0);event('L');
}
int main(void)
{
    assert(!amr_bms_hold_is_engaged() && amr_bms_hold_delay_ms()==UINT32_MAX);
    fail_write=true;
    assert(amr_bms_hold_engage()==AMR_ERR_IO);
    assert(!amr_bms_hold_is_engaged());
    fail_write=false;tick_ms=123;
    assert(amr_bms_hold_engage()==AMR_OK);
    assert(!coil_on && amr_bms_hold_is_engaged() && amr_bms_hold_delay_ms()==123);
    const uint32_t first=writes;tick_ms=999;
    assert(amr_bms_hold_engage()==AMR_OK && writes==first);
    assert(amr_bms_hold_delay_ms()==123);
    fail_write=true;
    assert(amr_bms_hold_release()==AMR_ERR_IO && amr_bms_hold_is_engaged() && !coil_on);
    fail_write=false;
    assert(amr_bms_hold_release()==AMR_OK);
    assert(coil_on && !amr_bms_hold_is_engaged() && amr_bms_hold_delay_ms()==UINT32_MAX);
    tick_ms=1000;assert(amr_bms_hold_engage()==AMR_OK && !coil_on);
    const uint32_t normal_writes=writes;event_count=0;
    amr_shutdown_tick(true,1000);amr_shutdown_tick(true,4999);
    assert(writes==normal_writes && !amr_shutdown_executed());
    amr_shutdown_tick(false,5000);
    amr_shutdown_tick(true,6000);amr_shutdown_tick(true,8999);
    assert(amr_shutdown_held_ms()==2999 && !coil_on);
    amr_shutdown_tick(false,9000);
    assert(amr_shutdown_held_ms()==0 && writes==normal_writes);
    amr_shutdown_tick(true,10000);amr_shutdown_tick(true,12999);
    assert(!coil_on && writes==normal_writes);
    amr_shutdown_tick(true,13000);
    assert(amr_shutdown_executed() && coil_on && !amr_bms_hold_is_engaged());
    assert(writes==normal_writes+1 && delays==1);
    assert(event_count==3 && events[0]=='L' && events[1]=='D' && events[2]=='W');
    amr_shutdown_tick(false,13001);amr_shutdown_tick(true,20000);
    assert(coil_on && writes==normal_writes+1); /* no automatic re-engage */
    puts("BMS NC: boot/run coil OFF, long-press coil ON, grace/hold timing, errors and one-shot PASS");
    return 0;
}
