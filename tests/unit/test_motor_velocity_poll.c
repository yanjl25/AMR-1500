#include "amr_test.h"
#include "canopen.h"
#include "motor_device.h"
#include "drive_status.h"
#include "drive_odometry.h"
#include "wheel_odom_message.h"
#include "../../config/wheel_odom_config.h"
#include <string.h>

static amr_can_frame_t replies[16];
static amr_time_us_t reply_at[16];
static unsigned position_reply_delay_ms;
static unsigned reply_count, velocity_reads[5], config_reads[5], writes, sw_reads[5];
static unsigned position_reads[5];
static unsigned target_reads[5];
static bool short_target;
static unsigned failure;
static int32_t velocity[5];
static amr_time_us_t clock_us;
static bool audit_fixture;
static unsigned audit_failure,audit_identity_reads[5];
static bool rotate_audit_fixture,rotate_moving;
static unsigned rotate_audit_failure,rotate_identity_reads[5];
static bool poll_trace;
static unsigned status_busy_budget,poll_trace_count;
static uint16_t poll_trace_objects[32];
static uint32_t trace_max_sw_age;

static amr_rc_t send_frame(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    uint8_t node;
    uint16_t index;
    uint32_t value = 0u;
    amr_can_frame_t f = {0};
    if (dlc != 8u || id < 0x601u || id > 0x604u) { return AMR_OK; }
    node = (uint8_t)(id - 0x600u);
    index = (uint16_t)(data[1] | ((uint16_t)data[2] << 8));
    f.id = 0x580u + node; f.dlc = 8u;
    memcpy(&f.data[1], &data[1], 3u);
    if (data[0] == 0x40u) {
        f.data[0] = 0x43u;
        amr_rotate_audit_t rotary;
        amr_motor_read_rotate_audit(&rotary);
        if(rotate_audit_fixture && index==0x1018u){rotate_identity_reads[node]++;}
        if(rotate_audit_fixture && node==4u && rotary.enabled && !rotary.complete &&
           rotary.samples[rotary.next].index==index && rotary.samples[rotary.next].subindex==data[3]){
            const uint8_t length=rotary.samples[rotary.next].expected_size;
            f.data[0]=length==1u?0x4fu:length==2u?0x4bu:0x43u;
            value=index==0x6041u?0x5637u:index==0x6040u?0x000fu:
                index==0x6060u || index==0x6061u?3u:index==0x6080u?5001u:
                index==0x60ffu || index==0x606cu?0u:
                index==0x6083u || index==0x6084u?107374u:0x10u;
            if(rotate_audit_failure==1u && index==0x1018u && data[3]==4u){f.data[0]=0x80u;value=0x06090011u;}
            if(rotate_audit_failure==1u && index==0x6080u){f.data[0]=0x4fu;}
            if(rotate_audit_failure==2u && index==0x607fu){return AMR_OK;}
            goto reply;
        }
        amr_lift_audit_t audit;
        amr_motor_read_lift_audit(&audit);
        if(audit_fixture && index==0x1018u){audit_identity_reads[node]++;}
        if(audit_fixture && node==3u && audit.enabled && !audit.complete &&
           audit.samples[audit.next].index==index && audit.samples[audit.next].subindex==data[3]){
            const uint8_t length=audit.samples[audit.next].expected_size;
            f.data[0]=length==1u?0x4fu:length==2u?0x4bu:0x43u;
            value=index==0x6041u?0x5637u:index==0x6040u?0x000fu:
                index==0x2010u && (data[3]==1u || data[3]==0x0du)?0xffffu:
                index==0x6410u && data[3]==0x17u?1u:0x10u;
            if(audit_failure==1u && index==0x6410u && data[3]==0x17u){f.data[0]=0x80u;value=0x06020000u;}
            if(audit_failure==1u && index==0x6410u && data[3]==0x12u){f.data[0]=0x4fu;}
            if(audit_failure==2u && index==0x607fu){return AMR_OK;}
            goto reply;
        }
        switch (index) {
        case 0x60ffu:
            target_reads[node]++;
            if(short_target){f.data[0]=0x4bu;}
            break;
        case 0x6041u: value = 0x5637u; sw_reads[node]++; break;
        case 0x6061u: value = 3u; break;
        case 0x6083u: case 0x6084u: value = 107374u; break;
        case 0x606cu:
            velocity_reads[node]++;
            if (failure == 3u) { return AMR_OK; }
            if (failure == 4u) { return AMR_ERR_BUSY; }
            value = (uint32_t)velocity[node];
            if (failure == 1u) { f.data[0] = 0x80u; value = 0x06020000u; }
            if (failure == 2u) { f.data[0] = 0x4bu; }
            break;
        case 0x6063u:
            position_reads[node]++;
            value=node==1u?(uint32_t)-123456:654321u;
            if(failure==6u){f.data[0]=0x80u;value=0x06020000u;}
            if(failure==7u){f.data[0]=0x4bu;}
            if(failure==8u){return AMR_OK;}
            if(failure==9u){return AMR_ERR_BUSY;}
            break;
        case 0x1801u:
            config_reads[node]++;
            if (data[3] == 1u) { value = 0x280u + node; }
            if (data[3] == 2u) { value = 255u; f.data[0] = 0x4fu; }
            if (data[3] == 3u) { value = 100u; f.data[0] = 0x4bu; }
            if (data[3] == 5u) { value = 0u; f.data[0] = 0x4bu; }
            break;
        default: break;
        }
    } else { writes++; f.data[0] = 0x60u; }
reply:
    f.data[4] = (uint8_t)value;
    f.data[5] = (uint8_t)(value >> 8);
    f.data[6] = (uint8_t)(value >> 16);
    f.data[7] = (uint8_t)(value >> 24);
    /* Drive replies can leave nonzero bytes beyond the declared SDO size. */
    if(audit_fixture && node==3u && index==0x2010u &&
       (data[3]==1u || data[3]==0x0du) && f.data[0]==0x4bu){
        f.data[6]=f.data[7]=0xffu;
    }
    if(rotate_audit_fixture && node==4u && index==0x6060u && f.data[0]==0x4fu){
        f.data[5]=f.data[6]=f.data[7]=0xffu;
    }
    if (reply_count < 16u) {
        reply_at[reply_count]=clock_us+1000u+
            (index==0x6063u?position_reply_delay_ms*1000u:0u);
        replies[reply_count++] = f;
    }
    return AMR_OK;
}

static void run_ms(unsigned milliseconds)
{
    unsigned i, n;
    for (i = 0u; i < milliseconds; i++) {
        clock_us += 1000u;
        n = reply_count; reply_count = 0u;
        for (unsigned j = 0u; j < n; j++) {
            if(amr_time_reached(clock_us,reply_at[j]))amr_canopen_rx(&replies[j], clock_us);
            else {replies[reply_count]=replies[j];reply_at[reply_count++]=reply_at[j];}
        }
        amr_canopen_update(clock_us);
        amr_motor_update(clock_us);
        if(poll_trace){
            amr_motor_status_t st;amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
            const uint32_t age=clock_us-st.last_sw;
            if(age>trace_max_sw_age){trace_max_sw_age=age;}
        }
        if(rotate_audit_fixture && i%10u==0u){
            amr_can_frame_t fb={.id=0x284u,.dlc=8u};
            if(rotate_moving){fb.data[4]=1u;}
            amr_canopen_rx(&fb,clock_us);
        }
    }
}

static amr_can_tx_result_t send_result(uint32_t id,const uint8_t *data,uint8_t dlc)
{
    if(poll_trace && status_busy_budget && id==0x601u && dlc==8u &&
       data[0]==0x40u && data[1]==0x41u && data[2]==0x60u){
        --status_busy_budget;return (amr_can_tx_result_t){AMR_ERR_BUSY,0u,true};
    }
    if(rotate_audit_fixture && rotate_audit_failure==3u && id==0x604u && data[0]==0x40u &&
       data[1]==0x18u && data[2]==0x10u){
        rotate_identity_reads[4]++;
        return (amr_can_tx_result_t){AMR_ERR_BUSY,0u,true};
    }
    if(audit_fixture && audit_failure==3u && id==0x603u && data[0]==0x40u &&
       data[1]==0x18u && data[2]==0x10u){
        audit_identity_reads[3]++;
        return (amr_can_tx_result_t){AMR_ERR_BUSY,0u,true};
    }
    if(failure==10u && dlc==8u && id>=0x601u && id<=0x604u &&
       data[0]==0x40u && data[1]==0x63u && data[2]==0x60u){
        position_reads[id-0x600u]++;
        return (amr_can_tx_result_t){AMR_ERR_BUSY,0u,true};
    }
    if (failure==5u && dlc==8u && id>=0x601u && id<=0x604u &&
        data[0]==0x40u && data[1]==0x6cu && data[2]==0x60u) {
        velocity_reads[id-0x600u]++;
        return (amr_can_tx_result_t){AMR_ERR_BUSY,0u,true};
    }
    const amr_rc_t rc=send_frame(id,data,dlc);
    if(poll_trace && rc==AMR_OK && id==0x601u && dlc==8u && data[0]==0x40u){
        const uint16_t obj=(uint16_t)(data[1]|((uint16_t)data[2]<<8));
        if((obj==0x6041u || obj==0x60ffu) && poll_trace_count<32u){poll_trace_objects[poll_trace_count++]=obj;}
    }
    return (amr_can_tx_result_t){rc,rc==AMR_OK ? 1u : 0u,false};
}

void test_motor_velocity_poll(void)
{
    const amr_canopen_bus_ops_t ops = {.send = send_frame,.send_result=send_result};
    amr_motor_status_t left, right;
    state_drive_velocity_t view;
    amr_chassis_params_t params = {100, 785, 227u, 100u, true};
    unsigned previous, baseline_writes;
    memset(velocity_reads, 0, sizeof(velocity_reads));
    memset(position_reads,0,sizeof(position_reads));
    memset(target_reads,0,sizeof(target_reads));short_target=false;
    memset(config_reads, 0, sizeof(config_reads));
    memset(sw_reads, 0, sizeof(sw_reads));
    reply_count = writes = failure = 0u; clock_us = 0u;
    velocity[1] = -1076520; velocity[2] = 1076520;
    amr_canopen_init(&ops);
    TEST_EQ(amr_motor_init(), AMR_OK);
    amr_motor_read_status(AMR_MOTOR_LIFT,&left);
    TEST_CHECK(!left.target_cmd_seen && left.last_target_cmd==0u);
    TEST_EQ(amr_motor_start(15u, 0u), AMR_OK);
    run_ms(8000u);
    TEST_BEGIN("默认关闭，不干扰原有初始化和健康读取");
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    TEST_EQ(left.state, AMR_MOTOR_ST_READY);
    TEST_EQ(velocity_reads[1], 0u);
    TEST_EQ(config_reads[1], 0u);
    baseline_writes = writes;
    amr_motor_enable_velocity_poll(true);
    run_ms(1000u);
    TEST_BEGIN("单一SDO消费、只读补采、发送参数只读核对");
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &right);
    TEST_CHECK(left.velocity_sdo_seen && right.velocity_sdo_seen);
    TEST_EQ(left.velocity_sdo, -1076520);
    TEST_CHECK(!left.fb_seen && left.last_fb == 0u && left.velocity == 0);
    TEST_EQ(left.tpdo2_config_valid, 15u);
    TEST_EQ(left.tpdo2_config[0], 0x281u);
    TEST_EQ(left.tpdo2_config[1], 255u);
    TEST_EQ(left.tpdo2_config[2], 100u);
    TEST_EQ(left.tpdo2_config[3], 0u);
    TEST_EQ(config_reads[1], 4u);
    TEST_CHECK(velocity_reads[1] >= 18u && velocity_reads[1] <= 21u);
    TEST_EQ(velocity_reads[3], 0u); TEST_EQ(velocity_reads[4], 0u);
    TEST_EQ(writes, baseline_writes);
    TEST_EQ(left.status_word, 0x5637u);
    TEST_CHECK(sw_reads[1] > 5u);
    amr_drive_status_capture(&left, &right, &params, clock_us, &view);
    TEST_CHECK(amr_drive_status_valid(&view, clock_us));
    TEST_EQ(view.linear, 276);
    TEST_EQ(view.angular, 0);
    TEST_BEGIN("新鲜TPDO存在时暂停补采，TPDO停发后恢复补采");
    previous = velocity_reads[1];
    for (unsigned node = 1u; node <= 2u; node++) {
        amr_can_frame_t frame = {0};
        frame.id = 0x280u + node; frame.dlc = 8u;
        amr_canopen_rx(&frame, clock_us);
    }
    run_ms(20u);
    TEST_EQ(velocity_reads[1], previous);
    run_ms(100u);
    TEST_CHECK(velocity_reads[1] > previous);
    TEST_BEGIN("远端中止与错误长度，不污染状态字或TPDO缓存");
    failure = 1u; run_ms(100u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    TEST_CHECK(!left.velocity_sdo_seen && left.velocity_sdo_errors > 0u);
    TEST_EQ(left.status_word, 0x5637u);
    failure = 2u; run_ms(100u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    TEST_CHECK(!left.velocity_sdo_seen);
    failure = 0u; run_ms(100u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    TEST_CHECK(left.velocity_sdo_seen);
    TEST_BEGIN("超时按原SDO退避，源失效，恢复后重新有效");
    failure = 3u; run_ms(250u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &right);
    amr_drive_status_capture(&left, &right, &params, clock_us, &view);
    TEST_CHECK(!amr_drive_status_valid(&view, clock_us));
    failure = 0u; run_ms(300u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left);
    amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &right);
    amr_drive_status_capture(&left, &right, &params, clock_us, &view);
    TEST_CHECK(amr_drive_status_valid(&view, clock_us));
    TEST_BEGIN("BUSY尝试限频、可关闭、不会追加配置写入");
    previous = velocity_reads[1]; failure = 4u; run_ms(200u);
    TEST_CHECK(velocity_reads[1] - previous <= 5u);
    TEST_BEGIN("发送门禁延后可在下一tick重试，不在50ms的同一相位永久饥饿");
    failure=5u;previous=velocity_reads[1];run_ms(70u);
    TEST_CHECK(velocity_reads[1]-previous>=10u);
    TEST_CHECK(velocity_reads[1]-previous<=71u);
    failure=0u;run_ms(20u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(left.velocity_sdo_seen);
    TEST_CHECK(amr_time_diff(clock_us,left.last_velocity_sdo)<50000u);
    amr_motor_enable_velocity_poll(false);
    previous = velocity_reads[1]; failure = 0u; run_ms(200u);
    TEST_EQ(velocity_reads[1], previous);
    TEST_EQ(config_reads[1], 4u);
    TEST_EQ(writes, baseline_writes);
    TEST_BEGIN("6063静止位置独立补采，与606C共享SDO但不污染TPDO");
    TEST_EQ(position_reads[1],0u);
    amr_motor_enable_velocity_poll(true);
    amr_motor_enable_position_poll(true);
    previous=velocity_reads[1];run_ms(1000u);
    amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    amr_motor_read_status(AMR_MOTOR_WALK_RIGHT,&right);
    TEST_CHECK(left.position_sdo_seen && right.position_sdo_seen);
    TEST_EQ(left.position_sdo,-123456);TEST_EQ(right.position_sdo,654321);
    TEST_CHECK(position_reads[1]>=98u && position_reads[1]<=101u);
    TEST_CHECK(velocity_reads[1]>previous+15u);
    TEST_EQ(position_reads[3],0u);TEST_EQ(position_reads[4],0u);
    TEST_EQ(left.position_inc,0);TEST_EQ(left.status_word,0x5637u);
    TEST_CHECK(amr_time_diff(clock_us,left.last_position_sdo)<100000u);
    TEST_EQ(writes,baseline_writes);
    TEST_BEGIN("静止无TPDO：SDO真实新样本支撑50Hz里程计，速度补采不饥饿");
    {
        amr_drive_odometry_t odometry={0};
        state_drive_odometry_t pose;
        amr_wheel_odom_clock_t ros_clock={0};
        amr_wheel_odom_message_t message;
        unsigned published=0;
        const unsigned velocity_before=velocity_reads[1];
        velocity[1]=velocity[2]=0;
        for(unsigned i=0;i<65u;i++){
            run_ms(AMR_WHEEL_ODOM_PUBLISH_PERIOD_MS);
            amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
            amr_motor_read_status(AMR_MOTOR_WALK_RIGHT,&right);
            amr_drive_status_capture(&left,&right,&params,clock_us,&view);
            amr_drive_odom_capture(&odometry,&left,&right,&params,clock_us,&pose);
            if(i>=15u){
                const uint64_t epoch=UINT64_C(1792050000000000000)+(uint64_t)clock_us*1000u;
                if(amr_wheel_odom_message(&pose,&view,clock_us,epoch,&ros_clock,&message)){
                    published++;
                    TEST_CHECK(message.x==0 && message.y==0 && message.linear_x==0);
                }
            }
        }
        TEST_EQ(published,50u);
        TEST_CHECK(velocity_reads[1]>=velocity_before+20u);
        TEST_EQ(writes,baseline_writes);
        velocity[1]=-1076520;velocity[2]=1076520;
    }
    TEST_BEGIN("6063中止、长度、超时、门控延后均保持原缓存边界");
    failure=6u;run_ms(100u);amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(!left.position_sdo_seen && left.position_sdo_errors>0u);
    failure=7u;run_ms(100u);amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(!left.position_sdo_seen);
    failure=0u;run_ms(100u);amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(left.position_sdo_seen);
    failure=8u;run_ms(250u);amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(!left.position_sdo_seen || amr_time_diff(clock_us,left.last_position_sdo)>=100000u);
    failure=0u;run_ms(300u);
    previous=position_reads[1];failure=9u;run_ms(200u);
    TEST_CHECK(position_reads[1]-previous<=21u);
    failure=10u;previous=position_reads[1];run_ms(70u);
    TEST_CHECK(position_reads[1]-previous>=10u && position_reads[1]-previous<=71u);
    failure=0u;run_ms(100u);amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
    TEST_CHECK(left.position_sdo_seen);
    amr_motor_enable_position_poll(false);amr_motor_enable_velocity_poll(false);
    previous=position_reads[1];run_ms(200u);TEST_EQ(position_reads[1],previous);
    TEST_EQ(writes,baseline_writes);
    TEST_BEGIN("顶升60FF独立补采只读、原始请求时间、畸形回读不续期");
    amr_motor_status_t lift;
    amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_CHECK(lift.target_cmd_seen);
    TEST_CHECK(lift.last_target_cmd<clock_us);
    previous=target_reads[3];amr_motor_enable_lift_target_poll(true);run_ms(300u);
    TEST_CHECK(target_reads[3]-previous>=5u && target_reads[3]-previous<=8u);
    amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_CHECK(amr_time_diff(clock_us,lift.last_target_cmd)<60000u);
    const amr_time_us_t last_target=lift.last_target_cmd;
    short_target=true;run_ms(200u);amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_EQ(lift.last_target_cmd,last_target);
    short_target=false;run_ms(100u);amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_CHECK(lift.last_target_cmd!=last_target);
    amr_motor_enable_lift_target_poll(false);
    TEST_EQ(writes,baseline_writes);

    TEST_BEGIN("顶升参数核查默认关闭，单一SDO消费者及有限只读扫描");
    audit_fixture=true;audit_failure=0u;
    memset(audit_identity_reads,0,sizeof(audit_identity_reads));
    amr_lift_audit_t audit;
    amr_motor_read_lift_audit(&audit);
    TEST_CHECK(!audit.enabled && !audit.complete && audit.next==0u);
    run_ms(300u);TEST_EQ(audit_identity_reads[3],0u);
    previous=writes;
    amr_motor_enable_lift_target_poll(true);amr_motor_enable_lift_audit(true);
    amr_can_frame_t moving={.id=0x283u,.dlc=8u};
    moving.data[4]=1u;amr_canopen_rx(&moving,clock_us);
    run_ms(200u);amr_motor_read_lift_audit(&audit);
    TEST_EQ(audit.next,0u);TEST_EQ(audit_identity_reads[3],0u);
    moving.data[4]=0u;amr_canopen_rx(&moving,clock_us);
    run_ms(1000u);amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.complete && audit.next==AMR_LIFT_AUDIT_FIELDS);
    for(unsigned i=0;i<AMR_LIFT_AUDIT_FIELDS;i++){
        TEST_CHECK(audit.samples[i].completed && audit.samples[i].valid);
        TEST_EQ(audit.samples[i].rc,AMR_OK);
        TEST_CHECK(amr_time_reached(audit.samples[i].received_at,audit.samples[i].requested_at));
    }
    TEST_EQ(writes,previous);
    TEST_EQ(audit.samples[14].raw_value,0xffffu);
    TEST_EQ(audit.samples[15].raw_value,0xffffu);
    TEST_EQ(audit_identity_reads[1],0u);TEST_EQ(audit_identity_reads[2],0u);TEST_EQ(audit_identity_reads[4],0u);
    const unsigned finished_reads=audit_identity_reads[3];run_ms(300u);
    TEST_EQ(audit_identity_reads[3],finished_reads);
    amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_EQ(lift.state,AMR_MOTOR_ST_READY);TEST_EQ(lift.status_word,0x5637u);
    TEST_CHECK(amr_time_diff(clock_us,lift.last_target_cmd)<60000u);

    TEST_BEGIN("远端中止和短回读不污染状态字或停留在失败项");
    const uint32_t old_generation=audit.generation;
    audit_failure=1u;TEST_EQ(amr_motor_restart(AMR_MOTOR_LIFT,clock_us),AMR_OK);
    amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.generation!=old_generation && !audit.complete && !audit.samples[4].valid);
    run_ms(4500u);amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.complete);
    TEST_CHECK(!audit.samples[4].valid && audit.samples[4].abort==0x06020000u);
    TEST_CHECK(!audit.samples[6].valid && audit.samples[6].actual_size==1u);
    TEST_CHECK(audit.samples[7].valid && audit.samples[19].valid);
    amr_motor_read_status(AMR_MOTOR_LIFT,&lift);
    TEST_EQ(lift.state,AMR_MOTOR_ST_READY);TEST_EQ(lift.faults,0u);

    TEST_BEGIN("无响应、发送门控饥饿均有界且扫描继续，跨时钟回绕可工作");
    audit_failure=2u;TEST_EQ(amr_motor_restart(AMR_MOTOR_LIFT,clock_us),AMR_OK);
    run_ms(4500u);amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.complete && !audit.samples[11].valid && audit.samples[11].abort!=0u);
    TEST_CHECK(audit.samples[19].valid);
    audit_failure=3u;TEST_EQ(amr_motor_restart(AMR_MOTOR_LIFT,clock_us),AMR_OK);
    run_ms(6500u);amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.complete);
    for(unsigned i=0;i<4u;i++){TEST_CHECK(!audit.samples[i].valid && audit.samples[i].rc==AMR_ERR_BUSY);}
    TEST_CHECK(audit.samples[4].valid && audit.samples[19].valid);
    audit_failure=0u;
    TEST_EQ(amr_motor_init(),AMR_OK);
    amr_motor_read_lift_audit(&audit);TEST_CHECK(!audit.enabled && !audit.complete);
    clock_us=UINT32_MAX-3000000u;
    TEST_EQ(amr_motor_start(15u,clock_us),AMR_OK);
    amr_motor_enable_lift_audit(true);amr_motor_enable_lift_target_poll(true);
    run_ms(9000u);amr_motor_read_lift_audit(&audit);
    TEST_CHECK(audit.complete);
    for(unsigned i=0;i<AMR_LIFT_AUDIT_FIELDS;i++){TEST_CHECK(audit.samples[i].valid);}
    audit_fixture=false;audit_failure=0u;

    TEST_BEGIN("旋转node4扫描默认禁用、只有静止新鲜反馈才读取且不新增写入");
    rotate_audit_fixture=true;rotate_moving=false;rotate_audit_failure=0u;
    memset(rotate_identity_reads,0,sizeof(rotate_identity_reads));
    TEST_EQ(amr_motor_init(),AMR_OK);
    amr_rotate_audit_t rotary;
    amr_motor_read_rotate_audit(&rotary);
    TEST_CHECK(!rotary.enabled && !rotary.complete && rotary.next==0u && rotary.node_id==4u);
    TEST_EQ(amr_motor_start(15u,clock_us),AMR_OK);run_ms(4500u);
    TEST_EQ(rotate_identity_reads[4],0u);
    amr_motor_enable_rotate_target_poll(true);amr_motor_enable_rotate_audit(true);
    rotate_moving=true;run_ms(200u);amr_motor_read_rotate_audit(&rotary);
    TEST_EQ(rotary.next,0u);
    previous=writes;rotate_moving=false;run_ms(1700u);amr_motor_read_rotate_audit(&rotary);
    TEST_CHECK(rotary.complete && rotary.next==AMR_ROTATE_AUDIT_FIELDS);
    TEST_EQ(rotary.samples[4].raw_value,3u); /* Ignore high-byte padding. */
    for(unsigned i=0;i<AMR_ROTATE_AUDIT_FIELDS;i++){
        TEST_CHECK(rotary.samples[i].completed && rotary.samples[i].valid);
        TEST_EQ(rotary.samples[i].rc,AMR_OK);
    }
    TEST_EQ(writes,previous);
    TEST_EQ(rotate_identity_reads[1],0u);TEST_EQ(rotate_identity_reads[2],0u);TEST_EQ(rotate_identity_reads[3],0u);
    previous=rotate_identity_reads[4];run_ms(300u);TEST_EQ(rotate_identity_reads[4],previous);
    amr_motor_status_t rot;amr_motor_read_status(AMR_MOTOR_ROTATE,&rot);
    TEST_EQ(rot.state,AMR_MOTOR_ST_READY);TEST_EQ(rot.status_word,0x5637u);TEST_EQ(rot.faults,0u);
    TEST_CHECK(amr_time_diff(clock_us,rot.last_target_cmd)<60000u);

    TEST_BEGIN("旋转中止/短宽度/超时/门控饥饿均记录并继续，不污染健康状态");
    const uint32_t rotate_generation=rotary.generation;
    rotate_audit_failure=1u;TEST_EQ(amr_motor_restart(AMR_MOTOR_ROTATE,clock_us),AMR_OK);
    run_ms(5000u);amr_motor_read_rotate_audit(&rotary);
    TEST_CHECK(rotary.generation!=rotate_generation && rotary.complete);
    TEST_CHECK(!rotary.samples[3].valid && rotary.samples[3].abort==0x06090011u);
    TEST_CHECK(!rotary.samples[7].valid && rotary.samples[7].actual_size==1u);
    TEST_CHECK(rotary.samples[8].valid && rotary.samples[23].valid);
    rotate_audit_failure=2u;TEST_EQ(amr_motor_restart(AMR_MOTOR_ROTATE,clock_us),AMR_OK);
    run_ms(5000u);amr_motor_read_rotate_audit(&rotary);
    TEST_CHECK(rotary.complete && !rotary.samples[6].valid && rotary.samples[6].abort!=0u);
    TEST_CHECK(rotary.samples[23].valid);
    rotate_audit_failure=3u;TEST_EQ(amr_motor_restart(AMR_MOTOR_ROTATE,clock_us),AMR_OK);
    run_ms(7500u);amr_motor_read_rotate_audit(&rotary);TEST_CHECK(rotary.complete);
    for(unsigned i=0;i<4u;i++){TEST_CHECK(!rotary.samples[i].valid && rotary.samples[i].rc==AMR_ERR_BUSY);}
    TEST_CHECK(rotary.samples[4].valid && rotary.samples[23].valid);
    amr_motor_read_status(AMR_MOTOR_ROTATE,&rot);
    TEST_EQ(rot.state,AMR_MOTOR_ST_READY);TEST_EQ(rot.status_word,0x5637u);TEST_EQ(rot.faults,0u);
    rotate_audit_failure=0u;TEST_EQ(amr_motor_init(),AMR_OK);
    amr_motor_read_rotate_audit(&rotary);TEST_CHECK(!rotary.enabled && !rotary.complete);
    rotate_audit_fixture=false;
    TEST_BEGIN("status poll: three temporary BUSY deferrals must not consume object slots");
    {
        uint16_t baseline[6];
        audit_fixture=rotate_audit_fixture=false;failure=0;
        for(unsigned round=0;round<2;round++){
            poll_trace=false;status_busy_budget=0;reply_count=0;clock_us=0;
            amr_canopen_init(&ops);TEST_EQ(amr_motor_init(),AMR_OK);
            TEST_EQ(amr_motor_start(15u,0),AMR_OK);run_ms(8000u);
            poll_trace_count=0;trace_max_sw_age=0;poll_trace=true;status_busy_budget=round?3u:0u;
            run_ms(5000u);poll_trace=false;
            TEST_CHECK(poll_trace_count>=6u);TEST_EQ(status_busy_budget,0u);
            printf("status polling round=%u max_status_age_us=%lu\n",round,(unsigned long)trace_max_sw_age);
            TEST_CHECK(trace_max_sw_age<1500000u);
            for(unsigned i=0;i<6u;i++){
                if(round==0){baseline[i]=poll_trace_objects[i];}
                else{TEST_EQ(poll_trace_objects[i],baseline[i]);}
            }
        }
    }
    TEST_BEGIN("slow position SDO must not starve fresh velocity at standstill");
    {
        reply_count=0;clock_us=0;failure=0;poll_trace=false;
        amr_canopen_init(&ops);TEST_EQ(amr_motor_init(),AMR_OK);
        TEST_EQ(amr_motor_start(15u,0),AMR_OK);run_ms(8000u);
        velocity[1]=velocity[2]=0;
        amr_motor_enable_velocity_poll(true);amr_motor_enable_position_poll(true);
        position_reply_delay_ms=20u;run_ms(300u);
        const unsigned positions_before=position_reads[1],velocities_before=velocity_reads[1];
        uint32_t max_age=0;
        for(unsigned i=0;i<1200u;i++){
            run_ms(1u);
            for(unsigned role=0;role<2u;role++){
                amr_motor_status_t st;amr_motor_read_status((amr_motor_role_t)role,&st);
                const uint32_t age=amr_time_diff(clock_us,st.last_velocity_sdo);
                if(age>max_age)max_age=age;
                TEST_CHECK(st.velocity_sdo_seen && age<100000u);
            }
        }
        TEST_CHECK(position_reads[1]>positions_before+10u);
        TEST_CHECK(velocity_reads[1]>velocities_before+15u);
        printf("slow position SDO max_velocity_age_us=%lu\n",(unsigned long)max_age);
        position_reply_delay_ms=0u;run_ms(100u);
    }
}
