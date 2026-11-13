#ifndef AMR_ENABLE_VELOCITY_TOPICS
#define AMR_ENABLE_VELOCITY_TOPICS 0
#endif
#include "microros_task.h"
#include "agent_link_monitor.h"
#include "trace_history.h"
#include "ethernetif.h"
#include "startup_supervisor.h"
#include "safety_supervisor.h"
#include "rotate_runtime.h"
#if AMR_ENABLE_VELOCITY_TOPICS
#include "velocity_state.h"
#include "velocity_topics.h"
#include "mechanism_topics.h"
#include <geometry_msgs/msg/twist.h>
#include <amr_msgs/msg/mechanism_command.h>
#include <amr_msgs/msg/firmware_diagnostics.h>
#include <std_srvs/srv/trigger.h>
#include <std_msgs/msg/byte_multi_array.h>
#include <std_msgs/msg/u_int64_multi_array.h>
#include <stdio.h>
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
#include "rotate_ros_action.h"
#endif
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
#include "lift_ros_action.h"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "lwip/netif.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#if AMR_ENABLE_VELOCITY_TOPICS
#include "microros_service_wait.h"
#endif
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#if !AMR_ENABLE_VELOCITY_TOPICS
#include <amr_msgs/msg/motion_command.h>
#endif
#include <nav_msgs/msg/odometry.h>
#include <uxr/client/config.h>
#include <amr_msgs/msg/safety_state.h>
#include <amr_msgs/msg/mechanism_state.h>
#include <amr_msgs/msg/battery_state.h>
#include <amr_msgs/msg/system_status.h>
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
#include <amr_msgs/msg/light_command.h>
#endif
#include <string.h>

#include "allocator.h"
#include "cmd_snapshot.h"
#include "host_link.h"
#include "host_command_gate.h"
#if defined(AMR_FUNCTION_DEMO) && AMR_FUNCTION_DEMO
#include "function_demo_config.h"
#endif
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
#include "lift_runtime.h"
#endif
#include "net.h"
#include "state_snapshot.h"
#include "safety_status.h"
#include "mechanism_status.h"
#include "drive_status.h"
#include "drive_odometry.h"
#include "wheel_odom_message.h"
#include "wheel_odom_config.h"
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
#include "light_command.h"
#endif
#include "bms_status.h"
#include "udp_transport.h"
#include "watchdog.h"
#include "watchdog_service.h"

/* All ROS entities and message buffers have a single owner: this task. */
/* SWD evidence remains across session teardown/reconnect; cleared only at boot. */
static amr_agent_monitor_t s_agent_monitor;
static bool state_publish_requires_reconnect(amr_agent_exit_t reason,rcl_ret_t rc)
{
    if(rc!=RCL_RET_OK){
        uint32_t event[16]={0x0304u,(uint32_t)reason,(uint32_t)rc,(uint32_t)xTaskGetTickCount()};
        const char *error=rcl_get_error_string().str;
        if(error){char *text=(char*)&event[4];for(unsigned i=0;i<47&&error[i];i++)text[i]=error[i];}
        amr_trace_record(AMR_TRACE_EVENT,event,sizeof(event),(uint32_t)xTaskGetTickCount()*1000u);
    }
    if(rc!=RCL_RET_OK){rcl_reset_error();}
    return amr_agent_state_publish_result(&s_agent_monitor,reason,
        rc==RCL_RET_OK,(int32_t)rc);
}
static void record_agent_exit(amr_agent_exit_t reason,int32_t code)
{
    static amr_startup_status_t startup;
    amr_startup_read(&startup);
    amr_agent_exit_snapshot_t snapshot={.stamp_ms=(uint32_t)xTaskGetTickCount(),
        .reason=(uint32_t)reason,.code=code,.startup_blocks=startup.decision.blocks,
        .permits=startup.decision.permits,.action_epoch=startup.action_epoch,
        .recovery_epoch=startup.recovery_epoch};
#if AMR_ENABLE_VELOCITY_TOPICS
    mechanism_boot_t boot;amr_mechanism_topics_read(&boot);
    snapshot.init_state=(uint32_t)boot.phase;snapshot.init_reason=boot.reason;
#endif
    amr_agent_monitor_exit(&s_agent_monitor,&snapshot);
    amr_udp_trace_t udp;amr_microros_udp_trace(&udp);
    uint32_t fields[38]={snapshot.reason,(uint32_t)code,snapshot.stamp_ms,
        snapshot.startup_blocks,snapshot.permits,snapshot.init_state,snapshot.init_reason,
        s_agent_monitor.probe_attempts,s_agent_monitor.probe_failures,
        udp.writes_failed,udp.reads_failed,udp.read_timeouts,(uint32_t)udp.last_errno,udp.last_operation,
        amr_trace_overwritten()};
    for(unsigned i=0;i<5;i++){
        fields[15+i]=s_agent_monitor.publish_failures[i];
        fields[20+i]=s_agent_monitor.publish_consecutive[i];
        fields[25+i]=(uint32_t)s_agent_monitor.publish_last_error[i];
    }
    const amr_eth_stats_t *eth=amr_ethernetif_stats();
    fields[30]=eth->rx_frames;fields[31]=eth->tx_frames;fields[32]=eth->tx_timeout;
    fields[33]=eth->dma_errors;fields[34]=eth->rx_alloc_fail;fields[35]=eth->rx_pbuf_fail;
    fields[36]=eth->rx_link_errors;fields[37]=eth->rx_buffer_unavailable;
    amr_trace_freeze(AMR_TRACE_DISCONNECT,fields,sizeof(fields),snapshot.stamp_ms*1000u);
}
#if AMR_ENABLE_VELOCITY_TOPICS
static uint8_t s_trace_bytes[AMR_TRACE_TX_MAX];
static uint64_t s_trace_ack_values[2];
static std_msgs__msg__ByteMultiArray s_trace_message;
static std_msgs__msg__UInt64MultiArray s_trace_ack_message;
static void trace_ack_callback(const void *raw)
{
    const std_msgs__msg__UInt64MultiArray *ack=raw;
    if(ack && ack->data.size==2 && ack->data.data[1]<=UINT32_MAX){
        (void)amr_trace_ack(ack->data.data[0],(uint32_t)ack->data.data[1]);
    }
}
static geometry_msgs__msg__Twist s_command;
static amr_msgs__msg__MechanismCommand s_axis_command;
static amr_msgs__msg__FirmwareDiagnostics s_diagnostics;
static std_srvs__srv__Trigger_Request s_reset_request;
static std_srvs__srv__Trigger_Response s_reset_response;
static rmw_request_id_t s_reset_header;
static bool s_reset_waiting;
static amr_time_us_t s_reset_at;
static char s_reset_text[128];

static bool reset_reply(rcl_service_t *service,rmw_request_id_t *header,
    bool success,const char *reason,uint32_t blocks)
{
    s_reset_response.success=success;
    (void)snprintf(s_reset_text,sizeof(s_reset_text),"%s blocks=0x%08lx",reason,(unsigned long)blocks);
    s_reset_response.message.data=s_reset_text;
    s_reset_response.message.size=strlen(s_reset_text);
    s_reset_response.message.capacity=sizeof(s_reset_text);
    if(rcl_send_response(service,header,&s_reset_response)!=RCL_RET_OK){rcl_reset_error();return false;}
    return true;
}
/* Nonblocking service ownership: Supervisor performs the transaction. No
 * callback sleeps or networking under its critical section; odom keeps running. */
static bool reset_service_tick(rcl_service_t *service,amr_time_us_t now,bool request_ready)
{
    if(s_reset_waiting){
        amr_startup_status_t status;amr_startup_read(&status);
        if(status.remote_reset_result!=SS_RESET_PENDING){
            s_reset_waiting=false;
            const bool success=status.remote_reset_result==SS_RESET_ACCEPTED;
            return reset_reply(service,&s_reset_header,success,success?"RECOVERED_NO_HOME":"REJECTED",status.remote_reset_blocks);
        }
        if(amr_time_diff(now,s_reset_at)>=1500000u){
            amr_startup_cancel_remote_reset();s_reset_waiting=false;
            return reset_reply(service,&s_reset_header,false,"TIMEOUT",0);
        }
    }
    if(!request_ready){return true;}
    rmw_request_id_t header={0};
    const rcl_ret_t take=rcl_take_request(service,&header,&s_reset_request);
    if(take==RCL_RET_SERVICE_TAKE_FAILED){return true;}
    if(take!=RCL_RET_OK){rcl_reset_error();return false;}
    if(s_reset_waiting){return reset_reply(service,&header,false,"BUSY",0);}
    const amr_rc_t rc=amr_startup_request_remote_reset(now);
    if(rc!=AMR_OK){return reset_reply(service,&header,false,rc==AMR_ERR_BUSY?"BUSY":"NOT_READY",0);}
    s_reset_header=header;s_reset_at=now;s_reset_waiting=true;return true;
}
static bool soft_estop_service_tick(rcl_service_t *service)
{
    rmw_request_id_t header={0};
    const rcl_ret_t take=rcl_take_request(service,&header,&s_reset_request);
    if(take==RCL_RET_SERVICE_TAKE_FAILED){return true;}
    if(take!=RCL_RET_OK){rcl_reset_error();return false;}
    /* Latch/invalidate before responding. Recovery cannot win this request. */
    amr_startup_cancel_remote_reset();
    amr_safety_soft_estop();
    cmd_snapshot_invalidate();
    return reset_reply(service,&header,true,"SOFT_ESTOP_LATCHED",0);
}
static const rmw_qos_profile_t s_velocity_qos={
    .history=RMW_QOS_POLICY_HISTORY_KEEP_LAST,.depth=1,
    .reliability=RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    .durability=RMW_QOS_POLICY_DURABILITY_VOLATILE,
    .deadline={0,0},.lifespan={0,0},
    .liveliness=RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    .liveliness_lease_duration={0,0},.avoid_ros_namespace_conventions=false};
static void mechanism_callback(const void *incoming)
{
    const amr_msgs__msg__MechanismCommand *msg=incoming;
    if(msg==NULL){return;}
    const amr_mechanism_input_t input={msg->lift_velocity,msg->rotate_velocity};
    (void)amr_velocity_topics_mechanism(&input,(uint32_t)xTaskGetTickCount()*1000u);
}
#else
static amr_msgs__msg__MotionCommand s_command;
#endif
static nav_msgs__msg__Odometry s_wheel_odom;
static state_drive_odometry_t s_odom_pose;
static state_drive_velocity_t s_odom_velocity;
static amr_wheel_odom_clock_t s_odom_clock;
static volatile bool s_time_synced;
static bool s_have_odom_publication;
bool amr_microros_clock_ready(void) { return s_time_synced; }
static amr_time_us_t s_last_odom_publication;
static char s_odom_frame[]=AMR_WHEEL_ODOM_FRAME;
static char s_odom_child_frame[]=AMR_WHEEL_ODOM_CHILD_FRAME;
#if UXR_CONFIG_CUSTOM_TRANSPORT_MTU < 1024
#error "Standard Odometry needs the regenerated MTU1024 micro-ROS library"
#endif
static amr_msgs__msg__SafetyState s_safety_state;
static amr_msgs__msg__MechanismState s_mechanism_state;
static amr_msgs__msg__BatteryState s_battery_state;
static amr_msgs__msg__SystemStatus s_system_status;
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
static amr_msgs__msg__LightCommand s_light_command;
static amr_light_command_state_t s_light_state;
#endif

static rcl_ret_t state_publisher_init(rcl_publisher_t *pub,rcl_node_t *node,
    const rosidl_message_type_support_t *type,const char *topic)
{
#if AMR_ENABLE_VELOCITY_TOPICS
    return rclc_publisher_init(pub,node,type,topic,&s_velocity_qos);
#else
    return rclc_publisher_init_best_effort(pub,node,type,topic);
#endif
}

static amr_time_us_t local_now_us(void)
{
    return (amr_time_us_t)((uint32_t)xTaskGetTickCount() * 1000u);
}

static void init_wheel_odom(void)
{
    /* Fixed-lifetime string storage: no assign/init allocation or message fini. */
    s_wheel_odom.header.frame_id.data=s_odom_frame;
    s_wheel_odom.header.frame_id.size=sizeof(s_odom_frame)-1u;
    s_wheel_odom.header.frame_id.capacity=sizeof(s_odom_frame);
    s_wheel_odom.child_frame_id.data=s_odom_child_frame;
    s_wheel_odom.child_frame_id.size=sizeof(s_odom_child_frame)-1u;
    s_wheel_odom.child_frame_id.capacity=sizeof(s_odom_child_frame);
    for(unsigned i=0;i<6;i++){
        s_wheel_odom.pose.covariance[i*7]=AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE;
        s_wheel_odom.twist.covariance[i*7]=AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE;
    }
    s_wheel_odom.pose.covariance[0]=s_wheel_odom.pose.covariance[7]=AMR_WHEEL_ODOM_POSITION_VARIANCE;
    s_wheel_odom.pose.covariance[35]=AMR_WHEEL_ODOM_YAW_VARIANCE;
    s_wheel_odom.twist.covariance[0]=AMR_WHEEL_ODOM_LINEAR_VARIANCE;
    s_wheel_odom.twist.covariance[35]=AMR_WHEEL_ODOM_ANGULAR_VARIANCE;
}
#if !AMR_ENABLE_VELOCITY_TOPICS
static uint32_t source_age(amr_time_us_t now,amr_time_us_t left,amr_time_us_t right,bool available)
{
    if(!available || !amr_time_reached(now,left) || !amr_time_reached(now,right)){return UINT32_MAX;}
    const uint32_t a=amr_time_diff(now,left),b=amr_time_diff(now,right);
    return (a>b?a:b)/1000u;
}
#endif
static rcl_ret_t publish_wheel_odom(rcl_publisher_t *publisher,bool *attempted)
{
    amr_wheel_odom_message_t msg;
    *attempted=false;
    if(!rmw_uros_epoch_synchronized()){return RCL_RET_OK;}
    const amr_time_us_t now=local_now_us();
    const uint64_t epoch=rmw_uros_epoch_nanos();
    if(!amr_wheel_odom_message(&s_odom_pose,&s_odom_velocity,now,
            epoch,&s_odom_clock,&msg)){return RCL_RET_OK;}
    s_wheel_odom.header.stamp.sec=msg.stamp_sec;
    s_wheel_odom.header.stamp.nanosec=msg.stamp_nanosec;
    s_wheel_odom.pose.pose.position.x=msg.x;s_wheel_odom.pose.pose.position.y=msg.y;
    s_wheel_odom.pose.pose.orientation.z=msg.qz;s_wheel_odom.pose.pose.orientation.w=msg.qw;
    s_wheel_odom.twist.twist.linear.x=msg.linear_x;
    s_wheel_odom.twist.twist.angular.z=msg.angular_z;
    s_wheel_odom.pose.covariance[0]=s_wheel_odom.pose.covariance[7]=
        msg.pose_degraded?AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE:AMR_WHEEL_ODOM_POSITION_VARIANCE;
    s_wheel_odom.pose.covariance[35]=msg.pose_degraded?
        AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE:AMR_WHEEL_ODOM_YAW_VARIANCE;
    s_wheel_odom.twist.covariance[0]=msg.twist_valid?
        AMR_WHEEL_ODOM_LINEAR_VARIANCE:AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE;
    s_wheel_odom.twist.covariance[35]=msg.twist_valid?
        AMR_WHEEL_ODOM_ANGULAR_VARIANCE:AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE;
    *attempted=true;
    const rcl_ret_t rc=rcl_publish(publisher,&s_wheel_odom,NULL);
    if(rc==RCL_RET_OK){s_last_odom_publication=local_now_us();s_have_odom_publication=true;}
    return rc;
}

#if AMR_ENABLE_VELOCITY_TOPICS
static void motion_callback(const void *incoming)
{
    const geometry_msgs__msg__Twist *msg=incoming;
    if(msg==NULL){return;}
    const amr_twist_input_t input={
        .linear={msg->linear.x,msg->linear.y,msg->linear.z},
        .angular={msg->angular.x,msg->angular.y,msg->angular.z}};
    (void)amr_velocity_topics_twist(&input,local_now_us());
}
#else
static void motion_callback(const void *incoming)
{
#if !AMR_HOST_COMMAND_CALLBACK_ENABLED
    /* This reviewed experimental image cannot execute chassis ROS commands. */
    (void)incoming;
#else
    const amr_msgs__msg__MotionCommand *msg = incoming;
    amr_host_motion_t command;

    if (msg == NULL) {
        return;
    }
#if defined(AMR_FUNCTION_DEMO) && AMR_FUNCTION_DEMO
    if (!amr_demo_velocity_permitted(msg->linear_mm_s, msg->angular_mrad_s)) {
        return;
    }
#endif
    command.seq = msg->seq;
    command.stamp_sec = msg->stamp.sec;
    command.stamp_nanosec = msg->stamp.nanosec;
    command.valid_for_ms = msg->valid_for_ms;
    command.linear_mm_s = msg->linear_mm_s;
    command.angular_mrad_s = msg->angular_mrad_s;
    command.mode = msg->mode;
    command.enable = msg->enable;
    (void)amr_host_link_receive(&command, local_now_us(),
                                rmw_uros_epoch_nanos());
#endif
}

#endif

#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
static void light_callback(const void *incoming)
{
    const amr_msgs__msg__LightCommand *msg = incoming;
    amr_light_command_t command;

    if (msg == NULL) {
        return;
    }
    command.seq = msg->seq; command.operation = msg->operation;
    command.valid_for_ms = msg->valid_for_ms; command.prio = msg->prio;
    memcpy(command.rgb, msg->rgb, sizeof(command.rgb));
    memcpy(command.mode, msg->mode, sizeof(command.mode));
    memcpy(command.freq_hz, msg->freq_hz, sizeof(command.freq_hz));
    (void)amr_light_command_apply(&s_light_state, &command, local_now_us());
}
#endif

#if AMR_ENABLE_VELOCITY_TOPICS
/* ROS interface uses named booleans; local safety snapshots retain bitmaps. */
static void fill_safety_state(const state_safety_t *state,amr_time_us_t now)
{
    s_safety_state.uptime_ms=(uint32_t)xTaskGetTickCount();
    s_safety_state.data_valid=amr_safety_status_valid(state,now);
    s_safety_state.lift_upper_active=(state->di_bits&(1u<<0))!=0;
    s_safety_state.lift_lower_active=(state->di_bits&(1u<<1))!=0;
    s_safety_state.rotate_zero_active=(state->di_bits&(1u<<2))!=0;
    s_safety_state.reset_button_pressed=(state->di_bits&(1u<<3))!=0;
    s_safety_state.bumper_front_active=(state->di_bits&(1u<<4))!=0;
    s_safety_state.bumper_rear_active=(state->di_bits&(1u<<5))!=0;
    s_safety_state.input_in12_active=(state->di_bits&(1u<<6))!=0;
    s_safety_state.estop_pressed=(state->di_bits&(1u<<7))!=0;
    s_safety_state.output_out00_enabled=(state->do_bits&(1u<<0))!=0;
    s_safety_state.output_out01_enabled=(state->do_bits&(1u<<1))!=0;
    s_safety_state.output_out02_enabled=(state->do_bits&(1u<<2))!=0;
    s_safety_state.output_out03_enabled=(state->do_bits&(1u<<3))!=0;
    s_safety_state.output_out04_enabled=(state->do_bits&(1u<<4))!=0;
    s_safety_state.output_out05_enabled=(state->do_bits&(1u<<5))!=0;
    s_safety_state.output_out06_enabled=(state->do_bits&(1u<<6))!=0;
    s_safety_state.output_out07_enabled=(state->do_bits&(1u<<7))!=0;
    s_safety_state.estop_latched=state->estop;
    s_safety_state.bumper_front_latched=state->bumper_front;
    s_safety_state.bumper_rear_latched=state->bumper_rear;
    s_safety_state.bms_offline_latched=state->bms_offline;
    s_safety_state.low_battery_latched=state->low_battery;
    s_safety_state.chassis_forward_blocked=(state->blocked_directions&(1u<<0))!=0;
    s_safety_state.chassis_reverse_blocked=(state->blocked_directions&(1u<<1))!=0;
    s_safety_state.chassis_cw_blocked=(state->blocked_directions&(1u<<2))!=0;
    s_safety_state.chassis_ccw_blocked=(state->blocked_directions&(1u<<3))!=0;
    s_safety_state.lift_up_blocked=(state->blocked_directions&(1u<<4))!=0;
    s_safety_state.lift_down_blocked=(state->blocked_directions&(1u<<5))!=0;
    s_safety_state.rotate_cw_blocked=(state->blocked_directions&(1u<<6))!=0;
    s_safety_state.rotate_ccw_blocked=(state->blocked_directions&(1u<<7))!=0;
}
#endif

#if AMR_ENABLE_VELOCITY_TOPICS
static void fill_state_topics(void)
{
    static state_snapshot_t state;
    bms_status_view_t battery;
    state_snapshot_read(&state);
    const amr_time_us_t now=local_now_us();
    s_odom_pose=state.odometry;s_odom_velocity=state.velocity;
    fill_safety_state(&state.safety,now);
    amr_bms_status_view(&state.bms,now,&battery);
    s_battery_state.uptime_ms=(uint32_t)xTaskGetTickCount();
    s_battery_state.data_valid=battery.data_valid;s_battery_state.bms_online=battery.bms_online;
    s_battery_state.sample_age_ms=battery.sample_age_ms;s_battery_state.temperature_age_ms=battery.temperature_age_ms;
    s_battery_state.temperature_valid=battery.temperature_valid;s_battery_state.pack_mv=battery.pack_mv;
    s_battery_state.pack_ma=battery.pack_ma;s_battery_state.soc_permille=battery.soc_permille;
    s_battery_state.temperature_mdegc=battery.temperature_mdegc;s_battery_state.charging=battery.charging;
    amr_velocity_state_fill(
        &s_mechanism_state,&s_system_status);
}
#else
static void fill_state_topics(void)
{
    state_snapshot_t state;
    bms_status_view_t battery;
    state_mechanism_t mechanism;
    amr_host_link_stats_t link;
    cmd_tracking_t tracking;
    state_snapshot_read(&state);
    const amr_time_us_t now=local_now_us();
    const uint32_t uptime_ms=(uint32_t)xTaskGetTickCount();
    amr_host_link_get_stats(&link);
    s_odom_pose=state.odometry;s_odom_velocity=state.velocity;
    s_system_status.left_mm_s=state.velocity.left;s_system_status.right_mm_s=state.velocity.right;
    s_system_status.feedback_linear_mm_s=state.velocity.linear;
    s_system_status.feedback_angular_mrad_s=state.velocity.angular;
    s_system_status.velocity_valid=amr_drive_status_valid(&state.velocity,now);
    s_system_status.velocity_age_ms=source_age(now,state.velocity.left_stamp,state.velocity.right_stamp,state.velocity.converted);
    s_system_status.odom_valid=amr_drive_odom_valid(&state.odometry,now);
    s_system_status.odom_age_ms=source_age(now,state.odometry.left_stamp,state.odometry.right_stamp,state.odometry.continuous || state.odometry.updates>0u);
    s_system_status.odom_updates=state.odometry.updates;s_system_status.odom_fault=state.odometry.fault;
    s_system_status.odom_time_synced=rmw_uros_epoch_synchronized();
    s_system_status.odom_publishing=s_have_odom_publication &&
        amr_time_diff(now,s_last_odom_publication)<150000u;
    cmd_snapshot_read_tracking(&tracking);
    s_system_status.last_rx_seq=tracking.last_rx_seq;s_system_status.last_exec_seq=tracking.last_exec_seq;
    s_system_status.command_tracking_valid=tracking.valid;

    /* Historical Action SDK layout; excluded from the current velocity build. */
    s_safety_state.uptime_ms=uptime_ms;
    s_safety_state.data_valid=amr_safety_status_valid(&state.safety,now);
    s_safety_state.di_bits=state.safety.di_bits;s_safety_state.do_bits=state.safety.do_bits;
    s_safety_state.safety_latches=(uint16_t)((state.safety.estop?1u:0u)|
        (state.safety.bumper_front?2u:0u)|(state.safety.bumper_rear?4u:0u)|
        (state.safety.bms_offline?8u:0u)|(state.safety.low_battery?16u:0u));
    s_safety_state.blocked_directions=state.safety.blocked_directions;

    s_mechanism_state.uptime_ms = uptime_ms;
    amr_mechanism_status_view(&state.mechanism, &state.safety, local_now_us(), &mechanism);
    s_mechanism_state.lift_valid = mechanism.lift.position_valid;
    s_mechanism_state.lift_position_mm = mechanism.lift.position;
    s_mechanism_state.rotate_valid = mechanism.rotate.position_valid;
    s_mechanism_state.rotate_position_mrad = mechanism.rotate.position;
    s_mechanism_state.lift_state = mechanism.lift.state;
    s_mechanism_state.rotate_state = mechanism.rotate.state;
    s_mechanism_state.lift_homed = mechanism.lift.homed;
    s_mechanism_state.rotate_homed = mechanism.rotate.homed;
    s_mechanism_state.limit_bits = mechanism.limit_bits;
    s_mechanism_state.lift_fault_code = mechanism.lift.fault_code;
    s_mechanism_state.rotate_fault_code = mechanism.rotate.fault_code;
    s_mechanism_state.lift_status_valid = mechanism.lift.status_valid;
    s_mechanism_state.rotate_status_valid = mechanism.rotate.status_valid;
    s_mechanism_state.limit_valid_bits = mechanism.limit_valid_bits;

    s_battery_state.uptime_ms = uptime_ms;
    amr_bms_status_view(&state.bms, local_now_us(), &battery);
    s_battery_state.data_valid = battery.data_valid;
    s_battery_state.bms_online = battery.bms_online;
    s_battery_state.sample_age_ms = battery.sample_age_ms;
    s_battery_state.temperature_age_ms = battery.temperature_age_ms;
    s_battery_state.temperature_valid = battery.temperature_valid;
    s_battery_state.pack_mv = battery.pack_mv;
    s_battery_state.pack_ma = battery.pack_ma;
    s_battery_state.soc_permille = battery.soc_permille;
    s_battery_state.temperature_mdegc = battery.temperature_mdegc;
    s_battery_state.charging = battery.charging;

    s_system_status.uptime_ms = uptime_ms;
    s_system_status.fsm = (uint8_t)state.fsm;
    s_system_status.fsm_valid = state.fsm_valid;
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
    {
        static amr_startup_status_t startup;
        amr_startup_read(&startup);
        s_system_status.fsm_valid = s_system_status.fsm_valid && startup.have_sample &&
            amr_time_diff(now,startup.stamp)<AMR_STARTUP_TTL_US;
    }
#endif
    s_system_status.agent_online = link.agent_online;
    s_system_status.accepted_commands = link.accepted;
    s_system_status.rejected_commands = link.rejected;
    s_system_status.health_valid = true;
    s_system_status.watchdog_unhealthy_count = watchdog_service_unhealthy_count();
    s_system_status.free_heap_bytes = (uint32_t)xPortGetFreeHeapSize();
    s_system_status.min_free_heap_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
    s_system_status.reset_cause_bits = amr_watchdog_reset_cause();
    s_system_status.light_state_valid = state_snapshot_dmx_valid(
        &state.dmx, local_now_us(), &s_system_status.light_state_age_ms);
    s_system_status.light_last_send_ok = state.dmx.last_send_ok;
    s_system_status.light_tx_frames = state.dmx.frames;
    s_system_status.light_tx_errors = state.dmx.errors;
    memcpy(s_system_status.light_target_rgb, state.dmx.target_rgb, sizeof(state.dmx.target_rgb));
    memcpy(s_system_status.light_mode, state.dmx.mode, sizeof(state.dmx.mode));
    memcpy(s_system_status.light_freq_hz, state.dmx.freq_hz, sizeof(state.dmx.freq_hz));
}

#endif

void amr_microros_task(void *argument)
{
    rcl_allocator_t allocator;
    (void)argument;

    if (!amr_microros_allocator_install()) {
        vTaskSuspend(NULL);
    }
    allocator = rcl_get_default_allocator();
    init_wheel_odom();
    if (rmw_uros_set_custom_transport(false, NULL,
                                      amr_microros_udp_open,
                                      amr_microros_udp_close,
                                      amr_microros_udp_write,
                                      amr_microros_udp_read) != RMW_RET_OK) {
        vTaskSuspend(NULL);
    }

    for (;;) {
        rclc_support_t support = {0};
        rcl_node_t node = rcl_get_zero_initialized_node();
        rcl_subscription_t sub = rcl_get_zero_initialized_subscription();
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        rcl_subscription_t light_sub = rcl_get_zero_initialized_subscription();
#endif
        rcl_publisher_t pub_odom = rcl_get_zero_initialized_publisher();
        rcl_publisher_t pub_safety = rcl_get_zero_initialized_publisher();
        rcl_publisher_t pub_mechanism = rcl_get_zero_initialized_publisher();
        rcl_publisher_t pub_battery = rcl_get_zero_initialized_publisher();
        rcl_publisher_t pub_system = rcl_get_zero_initialized_publisher();
#if AMR_ENABLE_VELOCITY_TOPICS
        rcl_subscription_t axis_sub=rcl_get_zero_initialized_subscription();
        rcl_publisher_t pub_diagnostics=rcl_get_zero_initialized_publisher();
        bool axis_ready=false,diagnostics_ready=false,trace_ready=false,trace_ack_ready=false;
        rcl_publisher_t trace_pub=rcl_get_zero_initialized_publisher();
        rcl_subscription_t trace_sub=rcl_get_zero_initialized_subscription();
        s_trace_message.data.data=s_trace_bytes;s_trace_message.data.capacity=sizeof(s_trace_bytes);s_trace_message.data.size=0;
        s_trace_ack_message.data.data=s_trace_ack_values;s_trace_ack_message.data.capacity=2;s_trace_ack_message.data.size=0;
        TickType_t last_trace=0;
        rcl_service_t reset_service=rcl_get_zero_initialized_service();
        rcl_service_t soft_estop_service=rcl_get_zero_initialized_service();
        bool reset_service_ready=false;
        bool soft_estop_service_ready=false;
        s_reset_waiting=false;
        TickType_t last_diagnostics=0;
#endif
        rclc_executor_t executor = {0};
        bool support_ready = false;
        bool node_ready = false;
        bool sub_ready = false;
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        bool light_sub_ready = false;
#endif
        bool pub_odom_ready = false;
        bool pub_safety_ready = false;
        bool pub_mechanism_ready = false;
        bool pub_battery_ready = false;
        bool pub_system_ready = false;
        bool executor_ready = false;
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
        bool lift_ready=false;
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
        bool rotate_ready=false;
#endif
        amr_agent_exit_t exit_reason=AMR_AGENT_EXIT_INIT;
        int32_t exit_code=0;
        TickType_t last_wake;
        TickType_t last_odom_pub;
        TickType_t last_clock_sync;
        TickType_t last_safety_pub;
        TickType_t last_mechanism_pub;
        TickType_t last_battery_pub;
        TickType_t last_system_pub;

        amr_host_link_set_online(false);
#if AMR_ENABLE_VELOCITY_TOPICS
        amr_velocity_topics_set_online(false);
#endif
        s_time_synced=s_have_odom_publication=false;
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
        amr_lift_runtime_set_online(false);
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
        amr_rotate_runtime_set_online(false);
#endif
#endif
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        amr_light_command_reset_session(&s_light_state);
#endif
        while (!netif_is_up(amr_net_netif()) ||
               !netif_is_link_up(amr_net_netif()) ||
               (rmw_uros_ping_agent(50, 1) != RMW_RET_OK)) {
            vTaskDelay(pdMS_TO_TICKS(100u));
        }

        if (rclc_support_init(&support, 0, NULL, &allocator) == RCL_RET_OK) {
            support_ready = true;
        }
        if (support_ready &&
            (rclc_node_init_default(&node, "amr_drive", "", &support) == RCL_RET_OK)) {
            node_ready = true;
        }
#if AMR_ENABLE_VELOCITY_TOPICS
        if(node_ready && rclc_subscription_init(&sub,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs,msg,Twist),"cmd_vel",&s_velocity_qos)==RCL_RET_OK){sub_ready=true;}
        if(node_ready && rclc_service_init_default(&reset_service,&node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs,srv,Trigger),"system/reset_faults")==RCL_RET_OK){reset_service_ready=true;}
        if(node_ready && rclc_service_init_default(&soft_estop_service,&node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs,srv,Trigger),"system/emergency_stop")==RCL_RET_OK){soft_estop_service_ready=true;}
        if(node_ready && rclc_subscription_init(&axis_sub,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs,msg,MechanismCommand),"mechanism_cmd",&s_velocity_qos)==RCL_RET_OK){axis_ready=true;}
        if(node_ready && rclc_publisher_init(&pub_diagnostics,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs,msg,FirmwareDiagnostics),"firmware_diagnostics",&s_velocity_qos)==RCL_RET_OK){diagnostics_ready=true;}
        if(node_ready && rclc_publisher_init(&trace_pub,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,ByteMultiArray),"firmware_trace",&s_velocity_qos)==RCL_RET_OK){trace_ready=true;}
        if(node_ready && rclc_subscription_init(&trace_sub,&node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs,msg,UInt64MultiArray),"firmware_trace_ack",&s_velocity_qos)==RCL_RET_OK){trace_ack_ready=true;}
#else
        if (node_ready &&
            (rclc_subscription_init_best_effort(
                 &sub, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, MotionCommand),
                 "motion_cmd") == RCL_RET_OK)) {
            sub_ready = true;
        }
#endif
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        if (node_ready &&
            (rclc_subscription_init_best_effort(
                 &light_sub, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, LightCommand),
                 "light_cmd") == RCL_RET_OK)) {
            light_sub_ready = true;
        }
#endif
        if (sub_ready &&
            (state_publisher_init(
                 &pub_odom, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                 AMR_WHEEL_ODOM_TOPIC) == RCL_RET_OK)) {
            pub_odom_ready = true;
        }
        if (pub_odom_ready &&
            (state_publisher_init(
                 &pub_safety, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, SafetyState),
                 "safety_state") == RCL_RET_OK)) {
            pub_safety_ready = true;
        }
        if (pub_safety_ready &&
            (state_publisher_init(
                 &pub_mechanism, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, MechanismState),
                 "mechanism_state") == RCL_RET_OK)) {
            pub_mechanism_ready = true;
        }
        if (pub_mechanism_ready &&
            (state_publisher_init(
                 &pub_battery, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, BatteryState),
                 "battery_state") == RCL_RET_OK)) {
            pub_battery_ready = true;
        }
        if (pub_battery_ready &&
            (state_publisher_init(
                 &pub_system, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, SystemStatus),
                 "system_status") == RCL_RET_OK)) {
            pub_system_ready = true;
        }
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
        if(node_ready){lift_ready=amr_lift_ros_action_init(&node);}
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
        if(node_ready){rotate_ready=amr_rotate_ros_action_init(&node);}
#endif
        if (pub_system_ready &&
#if AMR_ENABLE_VELOCITY_TOPICS
            axis_ready && diagnostics_ready && trace_ready && trace_ack_ready && reset_service_ready && soft_estop_service_ready &&
#endif
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
            lift_ready &&
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
            rotate_ready &&
#endif
            (rclc_executor_init(&executor, &support.context, AMR_ENABLE_VELOCITY_TOPICS ? 4u : 2u, &allocator) == RCL_RET_OK)) {
            executor_ready = true;
        }
        if (executor_ready &&
            (rclc_executor_add_subscription(&executor, &sub, &s_command,
                                            motion_callback,
                                            ON_NEW_DATA) == RCL_RET_OK)
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
            && (light_sub_ready &&
                (rclc_executor_add_subscription(&executor, &light_sub, &s_light_command,
                                                light_callback,
                                                ON_NEW_DATA) == RCL_RET_OK))
#endif
#if AMR_ENABLE_VELOCITY_TOPICS
            && (rclc_executor_add_subscription(&executor,&axis_sub,&s_axis_command,mechanism_callback,ON_NEW_DATA)==RCL_RET_OK)
            && (rclc_executor_add_subscription(&executor,&trace_sub,&s_trace_ack_message,trace_ack_callback,ON_NEW_DATA)==RCL_RET_OK)
            && (rclc_executor_prepare(&executor)==RCL_RET_OK)
            && (amr_service_wait_reserve(&executor.wait_set)==RCL_RET_OK)
#endif
            && (rmw_uros_sync_session(100) == RMW_RET_OK)) {
            s_time_synced=true;
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
            amr_lift_ros_action_start(rmw_uros_epoch_nanos());
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
            amr_rotate_ros_action_start(rmw_uros_epoch_nanos());
#endif
            amr_host_link_set_online(true);
#if AMR_ENABLE_VELOCITY_TOPICS
            amr_velocity_topics_set_online(true);
            last_diagnostics=xTaskGetTickCount();
#endif
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
            amr_lift_runtime_set_online(true);
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
            amr_rotate_runtime_set_online(true);
#endif
#endif
            const TickType_t connected_at=xTaskGetTickCount();
            amr_agent_monitor_connected(&s_agent_monitor,(uint32_t)connected_at);
            amr_trace_reconnect();
            last_wake = connected_at;
            last_odom_pub = connected_at;
            last_clock_sync = connected_at;
            last_safety_pub = connected_at;
            last_mechanism_pub = connected_at;
            last_battery_pub = connected_at;
            last_system_pub = connected_at;

            for (;;) {
                const TickType_t now = xTaskGetTickCount();

                if (!netif_is_up(amr_net_netif()) ||
                    !netif_is_link_up(amr_net_netif())) {
                    exit_reason=AMR_AGENT_EXIT_NET;
                    break;
                }
                if (amr_agent_probe_due(&s_agent_monitor,(uint32_t)now)) {
                    const rmw_ret_t probe_rc=rmw_uros_ping_agent(AMR_AGENT_PROBE_TIMEOUT_MS,1);
                    if(amr_agent_probe_result(&s_agent_monitor,probe_rc==RMW_RET_OK,
                        (int32_t)probe_rc,(uint32_t)xTaskGetTickCount())){
                        exit_reason=AMR_AGENT_EXIT_PROBE;exit_code=(int32_t)probe_rc;
                        break;
                    }
                }
                if((now-last_clock_sync)>=pdMS_TO_TICKS(s_time_synced?10000u:1000u)){
                    last_clock_sync=now;
                    s_time_synced=rmw_uros_sync_session(10)==RMW_RET_OK;
                }
                (void)rclc_executor_spin_some(&executor, 1000000ULL);
#if AMR_ENABLE_VELOCITY_TOPICS
                bool emergency_ready=false,reset_ready=false;
                const rcl_ret_t service_wait=amr_service_wait_ready(&executor.wait_set,
                    &soft_estop_service,&reset_service,&emergency_ready,&reset_ready);
                if(service_wait!=RCL_RET_OK){
                    exit_reason=AMR_AGENT_EXIT_INIT;exit_code=(int32_t)service_wait;rcl_reset_error();break;
                }
                if((emergency_ready && !soft_estop_service_tick(&soft_estop_service)) ||
                   !reset_service_tick(&reset_service,local_now_us(),reset_ready)){
                    exit_reason=AMR_AGENT_EXIT_INIT;exit_code=-601;break;
                }
#endif
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
                if(!amr_lift_ros_action_tick(local_now_us(),rmw_uros_epoch_nanos(),
                    (uint32_t)xTaskGetTickCount())){exit_reason=AMR_AGENT_EXIT_ACTION;break;}
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
                if(!amr_rotate_ros_action_tick(local_now_us(),rmw_uros_epoch_nanos(),
                    (uint32_t)xTaskGetTickCount())){exit_reason=AMR_AGENT_EXIT_ACTION;break;}
#endif
                fill_state_topics();
#if AMR_ENABLE_VELOCITY_TOPICS
                if((now-last_trace)>=pdMS_TO_TICKS(250u)){
                    last_trace=now;size_t count=0;
                    if(amr_trace_next(s_trace_bytes,&count)){
                        s_trace_message.data.size=count;
                        if(rcl_publish(&trace_pub,&s_trace_message,NULL)!=RCL_RET_OK){
                            rcl_reset_error();amr_trace_reconnect();
                        }
                    }
                }
                if((now-last_diagnostics)>=pdMS_TO_TICKS(1000u)){
                    last_diagnostics=now;
                    amr_velocity_diagnostics_fill(local_now_us(),&s_diagnostics);
                    if(rcl_publish(&pub_diagnostics,&s_diagnostics,NULL)!=RCL_RET_OK){rcl_reset_error();}
                }
#endif
                uint32_t odom_schedule=(uint32_t)last_odom_pub;
                if (amr_wheel_odom_due((uint32_t)xTaskGetTickCount(),&odom_schedule,
                        pdMS_TO_TICKS(AMR_WHEEL_ODOM_PUBLISH_PERIOD_MS))) {
                    last_odom_pub=(TickType_t)odom_schedule;
                    bool attempted=false;
                    const rcl_ret_t rc=publish_wheel_odom(&pub_odom,&attempted);
                    if (attempted && state_publish_requires_reconnect(AMR_AGENT_EXIT_ODOM,rc)) {
                        exit_reason=AMR_AGENT_EXIT_ODOM;exit_code=(int32_t)rc;
                        break;
                    }
                }
                if ((now - last_safety_pub) >= pdMS_TO_TICKS(200u)) { /* 5 Hz */
                    last_safety_pub = now;
                    const rcl_ret_t rc=rcl_publish(&pub_safety, &s_safety_state, NULL);
                    if (state_publish_requires_reconnect(AMR_AGENT_EXIT_SAFETY,rc)) {
                        exit_reason=AMR_AGENT_EXIT_SAFETY;exit_code=(int32_t)rc;
                        break;
                    }
                }
                if ((now - last_mechanism_pub) >= pdMS_TO_TICKS(50u)) { /* 20 Hz */
                    last_mechanism_pub = now;
                    const rcl_ret_t rc=rcl_publish(&pub_mechanism, &s_mechanism_state, NULL);
                    if (state_publish_requires_reconnect(AMR_AGENT_EXIT_MECHANISM,rc)) {
                        exit_reason=AMR_AGENT_EXIT_MECHANISM;exit_code=(int32_t)rc;
                        break;
                    }
                }
                if ((now - last_battery_pub) >= pdMS_TO_TICKS(200u)) {
                    last_battery_pub = now;
                    const rcl_ret_t rc=rcl_publish(&pub_battery, &s_battery_state, NULL);
                    if (state_publish_requires_reconnect(AMR_AGENT_EXIT_BATTERY,rc)) {
                        exit_reason=AMR_AGENT_EXIT_BATTERY;exit_code=(int32_t)rc;
                        break;
                    }
                }
                if ((now - last_system_pub) >= pdMS_TO_TICKS(200u)) { /* 5 Hz */
                    last_system_pub = now;
                    const rcl_ret_t rc=rcl_publish(&pub_system, &s_system_status, NULL);
                    if (state_publish_requires_reconnect(AMR_AGENT_EXIT_SYSTEM,rc)) {
                        exit_reason=AMR_AGENT_EXIT_SYSTEM;exit_code=(int32_t)rc;
                        break;
                    }
                }
                vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u));
            }
        }

        record_agent_exit(exit_reason,exit_code);
        amr_host_link_set_online(false);
#if AMR_ENABLE_VELOCITY_TOPICS
        amr_velocity_topics_set_online(false);
#endif
        s_time_synced=s_have_odom_publication=false;
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        amr_light_command_reset_session(&s_light_state);
#endif
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
        amr_lift_runtime_set_online(false);
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
        amr_rotate_runtime_set_online(false);
#endif
#endif
        /* This session is being retired (Agent loss or partial init failure).
         * Remote DELETE acknowledgements cannot be relied on after a restart.
         * Keep local entity cleanup, but use the RMW best-effort destroy stream
         * with no per-entity wait; otherwise two Actions and their DDS entities
         * can accumulate nearly a minute before the next connection attempt.
         * Creation and live-session communication retain their normal limits.
         */
        if (support_ready) {
            rmw_context_t *context = rcl_context_get_rmw_context(&support.context);
            if (context != NULL) {
                (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
            }
        }
        if (executor_ready) { (void)rclc_executor_fini(&executor); }
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
        if(node_ready){amr_lift_ros_action_fini(&node);}
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION && !AMR_ENABLE_VELOCITY_TOPICS
        if(node_ready){amr_rotate_ros_action_fini(&node);}
#endif
#if AMR_ENABLE_VELOCITY_TOPICS
        if(axis_ready && rcl_subscription_fini(&axis_sub,&node)!=RCL_RET_OK){rcl_reset_error();}
        if(trace_ack_ready && rcl_subscription_fini(&trace_sub,&node)!=RCL_RET_OK){rcl_reset_error();}
        if(trace_ready && rcl_publisher_fini(&trace_pub,&node)!=RCL_RET_OK){rcl_reset_error();}
        amr_startup_cancel_remote_reset();s_reset_waiting=false;
        if(reset_service_ready && rcl_service_fini(&reset_service,&node)!=RCL_RET_OK){rcl_reset_error();}
        if(soft_estop_service_ready && rcl_service_fini(&soft_estop_service,&node)!=RCL_RET_OK){rcl_reset_error();}
        if(diagnostics_ready && rcl_publisher_fini(&pub_diagnostics,&node)!=RCL_RET_OK){rcl_reset_error();}
#endif
        if (pub_system_ready && rcl_publisher_fini(&pub_system, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (pub_battery_ready && rcl_publisher_fini(&pub_battery, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (pub_mechanism_ready && rcl_publisher_fini(&pub_mechanism, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (pub_safety_ready && rcl_publisher_fini(&pub_safety, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (pub_odom_ready && rcl_publisher_fini(&pub_odom, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (sub_ready && rcl_subscription_fini(&sub, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
#if defined(AMR_ENABLE_LIGHT_CMD) && AMR_ENABLE_LIGHT_CMD
        if (light_sub_ready && rcl_subscription_fini(&light_sub, &node) != RCL_RET_OK) {
            rcl_reset_error();
        }
#endif
        if (node_ready && rcl_node_fini(&node) != RCL_RET_OK) {
            rcl_reset_error();
        }
        if (support_ready) { (void)rclc_support_fini(&support); }
        vTaskDelay(pdMS_TO_TICKS(100u));
    }
}
