#include "microros_task.h"
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
#include "rotate_ros_action.h"
#include "rotate_runtime.h"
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
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#include <amr_msgs/msg/motion_command.h>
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
static amr_msgs__msg__MotionCommand s_command;
static nav_msgs__msg__Odometry s_wheel_odom;
static state_drive_odometry_t s_odom_pose;
static state_drive_velocity_t s_odom_velocity;
static amr_wheel_odom_clock_t s_odom_clock;
static bool s_time_synced,s_have_odom_publication;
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
static uint32_t source_age(amr_time_us_t now,amr_time_us_t left,amr_time_us_t right,bool available)
{
    if(!available || !amr_time_reached(now,left) || !amr_time_reached(now,right)){return UINT32_MAX;}
    const uint32_t a=amr_time_diff(now,left),b=amr_time_diff(now,right);
    return (a>b?a:b)/1000u;
}
static rcl_ret_t publish_wheel_odom(rcl_publisher_t *publisher)
{
    amr_wheel_odom_message_t msg;
    if(!s_time_synced || !rmw_uros_epoch_synchronized()){return RCL_RET_OK;}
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
    const rcl_ret_t rc=rcl_publish(publisher,&s_wheel_odom,NULL);
    if(rc==RCL_RET_OK){s_last_odom_publication=local_now_us();s_have_odom_publication=true;}
    return rc;
}

static void motion_callback(const void *incoming)
{
#if (defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH) || \
    (defined(AMR_LIFT_HOLD_READONLY_BENCH) && AMR_LIFT_HOLD_READONLY_BENCH) || \
    (defined(AMR_LIFT_ACTION_COMMISSION_BENCH) && AMR_LIFT_ACTION_COMMISSION_BENCH) || \
    (defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION)
    /* This reviewed experimental image cannot execute chassis ROS commands. */
    (void)incoming;
#else
    const amr_msgs__msg__MotionCommand *msg = incoming;
    amr_host_motion_t command;

    if (msg == NULL) {
        return;
    }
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
    s_system_status.odom_time_synced=s_time_synced && rmw_uros_epoch_synchronized();
    s_system_status.odom_publishing=s_have_odom_publication && s_system_status.odom_valid &&
        s_system_status.velocity_valid && s_system_status.odom_time_synced &&
        amr_time_diff(now,s_last_odom_publication)<150000u;
    cmd_snapshot_read_tracking(&tracking);
    s_system_status.last_rx_seq=tracking.last_rx_seq;s_system_status.last_exec_seq=tracking.last_exec_seq;
    s_system_status.command_tracking_valid=tracking.valid;

    s_safety_state.uptime_ms = uptime_ms;
    s_safety_state.data_valid = amr_safety_status_valid(&state.safety, local_now_us());
    s_safety_state.di_bits = state.safety.di_bits;
    s_safety_state.do_bits = state.safety.do_bits;
    s_safety_state.safety_latches = (uint16_t)(
        (state.safety.estop ? (1u << 0) : 0u) |
        (state.safety.bumper_front ? (1u << 1) : 0u) |
        (state.safety.bumper_rear ? (1u << 2) : 0u) |
        (state.safety.bms_offline ? (1u << 3) : 0u));
    s_safety_state.blocked_directions = state.safety.blocked_directions;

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
    s_system_status.fsm_valid = false; /* FSM producer is not connected yet. */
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
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
        bool rotate_ready=false;
#endif
        TickType_t last_ping;
        TickType_t last_wake;
        TickType_t last_odom_pub;
        TickType_t last_clock_sync;
        TickType_t last_safety_pub;
        TickType_t last_mechanism_pub;
        TickType_t last_battery_pub;
        TickType_t last_system_pub;

        amr_host_link_set_online(false);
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
        if (node_ready &&
            (rclc_subscription_init_best_effort(
                 &sub, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, MotionCommand),
                 "motion_cmd") == RCL_RET_OK)) {
            sub_ready = true;
        }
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
            (rclc_publisher_init_best_effort(
                 &pub_odom, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                 AMR_WHEEL_ODOM_TOPIC) == RCL_RET_OK)) {
            pub_odom_ready = true;
        }
        if (pub_odom_ready &&
            (rclc_publisher_init_best_effort(
                 &pub_safety, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, SafetyState),
                 "safety_state") == RCL_RET_OK)) {
            pub_safety_ready = true;
        }
        if (pub_safety_ready &&
            (rclc_publisher_init_best_effort(
                 &pub_mechanism, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, MechanismState),
                 "mechanism_state") == RCL_RET_OK)) {
            pub_mechanism_ready = true;
        }
        if (pub_mechanism_ready &&
            (rclc_publisher_init_best_effort(
                 &pub_battery, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, BatteryState),
                 "battery_state") == RCL_RET_OK)) {
            pub_battery_ready = true;
        }
        if (pub_battery_ready &&
            (rclc_publisher_init_best_effort(
                 &pub_system, &node,
                 ROSIDL_GET_MSG_TYPE_SUPPORT(amr_msgs, msg, SystemStatus),
                 "system_status") == RCL_RET_OK)) {
            pub_system_ready = true;
        }
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
        if(node_ready){lift_ready=amr_lift_ros_action_init(&node);}
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
        if(node_ready){rotate_ready=amr_rotate_ros_action_init(&node);}
#endif
        if (pub_system_ready &&
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
            lift_ready &&
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
            rotate_ready &&
#endif
            (rclc_executor_init(&executor, &support.context, 2u, &allocator) == RCL_RET_OK)) {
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
            && (rmw_uros_sync_session(100) == RMW_RET_OK)) {
            s_time_synced=true;
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
            amr_lift_ros_action_start(rmw_uros_epoch_nanos());
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
            amr_rotate_ros_action_start(rmw_uros_epoch_nanos());
#endif
            amr_host_link_set_online(true);
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
            amr_lift_runtime_set_online(true);
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
            amr_rotate_runtime_set_online(true);
#endif
#endif
            last_ping = xTaskGetTickCount();
            last_wake = last_ping;
            last_odom_pub = last_ping;
            last_clock_sync = last_ping;
            last_safety_pub = last_ping;
            last_mechanism_pub = last_ping;
            last_battery_pub = last_ping;
            last_system_pub = last_ping;

            for (;;) {
                const TickType_t now = xTaskGetTickCount();

                if (!netif_is_up(amr_net_netif()) ||
                    !netif_is_link_up(amr_net_netif())) {
                    break;
                }
                if ((now - last_ping) >= pdMS_TO_TICKS(1000u)) {
                    last_ping = now;
                    if (rmw_uros_ping_agent(20, 1) != RMW_RET_OK) {
                        break;
                    }
                }
                if((now-last_clock_sync)>=pdMS_TO_TICKS(s_time_synced?10000u:1000u)){
                    last_clock_sync=now;
                    s_time_synced=rmw_uros_sync_session(10)==RMW_RET_OK;
                }
                (void)rclc_executor_spin_some(&executor, 1000000ULL);
#if defined(AMR_ENABLE_LIFT_ROS_ACTION) && AMR_ENABLE_LIFT_ROS_ACTION
                if(!amr_lift_ros_action_tick(local_now_us(),rmw_uros_epoch_nanos(),
                    (uint32_t)xTaskGetTickCount())){break;}
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
                if(!amr_rotate_ros_action_tick(local_now_us(),rmw_uros_epoch_nanos(),
                    (uint32_t)xTaskGetTickCount())){break;}
#endif
                fill_state_topics();
                if ((now - last_odom_pub) >= pdMS_TO_TICKS(20u)) {
                    last_odom_pub = now;
                    if (publish_wheel_odom(&pub_odom) != RCL_RET_OK) {
                        break;
                    }
                }
                if ((now - last_safety_pub) >= pdMS_TO_TICKS(50u)) {
                    last_safety_pub = now;
                    if (rcl_publish(&pub_safety, &s_safety_state, NULL) != RCL_RET_OK) {
                        break;
                    }
                }
                if ((now - last_mechanism_pub) >= pdMS_TO_TICKS(100u)) {
                    last_mechanism_pub = now;
                    if (rcl_publish(&pub_mechanism, &s_mechanism_state, NULL) != RCL_RET_OK) {
                        break;
                    }
                }
                if ((now - last_battery_pub) >= pdMS_TO_TICKS(200u)) {
                    last_battery_pub = now;
                    if (rcl_publish(&pub_battery, &s_battery_state, NULL) != RCL_RET_OK) {
                        break;
                    }
                }
                if ((now - last_system_pub) >= pdMS_TO_TICKS(100u)) {
                    last_system_pub = now;
                    if (rcl_publish(&pub_system, &s_system_status, NULL) != RCL_RET_OK) {
                        break;
                    }
                }
                vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10u));
            }
        }

        amr_host_link_set_online(false);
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
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
        if(node_ready){amr_rotate_ros_action_fini(&node);}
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
