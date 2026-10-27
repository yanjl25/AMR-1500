#ifndef AMR_ROTATE_ROS_ACTION_H
#define AMR_ROTATE_ROS_ACTION_H
#include "amr_types.h"
#include <rcl/rcl.h>
/* Same standard ROS Action services/topics, one micro-ROS task owner.
 * Raw rcl service polling permits bounded deferred/retained GetResult replies. */
bool amr_rotate_ros_action_init(rcl_node_t *node);
void amr_rotate_ros_action_start(int64_t epoch_ns);
bool amr_rotate_ros_action_tick(amr_time_us_t now,int64_t epoch_ns,uint32_t uptime_ms);
void amr_rotate_ros_action_fini(rcl_node_t *node);
void amr_rotate_ros_action_diagnostics(uint32_t *accepted,uint32_t *rejected,uint16_t *reason);
#endif
