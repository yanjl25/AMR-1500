"""Humble offline interface roundtrip. Run on an isolated ROS domain, no MCU.

Exercises real CDR serialization and Best Effort DDS delivery, not XRCE or
STM32 Ethernet. The C projection tests cover actual source/time validity.
"""
import math
import time
import unittest

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message, deserialize_message
from nav_msgs.msg import Odometry
from amr_msgs import msg as amr_msg
from amr_msgs.action import Lift


class StandardOdometryTest(unittest.TestCase):
    def test_interfaces_and_best_effort_delivery(self):
        self.assertFalse(hasattr(amr_msg, 'DriveState'))
        odom = Odometry()
        odom.header.stamp.sec = 1792050000
        odom.header.stamp.nanosec = 123000000
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = 1.2
        odom.pose.pose.position.y = -.5
        odom.pose.pose.orientation.z = math.sin(.7855)
        odom.pose.pose.orientation.w = math.cos(.7855)
        odom.twist.twist.linear.x = .05
        odom.twist.twist.angular.z = -.1
        for i in range(6):
            odom.pose.covariance[i*7] = 1e6
            odom.twist.covariance[i*7] = 1e6
        odom.pose.covariance[0] = odom.pose.covariance[7] = .01
        odom.pose.covariance[35] = .04
        odom.twist.covariance[0] = .01
        odom.twist.covariance[35] = .04
        payload = serialize_message(odom)
        self.assertGreater(len(payload), 512)
        self.assertLessEqual(len(payload), 1024-32)  # Includes CDR header.
        self.assertEqual(deserialize_message(payload, Odometry), odom)

        status = amr_msg.SystemStatus()
        fields = status.get_fields_and_field_types()
        for name in ('left_mm_s', 'right_mm_s', 'feedback_linear_mm_s',
                     'feedback_angular_mrad_s', 'velocity_valid', 'velocity_age_ms',
                     'odom_valid', 'odom_age_ms', 'odom_updates', 'odom_fault',
                     'odom_time_synced', 'odom_publishing', 'last_rx_seq',
                     'last_exec_seq', 'command_tracking_valid'):
            self.assertIn(name, fields)
        status.left_mm_s = status.right_mm_s = 50
        status.velocity_valid = status.odom_valid = True
        status.last_rx_seq = 23
        status.last_exec_seq = 22
        self.assertEqual(deserialize_message(serialize_message(status), type(status)), status)
        goal = Lift.Goal(action_id=12, operation=0, valid_for_ms=1000,
                         max_speed_um_s=500, execution_timeout_ms=30000)
        self.assertEqual(deserialize_message(serialize_message(goal), Lift.Goal), goal)
        print(f'Odometry CDR={len(payload)} bytes; SystemStatus CDR={len(serialize_message(status))} bytes')

        rclpy.init()
        node = rclpy.create_node('standard_odom_offline_test')
        received = []
        subscription = node.create_subscription(Odometry, '/wheel/odom',
                                                received.append, qos_profile_sensor_data)
        publisher = node.create_publisher(Odometry, '/wheel/odom', qos_profile_sensor_data)
        try:
            deadline = time.monotonic()+10
            while time.monotonic() < deadline and not received:
                publisher.publish(odom)
                rclpy.spin_once(node, timeout_sec=.1)
            self.assertTrue(received, 'Best Effort /wheel/odom delivery timed out')
            self.assertEqual(received[-1], odom)
            topics = dict(node.get_topic_names_and_types())
            self.assertEqual(topics['/wheel/odom'], ['nav_msgs/msg/Odometry'])
            self.assertNotIn('/drive_state', topics)
        finally:
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
