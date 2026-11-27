#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf2_ros import TransformException


class PoseTrackingMonitor(Node):
    def __init__(self):
        super().__init__('pose_tracking_monitor')

        # 'hand' is the live TF frame the rest of the stack (grasp_pipeline's
        # grasp_action_client.py/cu_robo_node.py) treats as the real end
        # effector -- arm_cartesian_bridge now publishes /arm_pose_commands
        # already resolved into this frame, not the raw arm_link_wr1 FK pose.
        self.declare_parameter('ee_frame', 'hand')
        self.declare_parameter('root_frame', 'body')
        self.declare_parameter('settle_time', 1.0)

        self._ee_frame = self.get_parameter('ee_frame').value
        self._root_frame = self.get_parameter('root_frame').value
        self._settle_time = self.get_parameter('settle_time').value

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.create_subscription(
            PoseStamped, '/arm_pose_commands', self._on_command, 10
        )

        self.get_logger().info(
            f'Comparing /arm_pose_commands against TF '
            f'{self._root_frame} -> {self._ee_frame}, '
            f'{self._settle_time}s after each command'
        )

    def _on_command(self, msg):
        def check():
            timer.cancel()
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._root_frame, self._ee_frame, Time()
                )
            except TransformException as ex:
                self.get_logger().warn(f'TF lookup failed: {ex}')
                return

            actual_pos = tf.transform.translation
            cmd_pos = msg.pose.position
            pos_error = math.sqrt(
                (actual_pos.x - cmd_pos.x) ** 2
                + (actual_pos.y - cmd_pos.y) ** 2
                + (actual_pos.z - cmd_pos.z) ** 2
            )

            actual_q = tf.transform.rotation
            cmd_q = msg.pose.orientation
            dot = abs(
                actual_q.x * cmd_q.x
                + actual_q.y * cmd_q.y
                + actual_q.z * cmd_q.z
                + actual_q.w * cmd_q.w
            )
            dot = min(1.0, dot)
            orient_error_deg = math.degrees(2 * math.acos(dot))

            self.get_logger().info(
                f'pos error: {pos_error * 1000:.1f} mm  '
                f'orient error: {orient_error_deg:.1f} deg  '
                f'(cmd=({cmd_pos.x:.3f}, {cmd_pos.y:.3f}, {cmd_pos.z:.3f})  '
                f'actual=({actual_pos.x:.3f}, {actual_pos.y:.3f}, {actual_pos.z:.3f}))'
            )

        timer = self.create_timer(self._settle_time, check)


def main():
    rclpy.init()
    rclpy.spin(PoseTrackingMonitor())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
