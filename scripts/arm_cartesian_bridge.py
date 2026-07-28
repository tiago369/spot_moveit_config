#!/usr/bin/env python3
import asyncio

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
import tf2_ros
from std_srvs.srv import Trigger
from moveit_msgs.srv import GetPositionFK

GRIPPER_OPEN_THRESHOLD = -0.785  # midpoint between open (0) and closed (-1.57)

class ArmCartesianBridge(Node):
    def __init__(self):
        super().__init__('arm_cartesian_bridge')

        self._fk_client = self.create_client(GetPositionFK, '/compute_fk')

        self._server = ActionServer(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self.execute_callback
        )

        self._pose_pub = self.create_publisher(
            PoseStamped, '/arm_pose_commands', 10
        )

        self._gripper_server = ActionServer(
            self, FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
            self.gripper_callback
        )
        self._open_gripper_client = self.create_client(Trigger, '/open_gripper')
        self._close_gripper_client = self.create_client(Trigger, '/close_gripper')

    async def execute_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory

        last_time = 0.0
        for point in trajectory.points:
            fk_req = GetPositionFK.Request()
            fk_req.header.frame_id = 'body'
            fk_req.fk_link_names = ['arm_link_wr1']  # end-effector
            fk_req.robot_state.joint_state.name = trajectory.joint_names
            fk_req.robot_state.joint_state.position = list(point.positions)

            fk_future = self._fk_client.call_async(fk_req)
            await fk_future
            pose = fk_future.result().pose_stamped[0].pose

            point_time = (
                point.time_from_start.sec
                + point.time_from_start.nanosec * 1e-9
            )
            await asyncio.sleep(max(0.0, point_time - last_time))
            last_time = point_time

            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'body'
            msg.pose.position.x = pose.position.x
            msg.pose.position.y = pose.position.y
            msg.pose.position.z = pose.position.z
            msg.pose.orientation.x = pose.orientation.x
            msg.pose.orientation.y = pose.orientation.y
            msg.pose.orientation.z = pose.orientation.z
            msg.pose.orientation.w = pose.orientation.w

            self._pose_pub.publish(msg)

        goal_handle.succeed()
        return FollowJointTrajectory.Result()

    async def gripper_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory

        last_point = trajectory.points[-1]
        gripper_pos = last_point.positions[0]

        if gripper_pos > GRIPPER_OPEN_THRESHOLD:
            client = self._open_gripper_client
            service_name = '/open_gripper'
        else:
            client = self._close_gripper_client
            service_name = '/close_gripper'

        client.wait_for_service()
        request = Trigger.Request()
        result = await client.call_async(request)

        if not result.success:
            self.get_logger().warn(
                f'{service_name} call failed: {result.message}'
            )

        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main():
    rclpy.init()
    rclpy.spin(ArmCartesianBridge())