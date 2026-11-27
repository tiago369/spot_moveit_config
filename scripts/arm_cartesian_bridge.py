#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.task import Future
from rclpy.time import Time
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped, Transform, TransformStamped, Vector3
from scipy.spatial.transform import Rotation as ScipyRotation
import tf2_ros
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_pose
from std_srvs.srv import Trigger
from urdf_parser_py.urdf import URDF

class ArmCartesianBridge(Node):
    def __init__(self):
        super().__init__('arm_cartesian_bridge')

        self.declare_parameter('time_scale', 0.2)
        self._time_scale = self.get_parameter('time_scale').value

        self.declare_parameter('stream_full_trajectory', False)
        self._stream_full_trajectory = self.get_parameter(
            'stream_full_trajectory'
        ).value

        self.declare_parameter('root_frame', 'body')
        self._root_frame = self.get_parameter('root_frame').value

        # fk_link is the link FK is computed against -- it MUST exist in the
        # MoveIt robot model (spot_description's URDF chain ends at
        # arm_link_wr1 -> arm_link_fngr, there is no 'hand' link in it).
        self.declare_parameter('fk_link', 'arm_link_wr1')
        self._fk_link = self.get_parameter('fk_link').value

        # hand_frame is the frame the rest of the stack actually treats as
        # the end effector (grasp_pipeline's grasp_action_client/cu_robo_node
        # default arm_ee_frame to 'hand', not arm_link_wr1 -- see
        # cu_robo_node.py's _GRIPPER_FRAME_FIX comment: arm_link_wr1 and the
        # real gripper/tool point are offset along local +X). It is only a
        # live TF frame (published by the real robot), never a URDF link, so
        # it can't be an FK target -- the fk_link -> hand_frame offset is
        # resolved via TF at publish/verify time instead of a hardcoded
        # constant, since it isn't safe to guess that offset here.
        self.declare_parameter('hand_frame', 'hand')
        self._hand_frame = self.get_parameter('hand_frame').value
        self._warned_no_hand_tf = False

        self.declare_parameter('position_tolerance', 0.01)  # meters
        self._position_tolerance = self.get_parameter('position_tolerance').value
        self.declare_parameter('orientation_tolerance_deg', 3.0)
        self._orientation_tolerance_deg = self.get_parameter(
            'orientation_tolerance_deg'
        ).value

        # Replaces the old fixed correction_settle_time blind sleep: poll TF
        # until the hand frame is actually within tolerance (or time out),
        # same approach as grasp_pipeline's grasp_action_client.py
        # (_wait_for_arm_pose, default arm_feedback_timeout_sec=30.0 there --
        # matched here so real Spot Cartesian moves have enough time to
        # converge; move_group's own allowed_goal_duration_margin in
        # spot_moveit.launch.py must stay above this).
        self.declare_parameter('arm_feedback_timeout', 30.0)
        self._arm_feedback_timeout = self.get_parameter(
            'arm_feedback_timeout'
        ).value
        self.declare_parameter('arm_poll_period', 0.2)
        self._arm_poll_period = self.get_parameter('arm_poll_period').value

        # Bounds the gripper Trigger service calls below -- without this,
        # wait_for_service()/awaiting the call future had no timeout at
        # all, so a slow or momentarily unresponsive service would
        # silently stall the whole goal for however long that took.
        self.declare_parameter('service_call_timeout', 5.0)
        self._service_call_timeout = self.get_parameter(
            'service_call_timeout'
        ).value

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # FK is computed locally (see _compute_fk) instead of calling
        # move_group's /compute_fk service. That service call used to sit
        # unbounded (no timeout at all) directly in the critical path of
        # every single goal -- confirmed on the real robot 2026-08-18 that
        # it can take 30-80s+ under real load (rviz2 alone was pegging
        # ~250% CPU with the system swapping, 6.6GB in swap / <250MB RAM
        # free), and even a generous 20s bound still timed out on every
        # call. FK for a fixed serial chain (body -> arm_link_wr1 here) is
        # closed-form and takes microseconds computed directly from the
        # URDF -- there's no reason this bridge should depend on an
        # external, independently-loaded process just to know where its
        # own already-known joint angles put the end effector.
        self.declare_parameter('robot_description', '')
        robot_description_xml = self.get_parameter('robot_description').value
        robot = URDF.from_xml_string(robot_description_xml)
        chain_joint_names = robot.get_chain(
            self._root_frame, self._fk_link, joints=True, links=False, fixed=True
        )
        self._fk_chain = [robot.joint_map[name] for name in chain_joint_names]

        self._server = ActionServer(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self.execute_callback,
            cancel_callback=self._accept_cancel,
        )

        self._pose_pub = self.create_publisher(
            PoseStamped, '/arm_pose_commands', 10
        )

        self._gripper_server = ActionServer(
            self, FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
            self.gripper_callback,
            cancel_callback=self._accept_cancel,
        )
        self._open_gripper_client = self.create_client(Trigger, '/open_gripper')
        self._close_gripper_client = self.create_client(Trigger, '/close_gripper')

        # /open_gripper and /close_gripper are std_srvs/Trigger -- no
        # parameter, they can only drive arm_f1x to one of its two
        # endpoints (spot.srdf: open=0.0, closed=-1.57). There is no
        # angle-based gripper interface on the real robot to forward an
        # arbitrary MoveIt-planned position to. The previous logic used a
        # single hard midpoint cutoff (gripper_pos > -0.785) with no actual
        # tolerance concept -- ANY commanded angle, no matter how far from
        # either endpoint, silently mapped to a full open or full close.
        # This instead only calls a service when the commanded angle is
        # actually within tolerance of the endpoint it's closest to, and
        # aborts with a clear error otherwise, instead of silently guessing
        # a direction for a position this interface can't reach anyway.
        self.declare_parameter('gripper_open_position', 0.0)
        self._gripper_open_position = self.get_parameter(
            'gripper_open_position'
        ).value
        self.declare_parameter('gripper_closed_position', -1.57)
        self._gripper_closed_position = self.get_parameter(
            'gripper_closed_position'
        ).value
        self.declare_parameter('gripper_position_tolerance', 0.1)  # radians
        self._gripper_position_tolerance = self.get_parameter(
            'gripper_position_tolerance'
        ).value

    def _accept_cancel(self, goal_handle):
        # rclpy's ActionServer default cancel_callback REJECTS every cancel
        # request -- without this override, move_group's own execution
        # timeout could never actually stop a stuck/slow goal here: it
        # would send a cancel, we'd silently reject it, and
        # goal_handle.is_cancel_requested (checked throughout
        # execute_callback) would never become True.
        return CancelResponse.ACCEPT

    async def _await_with_timeout(self, future, timeout_s, description):
        """Waits for an rclpy service-call future, bounded by timeout_s.
        Returns the result, or None if it didn't complete in time -- plain
        `await future` has no timeout and would hang indefinitely."""
        deadline = self.get_clock().now() + rclpy.duration.Duration(
            seconds=timeout_s
        )
        while not future.done():
            if self.get_clock().now() >= deadline:
                future.cancel()
                self.get_logger().error(
                    f'{description} timed out after {timeout_s}s'
                )
                return None
            await self._sleep(0.05)
        return future.result()

    async def _sleep(self, duration):
        duration = max(0.0, duration)
        if duration == 0.0:
            return
        future = Future()
        timer = self.create_timer(
            duration,
            lambda: future.set_result(None) if not future.done() else None,
        )
        try:
            await future
        finally:
            timer.cancel()

    def _compute_fk(self, joint_positions: dict) -> Pose:
        """Forward kinematics for self._fk_chain (root_frame -> fk_link),
        computed directly from the URDF chain's joint origins/axes instead
        of calling move_group's /compute_fk service. Standard serial-chain
        composition: for each joint from root to tip, apply its fixed
        origin transform, then its current motion (rotation about `axis`
        for revolute/continuous, translation along `axis` for prismatic;
        fixed joints contribute only their origin)."""
        position = np.zeros(3)
        rotation = ScipyRotation.identity()

        for joint in self._fk_chain:
            origin = joint.origin
            xyz = np.array(origin.xyz) if origin and origin.xyz else np.zeros(3)
            rpy = np.array(origin.rpy) if origin and origin.rpy else np.zeros(3)

            position = position + rotation.apply(xyz)
            rotation = rotation * ScipyRotation.from_euler('xyz', rpy)

            if joint.type == 'fixed':
                continue

            axis = np.array(joint.axis) if joint.axis else np.array([1.0, 0.0, 0.0])
            axis = axis / np.linalg.norm(axis)
            q = joint_positions.get(joint.name, 0.0)

            if joint.type == 'prismatic':
                position = position + rotation.apply(axis * q)
            else:  # revolute / continuous
                rotation = rotation * ScipyRotation.from_rotvec(axis * q)

        quat = rotation.as_quat()  # scipy order: x, y, z, w
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = quat
        return pose

    def _lookup_hand_pose(self):
        return self._tf_buffer.lookup_transform(
            self._root_frame, self._hand_frame, Time()
        )

    def _resolve_hand_pose(self, fk_pose: Pose) -> Pose:
        """Converts an FK pose (fk_link, expressed in root_frame) into the
        equivalent hand_frame pose, still expressed in root_frame, by
        composing it with the live fk_link -> hand_frame TF offset.

        Falls back to the raw FK pose (old behaviour) if that TF isn't
        available -- e.g. in sim, where nothing publishes a 'hand' frame --
        so this degrades gracefully instead of blocking every goal.
        """
        try:
            offset = self._tf_buffer.lookup_transform(
                self._fk_link, self._hand_frame, Time()
            )
        except TransformException as ex:
            if not self._warned_no_hand_tf:
                self.get_logger().warn(
                    f'No TF for {self._fk_link} -> {self._hand_frame} '
                    f'({ex}); publishing raw {self._fk_link} FK pose '
                    f'uncorrected. This will be off by the wrist->hand '
                    f'offset on the real robot.'
                )
                self._warned_no_hand_tf = True
            return fk_pose

        wr1_to_root = TransformStamped()
        wr1_to_root.transform = Transform(
            translation=Vector3(
                x=fk_pose.position.x, y=fk_pose.position.y, z=fk_pose.position.z
            ),
            rotation=fk_pose.orientation,
        )

        hand_in_wr1 = Pose(
            position=Point(
                x=offset.transform.translation.x,
                y=offset.transform.translation.y,
                z=offset.transform.translation.z,
            ),
            orientation=offset.transform.rotation,
        )

        return do_transform_pose(hand_in_wr1, wr1_to_root)

    async def _wait_for_final_pose(self, goal_handle, target_pose: Pose) -> bool:
        """Polls TF for hand_frame until it's within tolerance of
        target_pose, or times out. Returns True if the pose was reached."""
        deadline = self.get_clock().now() + rclpy.duration.Duration(
            seconds=self._arm_feedback_timeout
        )

        while self.get_clock().now() < deadline:
            if goal_handle.is_cancel_requested:
                return False

            try:
                tf = self._lookup_hand_pose()
                if self._pose_reached(tf.transform, target_pose):
                    self.get_logger().info(
                        f'{self._hand_frame} reached target within tolerance.'
                    )
                    return True
            except TransformException as ex:
                self.get_logger().debug(
                    f'TF lookup for {self._hand_frame} not ready yet: {ex}'
                )

            await self._sleep(self._arm_poll_period)

        self.get_logger().warn(
            f'{self._hand_frame} did not reach target pose within '
            f'{self._arm_feedback_timeout}s.'
        )
        return False

    def _pose_reached(self, current, target: Pose) -> bool:
        pos_error = math.sqrt(
            (current.translation.x - target.position.x) ** 2
            + (current.translation.y - target.position.y) ** 2
            + (current.translation.z - target.position.z) ** 2
        )
        if pos_error > self._position_tolerance:
            return False

        q1, q2 = current.rotation, target.orientation
        dot = min(1.0, abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w))
        orient_error_deg = math.degrees(2 * math.acos(dot))
        return orient_error_deg <= self._orientation_tolerance_deg

    def _abort_result(self, error_string):
        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
        result.error_string = error_string
        return result

    async def execute_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory
        points = (
            trajectory.points
            if self._stream_full_trajectory
            else trajectory.points[-1:]
        )

        last_time = 0.0
        target_pose = None
        for point in points:
            joint_positions = dict(zip(trajectory.joint_names, point.positions))
            fk_pose = self._compute_fk(joint_positions)

            target_pose = self._resolve_hand_pose(fk_pose)

            if self._stream_full_trajectory:
                point_time = (
                    point.time_from_start.sec
                    + point.time_from_start.nanosec * 1e-9
                )
                await self._sleep((point_time - last_time) * self._time_scale)
                last_time = point_time

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return FollowJointTrajectory.Result()

            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._root_frame
            msg.pose = target_pose

            self._pose_pub.publish(msg)

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return FollowJointTrajectory.Result()

        if target_pose is not None:
            reached = await self._wait_for_final_pose(goal_handle, target_pose)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return FollowJointTrajectory.Result()
            if not reached:
                goal_handle.abort()
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                result.error_string = (
                    f'{self._hand_frame} did not reach target pose within '
                    f'{self._arm_feedback_timeout}s.'
                )
                return result

        goal_handle.succeed()
        return FollowJointTrajectory.Result()

    async def gripper_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory

        last_point = trajectory.points[-1]
        gripper_pos = last_point.positions[0]

        dist_to_open = abs(gripper_pos - self._gripper_open_position)
        dist_to_closed = abs(gripper_pos - self._gripper_closed_position)

        self.get_logger().info(
            f'Gripper goal: joint_names={list(trajectory.joint_names)} '
            f'positions={list(last_point.positions)} -> reading '
            f'gripper_pos={gripper_pos:.4f} rad '
            f'(dist_to_open={dist_to_open:.4f}, dist_to_closed={dist_to_closed:.4f})'
        )

        # NOTE (2026-08-18): spot.srdf labels arm_f1x=0.0 "open" and
        # arm_f1x=-1.57 "closed", and that's the labeling used for
        # gripper_open_position/gripper_closed_position above. Confirmed on
        # the real robot the physical mapping the user wants is the
        # opposite of those SRDF labels -- angles near 0.0 should trigger
        # /close_gripper, angles near -1.57 should trigger /open_gripper.
        # Only the service selection below is flipped; the distance/
        # tolerance math and parameter names are unchanged.
        if dist_to_open <= self._gripper_position_tolerance:
            client = self._close_gripper_client
            service_name = '/close_gripper'
        elif dist_to_closed <= self._gripper_position_tolerance:
            client = self._open_gripper_client
            service_name = '/open_gripper'
        else:
            self.get_logger().error(
                f'Commanded gripper angle {gripper_pos:.3f} rad is not within '
                f'{self._gripper_position_tolerance:.3f} rad of open '
                f'({self._gripper_open_position}) or closed '
                f'({self._gripper_closed_position}) -- this interface only '
                f'supports fully open/closed, refusing to guess a direction.'
            )
            goal_handle.abort()
            return self._abort_result(
                f'Gripper angle {gripper_pos:.3f} rad not within tolerance of '
                f'open/closed -- only full open/close is supported.'
            )

        if not client.wait_for_service(timeout_sec=self._service_call_timeout):
            self.get_logger().error(f'{service_name} service unavailable')
            goal_handle.abort()
            return self._abort_result(f'{service_name} service unavailable')

        request = Trigger.Request()
        trigger_future = client.call_async(request)
        result = await self._await_with_timeout(
            trigger_future, self._service_call_timeout, f'{service_name} call'
        )
        if result is None:
            goal_handle.abort()
            return self._abort_result(f'{service_name} did not respond in time')

        self.get_logger().info(
            f'{service_name} call returned success={result.success} '
            f'message={result.message!r}'
        )
        if not result.success:
            self.get_logger().warn(
                f'{service_name} call failed: {result.message}'
            )

        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main():
    rclpy.init()
    rclpy.spin(ArmCartesianBridge())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
