import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    moveit_config_dir = get_package_share_directory('spot_moveit_config')
    spot_description_dir = get_package_share_directory('spot_description')

    xacro_file = os.path.join(spot_description_dir, 'urdf', 'spot.urdf.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'arm': 'true'}
    ).toxml()

    srdf_file = os.path.join(moveit_config_dir, 'config', 'spot.srdf')
    with open(srdf_file, 'r') as f:
        robot_description_semantic = f.read()

    kinematics_yaml = load_yaml('spot_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('spot_moveit_config', 'config/joint_limits.yaml')
    ompl_planning_yaml = load_yaml('spot_moveit_config', 'config/ompl_planning.yaml')
    moveit_controllers_yaml = load_yaml('spot_moveit_config', 'config/moveit_controllers.yaml')

    robot_description_param = {'robot_description': robot_description}
    robot_description_semantic_param = {'robot_description_semantic': robot_description_semantic}
    robot_description_kinematics_param = {'robot_description_kinematics': kinematics_yaml}
    robot_description_planning_param = {'robot_description_planning': joint_limits_yaml}

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        emulate_tty=True,
        parameters=[
            robot_description_param,
            robot_description_semantic_param,
            robot_description_kinematics_param,
            robot_description_planning_param,
            {'planning_pipelines': ['ompl']},
            {'ompl': ompl_planning_yaml},
            moveit_controllers_yaml,
            {'use_sim_time': False},
            {'trajectory_execution.allowed_execution_duration_scaling': 2.0},
            # No reliable /joint_states for the real arm in this stack --
            # the SDK-based driver in use doesn't publish it (no
            # joint_state_broadcaster running; same gap documented in
            # grasp_pipeline's cu_robo_node.py, which works around it via
            # TF+IK instead). trajectory_execution_manager's start-state
            # validation blocks on a fresh /joint_states that never arrives
            # ("couldn't receive full current joint state within 1s"),
            # aborting execution before it even reaches arm_controller.
            # allowed_start_tolerance <= 0 is MoveIt's own switch to skip
            # that check -- our bridge's TF polling remains the real
            # completion/safety check, this only disables the pre-execution
            # state comparison that can't work here.
            {'trajectory_execution.allowed_start_tolerance': 0.0},
            # arm_cartesian_bridge now polls real TF until the hand frame
            # actually converges (up to its own arm_feedback_timeout, 30s)
            # instead of a fixed 5s sleep -- move_group's own execution
            # timeout (scaling * planned_duration + margin) must stay above
            # that real wait, or it cancels the goal while the arm is still
            # legitimately moving (confirmed 2026-08-18: move_group timed
            # out at ~30.6s and cancelled just before the bridge reported
            # the hand frame in tolerance).
            {'trajectory_execution.allowed_goal_duration_margin': 45.0},
        ],
    )

    rviz_config = os.path.join(moveit_config_dir, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[
            robot_description_param,
            robot_description_semantic_param,
            robot_description_kinematics_param,
            {'use_sim_time': False},
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        emulate_tty=True,
        parameters=[robot_description_param],
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        emulate_tty=True,
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'body'],
    )

    arm_bridge_node = Node(
        package='spot_moveit_config',
        executable='arm_cartesian_bridge',
        name='arm_cartesian_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[
            robot_description_param,
            robot_description_kinematics_param,
            {'root_frame': 'body'},
            {'use_sim_time': False},
            {'stream_full_trajectory': False},
        ],
    )

    return LaunchDescription([
        # static_tf,
        # robot_state_publisher,
        move_group_node,
        arm_bridge_node,
        rviz_node,
    ])
