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
    spot_description_dir = get_package_share_directory('spot_empty_world')

    urdf_file = os.path.join(spot_description_dir, 'models', 'simple_model_with_arm.urdf')
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    
    real_config_path = os.path.join(spot_description_dir, 'config', 'ros2_controllers.yaml')
    
    robot_description = robot_description.replace(
        '$(find spot_empty_world)/config/ros2_controllers.yaml', 
        real_config_path
    )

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
        parameters=[
            robot_description_param,
            robot_description_semantic_param,
            robot_description_kinematics_param,
            robot_description_planning_param,
            {'planning_pipelines': ['ompl']},
            {'ompl': ompl_planning_yaml},
            moveit_controllers_yaml,
            {'use_sim_time': True},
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
            {'use_sim_time': True},
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description_param],
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'body'],
    )

    arm_bridge_node = Node(
        package='spot_moveit_config',
        executable='arm_cartesian_bridge',
        name='arm_cartesian_bridge',
        output='screen',
        parameters=[
            robot_description_param,
            robot_description_kinematics_param,
            {'root_frame': 'body'},
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription([
        # static_tf,
        # robot_state_publisher,
        move_group_node,
        arm_bridge_node,
        rviz_node,
    ])
