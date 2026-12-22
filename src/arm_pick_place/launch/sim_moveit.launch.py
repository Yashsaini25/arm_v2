import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    enable_camera = LaunchConfiguration("enable_camera").perform(context).lower() == "true"
    launch_vision = LaunchConfiguration("launch_vision").perform(context).lower() == "true"
    speed_profile = LaunchConfiguration("speed_profile").perform(context).strip().lower()
    if speed_profile not in ("fast", "safe"):
        raise ValueError(f"Unsupported speed_profile '{speed_profile}' (use 'fast' or 'safe')")

    arm_desc_share = get_package_share_directory("arm_description")
    moveit_pkg_share = get_package_share_directory("arm_moveit_config")
    pick_place_share = get_package_share_directory("arm_pick_place")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_arg = LaunchConfiguration("world_file").perform(context).strip()
    world_path = (
        world_arg
        if os.path.isabs(world_arg)
        else os.path.join(pick_place_share, "worlds", world_arg)
    )
    joint_limits_file = (
        "config/joint_limits_fast.yaml" if speed_profile == "fast" else "config/joint_limits.yaml"
    )
    pilz_limits_file = (
        "config/pilz_cartesian_limits_fast.yaml"
        if speed_profile == "fast"
        else "config/pilz_cartesian_limits.yaml"
    )
    urdf_path = os.path.join(arm_desc_share, "urdf", "arm.urdf.xacro")
    ros2_controllers_path = os.path.join(
        moveit_pkg_share, "config", "ros2_controllers.yaml"
    )
    rviz_config_path = os.path.join(moveit_pkg_share, "config", "moveit.rviz")

    gz_resource_path = os.pathsep.join(
        filter(
            None,
            [
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                os.path.dirname(arm_desc_share),
                os.path.dirname(pick_place_share),
                pick_place_share,
            ],
        )
    )

    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(
            file_path=urdf_path,
            mappings={"hardware_mode": "gz"},
        )
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path=joint_limits_file)
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner"],
        )
        .pilz_cartesian_limits(file_path=pilz_limits_file)
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
        )
        .to_moveit_configs()
    )

    if headless and enable_camera:
        gz_args = f"-s -r --headless-rendering {world_path}"
    elif headless:
        gz_args = f"-s -r {world_path}"
    else:
        gz_args = f"-r {world_path}"
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/cylinder_red/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_red_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/overhead_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        output="screen",
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": True},
        ],
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "robotic_arm_assembly",
            "-allow_renaming",
            "false",
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--param-file",
            ros2_controllers_path,
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--param-file",
            ros2_controllers_path,
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--param-file",
            ros2_controllers_path,
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    spawn_controllers_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[
                joint_state_broadcaster_spawner,
                arm_controller_spawner,
                gripper_controller_spawner,
            ],
        )
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "trajectory_execution.allowed_execution_duration_scaling": 2.5,
                "trajectory_execution.allowed_goal_duration_margin": 2.0,
                "capabilities": (
                    "pilz_industrial_motion_planner/MoveGroupSequenceAction "
                    "pilz_industrial_motion_planner/MoveGroupSequenceService"
                ),
                "monitor_dynamics": False,
            },
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {"use_sim_time": True},
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        gz_sim_launch,
        bridge_node,
        robot_state_publisher_node,
        gz_spawn_entity,
        spawn_controllers_handler,
        move_group_node,
        rviz_node,
    ]
    if launch_vision:
        arm_vision_share = get_package_share_directory("arm_vision")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(arm_vision_share, "launch", "vision.launch.py")
                ),
                launch_arguments={"use_sim_time": "true"}.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run gz sim headless (-s -r) when true",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Launch RViz2 with MoveIt MotionPlanning plugin",
        ),
        DeclareLaunchArgument(
            "speed_profile",
            default_value="fast",
            description="Motion speed profile: fast (default for simulation) or safe",
        ),
        DeclareLaunchArgument(
            "world_file",
            default_value="pick_place_world.sdf",
            description="World SDF filename under worlds/ or absolute path",
        ),
        DeclareLaunchArgument(
            "enable_camera",
            default_value="true",
            description="Enable --headless-rendering (ogre2) when headless:=true for overhead_camera",
        ),
        DeclareLaunchArgument(
            "launch_vision",
            default_value="false",
            description="Also launch arm_vision detector node when true",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
