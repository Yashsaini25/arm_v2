#!/usr/bin/env python3
"""Capture 6 clean isometric Gazebo stage screenshots into reports/phase1/stages/ using headless Ogre2 rendering."""
import os
import signal
import subprocess
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.expanduser("~/arm_v2_ws/install/arm_pick_place/lib/arm_pick_place"))
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage

from pick_and_place_node import CYL_Z_CENTER, PickAndPlaceNode


REPORT_STAGES_DIR = os.path.expanduser("~/arm_v2_ws/reports/phase1/stages")
LOG_DIR = os.path.expanduser("~/arm_v2_ws/log")
CAM_WORLD_TMP = os.path.join(LOG_DIR, "capture_stages_world.sdf")
CAM_LAUNCH_TMP = os.path.join(LOG_DIR, "capture_stages_sim.launch.py")


LAUNCH_SRC = '''import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _launch_setup(context, *args, **kwargs):
    arm_desc_share = get_package_share_directory("arm_description")
    moveit_pkg_share = get_package_share_directory("arm_moveit_config")
    pick_place_share = get_package_share_directory("arm_pick_place")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_path = LaunchConfiguration("world_file").perform(context).strip()
    urdf_path = os.path.join(arm_desc_share, "urdf", "arm.urdf.xacro")
    ros2_controllers_path = os.path.join(moveit_pkg_share, "config", "ros2_controllers.yaml")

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
        .robot_description(file_path=urdf_path, mappings={"hardware_mode": "gz"})
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits_fast.yaml")
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner"],
        )
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits_fast.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
        )
        .to_moveit_configs()
    )

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-s -r --headless-rendering {world_path}"}.items(),
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/iso_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/model/cylinder_red/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_red_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
        ],
        output="screen",
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )

    gz_spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "robotic_arm_assembly", "-allow_renaming", "false"],
        output="screen",
    )

    spawners = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_spawn,
            on_exit=[
                Node(package="controller_manager", executable="spawner",
                     arguments=["joint_state_broadcaster", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
                Node(package="controller_manager", executable="spawner",
                     arguments=["arm_controller", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
                Node(package="controller_manager", executable="spawner",
                     arguments=["gripper_controller", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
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

    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        gz_sim_launch,
        bridge_node,
        rsp_node,
        gz_spawn,
        spawners,
        move_group_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world_file"),
        OpaqueFunction(function=_launch_setup),
    ])
'''


def build_cam_world():
    base_sdf = os.path.expanduser("~/arm_v2_ws/src/arm_pick_place/worlds/pick_place_world.sdf")
    txt = open(base_sdf).read()
    sensors_plugin = """    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>"""
    cam_model = """    <model name="iso_camera">
      <static>true</static>
      <pose>0.48 -0.34 0.40 0 0.5257 2.3562</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <camera>
            <horizontal_fov>1.05</horizontal_fov>
            <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>10.0</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>5</update_rate>
          <visualize>false</visualize>
          <topic>/iso_camera/image_raw</topic>
        </sensor>
      </link>
    </model>"""
    txt = txt.replace(
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />',
        '    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact" />\n' + sensors_plugin,
        1,
    )
    txt = txt.replace("  </world>", cam_model + "\n  </world>", 1)
    with open(CAM_WORLD_TMP, "w") as f:
        f.write(txt)


class CaptureSession:
    def __enter__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        build_cam_world()
        with open(CAM_LAUNCH_TMP, "w") as f:
            f.write(LAUNCH_SRC)
        os.environ["ROS_DOMAIN_ID"] = "59"
        os.environ["GZ_PARTITION"] = "arm_v2_capture"
        os.environ["GZ_IP"] = "127.0.0.1"
        self.log_fh = open(os.path.join(LOG_DIR, "capture_stages.log"), "w")
        self.proc = subprocess.Popen(
            ["ros2", "launch", CAM_LAUNCH_TMP, f"world_file:={CAM_WORLD_TMP}"],
            stdout=self.log_fh,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=os.environ.copy(),
        )
        try:
            t0 = time.monotonic()
            while time.monotonic() - t0 < 60.0:
                if self.proc.poll() is not None:
                    raise RuntimeError("Capture launch exited early")
                c_res = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
                a_res = subprocess.run(["ros2", "action", "list"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
                if "arm_controller" in (c_res.stdout or "") and "active" in (c_res.stdout or "") and "/move_action" in (a_res.stdout or ""):
                    time.sleep(2.0)
                    return self
                time.sleep(1.0)
            raise TimeoutError("Capture launch timeout")
        except Exception:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, exc_type, exc, tb):
        if hasattr(self, "proc") and self.proc and self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
                self.proc.wait(timeout=8)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        if hasattr(self, "log_fh") and self.log_fh:
            self.log_fh.close()
        for p in (CAM_WORLD_TMP, CAM_LAUNCH_TMP):
            if os.path.exists(p):
                os.remove(p)


class StageCaptureNode(PickAndPlaceNode):
    def __init__(self):
        super().__init__(cli_mode="standard", cli_speed="fast", cli_count=3, grid_world=False)
        self.latest_img = None
        self.img_seq = 0
        self.create_subscription(
            RosImage,
            "/iso_camera/image_raw",
            self._img_cb,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def _img_cb(self, msg: RosImage):
        self.latest_img = msg
        self.img_seq += 1

    def save_frame(self, filename: str):
        os.makedirs(REPORT_STAGES_DIR, exist_ok=True)
        # Flush stale buffered image and grab a fresh frame after motion settle
        self._sleep_sim(0.35)
        start_seq = self.img_seq
        deadline = time.monotonic() + 12.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.img_seq > start_seq and self.latest_img is not None:
                break
        assert self.latest_img is not None, f"No camera frame received for {filename}"
        msg = self.latest_img
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding.lower().startswith("bgr"):
            arr = arr[:, :, ::-1]
        out_path = os.path.join(REPORT_STAGES_DIR, filename)
        Image.fromarray(arr).save(out_path)
        print(f"Saved stage screenshot: {out_path} ({msg.width}x{msg.height})", flush=True)


def main():
    with CaptureSession():
        rclpy.init()
        node = StageCaptureNode()
        try:
            node.wait_ready()
            targets = list(node.BUILTIN_TARGETS)
            node.teleport_and_populate(targets)
            node.command_gripper(node.GRIPPER_OPEN)
            node.move_joints(node.READY_JOINTS)

            # 01: Workcell Ready (all 3 cylinders visible on mat + ready pose)
            node.save_frame("01_workcell_ready.png")

            # Sort red cylinder first (r=0.188 m, front-right) for clear isometric foreground capture
            t = targets[0]
            tx, ty, tz = t["x"], t["y"], t["z"]
            obj_id = t["name"]
            color = t["color"]
            bx, by = node.BINS[color]

            z_grasp, backoff_m = node._grasp_z_and_backoff(tx, ty, tz)
            px, py, pz, quat, bdir = node._pregrasp_for(tx, ty, z_grasp, backoff_m)
            lx, ly, lz = tx + 0.025 * bdir[0], ty + 0.025 * bdir[1], z_grasp + 0.055
            _, drop_quat, drop_bdir = node._frame_for(bx, by)
            pre_bx, pre_by, pre_bz = bx + 0.020 * drop_bdir[0], by + 0.020 * drop_bdir[1], 0.106

            # 02: Pre-Grasp (open gripper poised above target)
            assert node.move_pose_ompl(px, py, pz, carrying=False, quat=quat)[0]
            node.save_frame("02_pre_grasp.png")

            # 03: Grasp (Pilz LIN approach + closed fingers around cylinder)
            node.set_acm_entry(obj_id, True, ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"])
            assert node.move_pose_lin(tx, ty, z_grasp, carrying=False, quat=quat)[0]
            assert node.command_gripper(node.GRIPPER_CLOSED)[0]
            node.attach_cylinder(obj_id)
            node.save_frame("03_grasp.png")

            # 04: Lift (Pilz LIN lift straight up with gripped cylinder)
            assert node.move_pose_lin(lx, ly, lz, carrying=True, quat=quat)[0]
            node.save_frame("04_lift.png")

            # 05: Transit (poised over Red Bin before lowering)
            assert node.move_pose_ompl(pre_bx, pre_by, pre_bz, carrying=True, quat=drop_quat)[0]
            node.save_frame("05_transit.png")

            # 06: Place in Bin (lower, open, detach, retreat cleanly leaving red cylinder upright in Red Bin)
            node.set_acm_entry(obj_id, True, [f"bin_{color}"])
            assert node.move_pose_lin(bx, by, 0.088, carrying=True, quat=drop_quat)[0]
            assert node.command_gripper(node.GRIPPER_OPEN)[0]
            node.detach_cylinder(obj_id, bx, by, 0.050)
            node.set_acm_entry(obj_id, False, ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"])
            node.move_pose_lin(pre_bx, pre_by, pre_bz, carrying=False, quat=drop_quat)
            node.save_frame("06_place_in_bin.png")
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
