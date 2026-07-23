# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
#
# Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
# display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
# purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
# SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
# WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
# NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
# INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
# OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
# be subject to different terms.
# *********************************************************************************************************************

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory
import launch.events


def launch_setup(context, *args, **kwargs):
    # Resolve params file (single source of truth)
    vision_based_grasping_pkg = get_package_share_directory("renesas_vision_based_grasping")
    default_params = os.path.join(vision_based_grasping_pkg, "config", "params.yaml")

    params_file = LaunchConfiguration("params_file").perform(context) or default_params

    # Robot bringup configuration
    eef_control_mode = LaunchConfiguration("eef_control_mode").perform(context).lower()

    nodes = []

    # =====================================================================
    # EXECUTE LAYER - Hardware-facing servers
    # =====================================================================
    # End Effector Control Server — launch ONE implementation for the mounted hand, selected by
    # the 'eef_control_mode' argument. Both bind to the same action name (end_effector_action),
    # so the BT trees are hand-agnostic.
    #   force    (e.g. Inspire RH56E2): mode-0 close then mode-1 force HOLD, grasp detection via
    #            dynamic_joint_states + width calibration. Needs the RH56E2 motion_mode /
    #            force_threshold controllers + /dynamic_joint_states.
    #   no_force (e.g. Ruiyan RH2): plain profile switch + position move (open/close/release).
    if eef_control_mode == "no_force":
        end_effector_control_server_node = Node(
            package="end_effector_control_server",
            executable="end_effector_control_action_server_no_force",
            name="end_effector_control_action_server_no_force",
            output="screen",
            parameters=[params_file],
            remappings=[
                ("/gripper_command", "/gripper_command"),
            ],
        )
    else:  # "force" (default)
        end_effector_control_server_node = Node(
            package="end_effector_control_server",
            executable="end_effector_control_action_server_force",
            name="end_effector_control_action_server_force",
            output="screen",
            parameters=[params_file],
            remappings=[
                ("/gripper_command", "/gripper_command"),
                (
                    "force_threshold_commands",
                    "/inspire_rh56e2_hand_force_threshold_controller/commands",
                ),
                (
                    "motion_mode_commands",
                    "/inspire_rh56e2_hand_motion_mode_controller/commands",
                ),
                ("dynamic_joint_states", "/dynamic_joint_states"),
            ],
        )
    nodes.append(end_effector_control_server_node)

    # Move To Pose Action Server
    move_to_pose_server_node = Node(
        package="arm_move_to_pose_server",
        executable="move_to_pose_joint_action_server_node",
        name="move_to_pose_action_server",
        output="screen",
        parameters=[params_file],
    )
    nodes.append(move_to_pose_server_node)

    arm_speed_server_node = Node(
        package="arm_speed_server",
        executable="arm_speed_server_node",
        name="arm_speed_server",
        output="screen",
        parameters=[params_file],
    )
    nodes.append(arm_speed_server_node)

    get_object_pose_server_node = Node(
        package="get_object_pose_server",
        executable="get_object_pose_server_node",
        # W/A for librealsense2 2.58.1: its BUILD_ROSBAG2 build path bundles+exports
        # fastcdr v1, which clobbers ROS's fastcdr v2 and segfaults at rclcpp::Node()
        # construction. Preload ROS fastcdr v2 (this process only) so the right version
        # wins. Remove once the SDK is rebuilt with BUILD_ROSBAG2=OFF or fixed upstream.
        additional_env={"LD_PRELOAD": "/opt/ros/jazzy/lib/libfastcdr.so.2"},
        name="get_object_pose_server",
        output="screen",
        remappings=[
            ("/bounding_box", "/yolox_soft_objects_detection/bounding_box"),
        ],
        parameters=[params_file],
    )
    nodes.append(get_object_pose_server_node)

    plan_trajectory_server_node = Node(
        package="plan_trajectory_server",
        executable="plan_trajectory_server_node",
        name="plan_trajectory_server_node",
        output="screen",
        parameters=[params_file],
    )
    nodes.append(plan_trajectory_server_node)

    # =====================================================================
    # BT LAYER - Behavior Tree engine (behavior_tree_dat / "dat" format)
    # =====================================================================
    # Generic demo manager: /bt/tree_control (start/pause/resume/restart/stop)
    # drives the bt_engine lifecycle; /bt/tree_paused gates the PauseGate node
    # in the PickPlaceLoop. Start the mission with:
    #   ros2 service call /bt/tree_control bt_interfaces/srv/TreeControl "{command: start}"
    tree_manager_node = Node(
        package="behavior_tree_manager",
        executable="tree_manager_node",
        name="tree_manager_node",
        output="screen",
    )
    nodes.append(tree_manager_node)

    # The engine is an rclcpp_lifecycle node. It MUST be named "bt_engine" so
    # the params.yaml `bt_engine:` namespace (engine + pick_place_module +
    # grasp_bt_plugins params, all nested there) binds to it. Its 10 Hz tick
    # timer is created in on_activate, so — unlike a plain Node — it does NOT
    # start ticking on its own: the launch drives CONFIGURE (BTEngine builds
    # the tree from params.yaml); ACTIVATE (start ticking) comes from the game
    # manager's 'start' command. Delayed 10 s so the execute-layer servers
    # advertise their actions/services first.
    bt_engine_node = LifecycleNode(
        package="behavior_tree_engine",
        executable="behavior_tree_engine_node",
        name="bt_engine",
        namespace="",
        output="screen",
        parameters=[params_file],
    )

    # CONFIGURE the engine (builds the whole tree). ACTIVATE comes from the
    # tree manager's 'start' command.
    configure_bt_engine = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=launch.events.matches_action(bt_engine_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    behavior_tree_engine_bringup = TimerAction(
        period=10.0,
        actions=[
            LogInfo(msg="[behavior_bringup] Starting BT engine (PickPlace plugin)..."),
            bt_engine_node,
            # Give the node ~2 s to finish construction before CONFIGURE.
            TimerAction(period=2.0, actions=[configure_bt_engine]),
        ],
    )
    nodes.append(behavior_tree_engine_bringup)

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "eef_control_mode",
                default_value="force",
                description=(
                    "Which end-effector server to launch for the mounted hand: "
                    "'force' (Inspire RH56E2, mode-1 force hold) or "
                    "'no_force' (e.g. Ruiyan RH2, plain position control)."
                ),
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description=(
                    "Optional override path to YAML parameter file. "
                    "If empty, renesas_vision_based_grasping/config/params.yaml is used."
                ),
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
