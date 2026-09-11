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

"""Perception pipeline for the grasping demo on the R-Car V4H platform.

Same pipeline as perception_realsense_camera.launch.py (RZ/V), with the detector swapped to the
R-Car AI node (rcar_object_detection, HyCo/DSP) and the H.264 streaming node dropped. Detection
topics keep the /yolox_soft_objects_detection/* names so behavior_bringup.launch.py works unchanged.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    FrontendLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    """
    Setup function to evaluate launch configurations at runtime.
    """
    vision_based_grasping_pkg = get_package_share_directory("renesas_vision_based_grasping")

    realsense_ros_pkg = get_package_share_directory("realsense2_camera")

    realsense_config_file = os.path.join(
        vision_based_grasping_pkg, "config/realsense/realsense_config.yaml"
    )
    rs_launch_file = os.path.join(realsense_ros_pkg, "launch", "rs_launch.py")

    model_type_arg = context.perform_substitution(
        LaunchConfiguration("yolox_model_type")
    )

    # Foxglove bridge launch file
    foxglove_bridge_launch = os.path.join(
        get_package_share_directory("foxglove_bridge"),
        "launch",
        "foxglove_bridge_launch.xml",
    )

    nodes = []
    # Limit TVM to one thread. On R-Car V4H, inference runs on the accelerator,
    # and each additional TVM worker thread busy-waits on a CPU core.
    nodes.append(SetEnvironmentVariable("TVM_NUM_THREADS", "1"))

    # The R-Car detector consumes its input lanes from the image_topics parameter,
    # so the color stream is fed in directly (no relay onto /image_raw_0).
    yolox_soft_objects_detection_node = Node(
        package="rcar_object_detection",
        executable="yolox_soft_detection",
        name="yolox_soft_objects_detection",
        parameters=[
            {
                "model_type": model_type_arg,
                "processing_queue_size": 1,
                # Thresholds tuned for the V4H yolox_soft model.
                "confidence_threshold": 0.4,
                "iou_threshold": 0.45,
                "image_topics": ["/camera/camera/color/image_raw"],
            }
        ],
        remappings=[
            ("/bounding_box", "/yolox_soft_objects_detection/bounding_box"),
            ("/inference_timing", "/yolox_soft_objects_detection/inference_timing"),
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", "INFO"],
    )
    nodes.append(yolox_soft_objects_detection_node)

    # Add foxglove keypoint publisher node for bounding box visualization
    pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    pose_config_path = os.path.join(pkg_dir, 'config/poses/bounding_box.yaml')
    foxglove_bbox_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_bbox_publisher_node',
        parameters=[{
            'config_file': pose_config_path,
        }],
        remappings=[
            # subscribe to bounding box topic
            ('/keypoint_poses', '/yolox_soft_objects_detection/bounding_box'),
            # publish visualization topic
            ('/keypoint_visualization', '/bbox_visualization')
        ],
        output='screen'
    )

    nodes.append(foxglove_bbox_publisher_node)

    # Add foxglove bridge launch file to the launch description
    foxglove_bridge_node = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(foxglove_bridge_launch)
    )
    nodes.append(foxglove_bridge_node)

    # Add inference timing overlay node — displays pre/inference/post times as a Foxglove text overlay
    inference_timing_overlay_node = Node(
        package='foxglove_keypoint_publisher',
        executable='inference_timing_overlay_node',
        name='inference_timing_overlay_node',
        remappings=[
            # subscribe to inference timing topic
            ('/inference_timing',
             '/yolox_soft_objects_detection/inference_timing'),
            # publish overlay annotations
            ('/inference_timing_visualization', '/inference_timing_visualization'),
        ],
        output='screen'
    )

    nodes.append(inference_timing_overlay_node)

    # Include rs_launch.py with argument config_file
    camera_node = GroupAction(
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(rs_launch_file),
                launch_arguments={
                    "config_file": realsense_config_file,
                }.items(),
            )
        ],
        scoped=True,
        forwarding=False,
    )
    nodes.append(camera_node)

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(  # keep this for CLI access
                "yolox_model_type",
                default_value="yolox_soft",
                description="Model key in rcar_object_detection config/models/models_config.yaml",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
