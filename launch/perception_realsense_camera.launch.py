# *********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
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
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import AnyLaunchDescriptionSource, FrontendLaunchDescriptionSource


def launch_setup(context, *args, **kwargs):
    """
    Setup function to evaluate launch configurations at runtime.
    """
    vision_based_grasping_pkg = get_package_share_directory("renesas_vision_based_grasping")

    realsense_ros_pkg = get_package_share_directory("realsense2_camera")

    realsense_config_file = os.path.join(
        vision_based_grasping_pkg, "config/realsense/realsense_config.yaml"
    )

    camera_preset_file = os.path.join(
        vision_based_grasping_pkg, "config", "realsense", "camera_preset.json"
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

    yolox_soft_objects_detection_node = Node(
        package="rzv_soft_objects_detection",
        executable="yolox_soft_objects_detection",
        name="yolox_soft_objects_detection",
        parameters=[
            {
                "model_type": model_type_arg,
                "processing_queue_size": 1,
                "confidence_threshold": 0.7,
                "iou_threshold": 0.45,
            }
        ],
        remappings=[
            ("/image_raw", "/camera/camera/color/image_raw"),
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
                    "json_file_path": camera_preset_file,
                }.items(),
            )
        ],
        scoped=True,
        forwarding=False,
    )
    nodes.append(camera_node)

    # Stream the color image to Foxglove Studio as H.264 CompressedVideo.
    #
    # This replaces the on-device OpenCV visualization window: image_to_gst_node
    # subscribes to the raw color image, encodes it with the software x264
    # encoder, and republishes it as foxglove_msgs/msg/CompressedVideo.
    stream_image_topic = context.perform_substitution(
        LaunchConfiguration("stream_image_topic")
    )
    stream_compressed_topic = context.perform_substitution(
        LaunchConfiguration("stream_compressed_topic")
    )
    stream_framerate = context.perform_substitution(
        LaunchConfiguration("stream_framerate")
    )
    stream_bitrate = context.perform_substitution(LaunchConfiguration("stream_bitrate"))
    stream_keyframe_interval = context.perform_substitution(
        LaunchConfiguration("stream_keyframe_interval")
    )

    # GStreamer elements appended after the node-owned `appsrc name=ros_image_src`.
    # The h264parse + byte-stream/au caps are required for Foxglove CompressedVideo,
    # and the trailing `appsink name=compressed_video_sink` is where the node pulls
    # encoded access units to publish.
    foxglove_stream_pipeline = " ".join(
        [
            "queue leaky=downstream max-size-buffers=2 !",
            "videoconvert !",
            "video/x-raw,format=I420 !",
            f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={stream_bitrate}"
            f" key-int-max={stream_keyframe_interval} !",
            "video/x-h264,profile=(string)baseline !",
            "h264parse config-interval=-1 !",
            "video/x-h264,stream-format=byte-stream,alignment=au !",
            "appsink name=compressed_video_sink sync=false emit-signals=false"
            " max-buffers=2 drop=true",
        ]
    )

    foxglove_stream_node = Node(
        package="ros_gst_image_bridge",
        executable="image_to_gst_node",
        name="color_image_to_foxglove",
        parameters=[
            {
                "image_topic": stream_image_topic,
                # Empty derives <image_topic>/compressed_video.
                "compressed_video_topic": stream_compressed_topic,
                "gst_pipeline": foxglove_stream_pipeline,
                "framerate": stream_framerate,
                "publish_compressed_video": True,
                "compressed_video_format": "h264",
                # best_effort subscriber stays compatible with the RealSense
                # publisher regardless of its reliability setting.
                "qos_reliability": "best_effort",
                "qos_depth": 1,
                "max_buffers": 2,
                "leaky_type": "downstream",
                "block": False,
                "buffer_allocator": "system",
                # Carry the camera header stamp through so the video lines up with
                # detection topics on the Foxglove timeline.
                "use_ros_timestamps": True,
                "frame_id": "camera_color_optical_frame",
            }
        ],
        output="screen",
    )
    nodes.append(foxglove_stream_node)

    return nodes


def generate_launch_description():
    set_tvm_threads = SetEnvironmentVariable("TVM_NUM_THREADS", "3")

    return LaunchDescription(
        [
            set_tvm_threads,
            DeclareLaunchArgument(  # keep this for CLI access
                "yolox_model_type",
                default_value="yolox_soft_objects",
                description="Name of the soft objects detection model folder",
            ),
            DeclareLaunchArgument(
                "stream_image_topic",
                default_value="/camera/camera/color/image_raw",
                description="Raw color image topic compressed for Foxglove streaming.",
            ),
            DeclareLaunchArgument(
                "stream_compressed_topic",
                default_value="",
                description=(
                    "foxglove_msgs/CompressedVideo output topic. Empty derives "
                    "<stream_image_topic>/compressed_video."
                ),
            ),
            DeclareLaunchArgument(
                "stream_framerate",
                default_value="15/1",
                description="appsrc framerate (num/den); match the RealSense color FPS.",
            ),
            DeclareLaunchArgument(
                "stream_bitrate",
                default_value="4000",
                description="x264enc target bitrate in kbps.",
            ),
            DeclareLaunchArgument(
                "stream_keyframe_interval",
                default_value="6",
                description=(
                    "x264enc key-int-max in frames; lower gives a faster Foxglove "
                    "join at the cost of bitrate."
                ),
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
 