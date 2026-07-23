# Renesas Vision-Based Grasping

Top-level launch and configuration package for the vision-based pick-and-place
demo: a Piper arm with a dexterous hand picks objects detected by a RealSense
camera + YOLOX and drops them in a bin, driven by a BehaviorTree.CPP mission.

The package supports two Renesas targets, selected at build time by the
`PRODUCT` variable (environment or `-DPRODUCT=...`): **V2H** (RZ/V2H, DRP-AI
YOLOX detector) and **V4H** (R-Car V4H, `rcar_object_detection` detector).
CMake fails with an error if `PRODUCT` is unset, and only the perception
launch file matching the selected platform is installed.

The package wires together:

- RealSense D4xx camera bringup (`realsense2_camera`)
- YOLOX soft-object detection (`rzv_soft_objects_detection` on V2H,
  `rcar_object_detection` on V4H)
- 3D object-pose extraction from detections + aligned depth (`get_object_pose_server`)
- arm motion servers: pose moves, trajectory planning, speed control
- force-aware and position-only end-effector (hand) control servers
- the behavior-tree engine, the pick-place module plugin, and the mission tree
- a tree manager exposing start / pause / resume / restart / stop control
- Foxglove visualization: bounding-box overlays, inference-timing overlay, and
  an H.264 `CompressedVideo` stream of the color image

The package contains no code of its own — `CMakeLists.txt` only installs
`launch/`, `config/`, and `trees/`.

## Launch Files

| Launch file | Platform | Purpose |
|---|---|---|
| `perception_realsense_camera.launch.py` | V2H | RealSense camera + YOLOX detection (DRP-AI), Foxglove bridge, bounding-box and inference-timing overlays, and H.264 color-image streaming. |
| `perception_realsense_camera_rcar.launch.py` | V4H | Same pipeline with the detector swapped to `rcar_object_detection` and the H.264 streaming node dropped. Detection topics keep the `/yolox_soft_objects_detection/*` names so the behavior layer works unchanged. |
| `behavior_bringup.launch.py` | both | Execute-layer servers (end-effector, move-to-pose, arm speed, object pose, trajectory planning), tree manager, and BT engine. |

Only the perception launch file matching the build-time `PRODUCT` is
installed. Per-platform Foxglove layouts live in `config/foxglove/` (see the
Foxglove section).

## Behavior Tree

`trees/MainTree.xml` is the mission loaded by the BT engine.

`MainTree` retries `RunPickPlaceMission` up to 3 times, then returns home; if
that fails it force-returns home and reports failure. `RunPickPlaceMission`
clears `error_state`, homes, sleeps 3 s, then runs `PickPlaceLoop`; on loop
exit, `IsLoopExitClean` fails the mission if `error_state` is `MoveFailed` or
`EEFailed`.

`PickPlaceLoop` is a `KeepRunningUntilFailure` around one pick-place cycle:

```text
PauseGate -> MoveToHomePhase -> PerceptionAndCompute
          -> PickWithRecovery -> PlaceIfPicked
```

- **`PauseGate`** sits at the top of the loop body: it subscribes to the tree
  manager's latched `/bt/tree_paused` topic and returns RUNNING while paused,
  so a `pause` command holds the mission at the start of the next cycle.
- **Perception** (`CheckPoseConsistency` on `{detect_object_service}`) retries
  indefinitely until a stable detection; `ComputeGraspPose` fills the
  pick/place/rescan poses.
- **`PickWithRecovery`** never fails the loop for a bad object: on
  `EEFailed` it rescans once (`MoveToRescan`, re-detect with the previous
  object as prior under a 10 s timeout, `UpdateGraspPoseSingle` with a 0.05 m
  match threshold) and retries the pick; if that also fails the object is
  skipped (`pick_result = Skip`). `MoveFailed` or an unknown error aborts the
  loop.
- **`PlaceIfPicked`** runs `PlacePhase` only when `pick_result == 'Ok'`;
  a skipped object goes straight home and the loop continues.

The `MoveToHomePhase`, `PickPhase`, `PlacePhase` and `MoveToRescan` subtrees
come from the `pick_place_module` plugin, not this file.

## Dependencies

| Package/key | Used by |
|---|---|
| `behavior_tree_engine` | `bt_engine` lifecycle node |
| `behavior_tree_manager` | `tree_manager_node` (start/pause/resume/restart/stop) |
| `grasp_bt_plugins` | perception/grasp BT nodes (`CheckPoseConsistency`, `ComputeGraspPose`, ...) |
| `pick_place_module` | `MoveToHomePhase` / `PickPhase` / `PlacePhase` / `MoveToRescan` subtrees |
| `arm_move_to_pose_server` | `/move_to_pose` action |
| `arm_speed_server` | `/set_arm_speed` service |
| `end_effector_control_server` | `/gripper_action` (force and no-force executables) |
| `get_object_pose_server` | `/grasp/get_poses` service (detections + depth -> 3D poses) |
| `plan_trajectory_server` | `/plan_path` trajectory planning |
| `rzv_model` | DRP-AI model files for YOLOX (V2H only) |
| `realsense2_camera` | camera bringup included by the perception launch |
| `rzv_soft_objects_detection` | YOLOX soft-object model node (V2H only) |
| `rcar_object_detection` | R-Car YOLOX detector node (V4H only) |
| `foxglove_keypoint_publisher`, `foxglove_bridge` | overlay topics and Foxglove WebSocket bridge |
| `ros_gst_image_bridge` | H.264 `CompressedVideo` stream of the color image (V2H only) |

The platform-specific rows are declared in `package.xml` with
`condition="$PRODUCT == '...'"`, so rosdep resolution also follows the
selected platform.

## Usage

### Build

The `PRODUCT` variable is exported by default in the cross-compilation environment, so `cross-colcon-build` does not require `-DPRODUCT=...` on the command line.

`renesas_vision_based_grasping` is hardware-neutral, so its package dependencies
do not select a particular arm-and-hand assembly. Consequently, building only
`--packages-up-to renesas_vision_based_grasping` does not install either hand's
packages. Build the application together with the assembly for the hardware
that will be used.

For the Piper arm + Inspire RH56E2 hand:

```bash
cross-colcon-build --packages-up-to \
  renesas_vision_based_grasping \
  piper_arm_inspire_rh56e2_hand_bringup
```

For the Piper arm + Ruiyan RH2 hand:

```bash
cross-colcon-build --packages-up-to \
  renesas_vision_based_grasping \
  piper_arm_ruiyan_hand_bringup \
  ruiyan_rh2_hand_bringup
```

The standalone `ruiyan_rh2_hand_bringup` package is included because it
installs the `ruiyan_rh2_init.sh` CAN initialization script used below. A full
`cross-colcon-build` also builds both hardware variants, but is unnecessary
when only one hand is deployed.

After deploying the `install/` tree to the target, install binary runtime
dependencies declared by the installed package manifests, such as
`foxglove_bridge`:

```bash
rosdep install --from-paths ./install/*/share --ignore-src -r -y
```

Source the workspace install before launching:

```bash
source install/setup.bash
```

Bring up the robot (arm + hand) first with the appropriate bringup package,
then start perception and the behavior layer.

### Robots

For the Piper arm + Inspire RH56E2 hand, use:

```bash
ros2 launch piper_arm_inspire_rh56e2_hand_bringup piper_arm_inspire_rh56e2_hand_joint_position.launch.py use_mock_hardware:=false camera_mode:=eye_in_hand arm_can_interface:=can2 arm_speed:=40 serial_port:=/dev/ttyUSB0
```

For the Piper arm + Ruiyan RH2 hand, use:

```bash
# Bring up the CAN interface of hand first.
cd ~/ros2_ws
./install/ruiyan_rh2_hand_bringup/share/ruiyan_rh2_hand_bringup/setup/ruiyan_rh2_init.sh

# Change the CAN interface of the arm/hand if needed.
ros2 launch piper_arm_ruiyan_hand_bringup piper_arm_ruiyan_hand_joint_position.launch.py use_mock_hardware:=false camera_mode:=eye_in_hand arm_can_interface:=can2 arm_speed:=40 hand_can_interface:=can3
```

During launch, please enter the password to init the CAN interface of the Piper arm.

### Perception

Starts the RealSense camera (configured by
`config/realsense/realsense_config.yaml`), the platform's YOLOX detector, the
Foxglove bridge, and the visualization nodes. Detections are published on
`/yolox_soft_objects_detection/bounding_box`.

On RZ/V2H (confidence threshold `0.7`, IoU threshold `0.45`):

```bash
ros2 launch renesas_vision_based_grasping perception_realsense_camera.launch.py
```

On R-Car V4H (confidence threshold `0.4`, no H.264 streaming node; the only
argument is `yolox_model_type`, default `yolox_soft`, a model key in
`rcar_object_detection`'s `config/models/models_config.yaml`):

```bash
ros2 launch renesas_vision_based_grasping perception_realsense_camera_rcar.launch.py
```

Arguments of the RZ/V2H launch:

| Argument | Default | Description |
|---|---|---|
| `yolox_model_type` | `yolox_soft_objects` | Name of the soft-objects detection model folder. |
| `stream_image_topic` | `/camera/camera/color/image_raw` | Raw color image topic compressed for Foxglove streaming. |
| `stream_compressed_topic` | empty | `foxglove_msgs/CompressedVideo` output topic; empty derives `<stream_image_topic>/compressed_video`. |
| `stream_framerate` | `15/1` | appsrc framerate (num/den); match the RealSense color FPS. |
| `stream_bitrate` | `4000` | x264enc target bitrate in kbps. |
| `stream_keyframe_interval` | `6` | x264enc key-int-max in frames; lower gives a faster Foxglove join at the cost of bitrate. |

#### RealSense fails with `VIDIOC_QBUF`

On an RZ/V2H target, errors such as the following usually mean that the
`uvcvideo` module is using the DMA-BUF allocator required by the generic USB
camera GStreamer pipeline, which is incompatible with Intel RealSense:

```text
xioctl(VIDIOC_QBUF) failed Last Error: Invalid argument
Failed to resolve request. Request: Z16 640x480
```

Check the active allocator:

```bash
cat /sys/module/uvcvideo/parameters/allocators
```

If it reports `1`, stop the perception launch and reload `uvcvideo` with the
RealSense-compatible allocator. Also update the persistent setting so that a
reboot does not restore the incompatible value:

```bash
echo 'options uvcvideo allocators=0' | \
  sudo tee /etc/modprobe.d/rzv2h-uvcvideo.conf
sudo modprobe -r uvcvideo
sudo modprobe uvcvideo allocators=0
cat /sys/module/uvcvideo/parameters/allocators
```

The final command must report `0`. If `modprobe -r` reports that the module is
in use, stop every process using `/dev/video*` before retrying. Relaunch
perception and confirm that both streams produce frames:

```bash
ros2 topic echo --once /camera/camera/color/image_raw
ros2 topic echo --once /camera/camera/depth/image_rect_raw
```

A warning that `~/.realsense-config.json` is missing is non-fatal; the camera
is configured by this package's `config/realsense/realsense_config.yaml`.

### Behavior Layer

Starts the execute-layer servers, the tree manager, and the BT engine.

For the Inspire RH56E2 hand, use:

```bash
ros2 launch renesas_vision_based_grasping behavior_bringup.launch.py
```

For the Ruiyan RH2 hand, use:

```bash
ros2 launch renesas_vision_based_grasping behavior_bringup.launch.py eef_control_mode:=no_force
```

| Argument | Default | Description |
|---|---|---|
| `eef_control_mode` | `force` | Which end-effector server to launch: `force` (Inspire RH56E2, mode-1 force hold) or `no_force` (e.g. Ruiyan RH2, plain position control). Both advertise the same `/gripper_action`, so the trees are hand-agnostic. |
| `params_file` | empty | Optional override path to a YAML parameter file; empty uses this package's `config/params.yaml`. |

Nodes started:

| Node name | Package / executable |
|---|---|
| `end_effector_control_action_server_force` **or** `..._no_force` | `end_effector_control_server` (one of two executables, chosen by `eef_control_mode`) |
| `move_to_pose_action_server` | `arm_move_to_pose_server` / `move_to_pose_joint_action_server_node` |
| `arm_speed_server` | `arm_speed_server` / `arm_speed_server_node` |
| `get_object_pose_server` | `get_object_pose_server` (launched with `LD_PRELOAD=libfastcdr.so.2` as a librealsense2 workaround) |
| `plan_trajectory_server_node` | `plan_trajectory_server` |
| `tree_manager_node` | `behavior_tree_manager` |
| `bt_engine` | `behavior_tree_engine` / `behavior_tree_engine_node` (lifecycle node) |

The BT engine is started after a 10 s `TimerAction` (so the servers advertise
their actions/services first) and the launch only emits the **CONFIGURE**
lifecycle transition ~2 s later — configuring builds the tree from
`params.yaml` but does not tick it. **ACTIVATE comes from the tree manager's
`start` command**, so nothing moves until you send:

Before starting, you must see the following log messages from the BT engine:

```
[behavior_tree_engine_node-7] [INFO] [xx.xx] [bt_engine]: Configured stack: Vision-Based Grasping Stack
```

Then you can start the tree:

```bash
ros2 service call /bt/tree_control bt_interfaces/srv/TreeControl "{command: start}"
```

### Demo Control

`tree_manager_node` serves `/bt/tree_control`
(`bt_interfaces/srv/TreeControl`) with the commands **start / pause / resume /
restart / stop** and drives the `bt_engine` lifecycle node accordingly
(configure/activate on start, deactivate/cleanup on stop/restart). It also
publishes a latched `std_msgs/Bool` on `/bt/tree_paused` (consumed by the
tree's `PauseGate`) and a latched result string on `/bt/tree_control_result`.
Pause takes effect at the next pause gate; in-flight arm motion finishes first.

```bash
ros2 service call /bt/tree_control bt_interfaces/srv/TreeControl "{command: pause}"
ros2 service call /bt/tree_control bt_interfaces/srv/TreeControl "{command: resume}"
ros2 service call /bt/tree_control bt_interfaces/srv/TreeControl "{command: stop}"
```

## Configuration

`config/params.yaml` is the single source of truth and is passed to every
server and the BT engine by `behavior_bringup.launch.py`.

The `bt_engine:` section holds the engine settings (`tree_package:
renesas_vision_based_grasping`, `main_tree: MainTree.xml`, `tick_period_ms: 100`,
`module_plugin: pick_place_module/PickPlaceModule`, `plugin_libraries:
grasp_bt_plugins`) plus the nested plugin parameters:

- `pick_place_module` — motion speeds/tolerances, gripper open/close
  positions, per-object per-finger `force_threshold` maps (grams, for the
  force EEF server's mode-1 hold), and the home pose.
- `grasp_bt_plugins` — action/service names (`/move_to_pose`,
  `/gripper_action`, `/set_arm_speed`, `/grasp/get_poses`), workspace limits,
  grasp geometry, the place (drop-bin) pose, and per-class grasp profiles.

Object class keys must match the `yolox_soft_objects` model names: `carrot`,
`coke`, `egg`, `pp_cup`, and `sponge`; unknown classes fall back to `default`.

The remaining top-level sections configure the execute-layer server nodes
(trajectory limits and IK for `plan_trajectory_server_node`, depth topics for
`get_object_pose_server`, action names and gripper mappings for the
end-effector servers, and topics for the move-to-pose and arm-speed servers).
The `action_name` values there are what the servers actually advertise and
must match `grasp_bt_plugins.end_effector_action`.

`config/realsense/realsense_config.yaml` holds the camera stream
configuration: 640x480 @ 15 FPS color YUYV + depth, aligned depth enabled,
point cloud and infrared disabled.

## Foxglove

The perception launch starts `foxglove_bridge` on the target. Connect Foxglove
Studio to:

```text
ws://<target-ip>:8765
```

Two layouts ship in `config/foxglove/`, one per platform — they differ only
in the image panel's topic:

| Layout | Platform | Image topic |
|---|---|---|
| `vision_base_grasping.json` | V2H | H.264 `CompressedVideo` stream (`/camera/camera/color/image_raw/compressed_video`) |
| `vision_base_grasping_rcar.json` | V4H | raw color image (`/camera/camera/color/image_raw`; no H.264 stream on V4H) |

Both layouts show the bounding-box overlay (`/bbox_visualization`) and the
inference-timing overlay (`/inference_timing_visualization`) as annotations on
the image panel, and provide service-call buttons for `/bt/tree_control`. On
V2H the stream carries the camera header stamps so video lines up with
detection topics on the Foxglove timeline.

## Package Notes

- Build type: `ament_cmake`
- Installed directories: `launch/`, `config/`, and `trees/`; the build-time
  `PRODUCT` variable (V2H/V4H) selects which perception launch file is
  installed
- The RZ/V2H perception launch sets `TVM_NUM_THREADS=3` for DRP-AI inference
- `get_object_pose_server` is launched with
  `LD_PRELOAD=/opt/ros/jazzy/lib/libfastcdr.so.2`: librealsense2 2.58.1's
  `BUILD_ROSBAG2` build path bundles fastcdr v1, which clobbers ROS's fastcdr
  v2 and segfaults at node construction. Remove once the SDK is rebuilt with
  `BUILD_ROSBAG2=OFF` or fixed upstream.
- The BT engine node must be named `bt_engine` so the `bt_engine:` namespace
  in `params.yaml` binds to it; its tick timer is created in `on_activate`, so
  it never ticks until the tree manager activates it.
