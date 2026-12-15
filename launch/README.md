# launch

## Overview
`robot_vision_ik_traj_setup.launch.py` is the package's only launch file. It starts the
robot-agnostic control stack for one profile `config/robots/<robot>.yaml`, which is passed to
every node. Controllers and the robot driver are started elsewhere (the Gazebo bringup or the
real-hardware driver).

## Interface
- Launch arguments [robot_vision_ik_traj_setup.launch.py:generate_launch_description]:
  `robot` (profile name), `enable_realsense`, `enable_qb`, `enable_llm`, `enable_gestures`,
  `marker_id`, `marker_size`, `marker_ids`, `aruco_image_topic`, `aruco_camera_info_topic`.
- Nodes started: `fk_node`, `ik_trajectory_node`, `gripper_node`, `task_executor_node_complete`, `task_saving_node_complete`; static TF `camera_hand_eye_tf_publisher` (`tf2_ros static_transform_publisher`).
- ArUco: `aruco_ros single` (`aruco_single`) when `marker_ids` is empty; otherwise `aruco_ros marker_publisher` (`aruco_markers`) plus `generic_arm_controller aruco_markers_tf` (`marker_ids`, `primary_id = marker_id`).
- Optional includes: `realsense2_camera`, QB SoftHand driver, `llm_app/llm_app.launch.py` and `hand_gestures/hand_gestures.launch.py` (both via `TimerAction`, 3 s).
- `load_calibration_from_yaml(context)` and `_robot_profile(robot)` are module helpers.

## Invariants
- If the profile sets `hand_eye_tf_from_urdf: true` no hand-eye TF is published (the camera is in the robot model) [robot_vision_ik_traj_setup.launch.py:load_calibration_from_yaml].
- Otherwise `calibration_results/hand_eye_transform_<robot>.yaml` must exist in the package share dir, or launch raises `FileNotFoundError`; a malformed file raises `RuntimeError` [robot_vision_ik_traj_setup.launch.py:load_calibration_from_yaml].
- `aruco_single` and `aruco_markers`/`aruco_markers_tf` are mutually exclusive via `marker_ids` conditions [robot_vision_ik_traj_setup.launch.py:aruco_detect_node].
- `llm_app` and `hand_gestures` start 3 s after the other nodes so their services are registered [robot_vision_ik_traj_setup.launch.py:llm_app_delayed].
- ArUco nodes use `camera_color_optical_frame` as camera/reference frame and publish marker frame `aruco_marker`.

## Side Effects
- Spawns the processes above; reads the profile and calibration YAML at launch.
- Only the saving node writes the poses JSON under `~/ros2_ws/src/task_result/` (see the package contract); IK and FK write `/tmp/<robot_type>_pinocchio_final_<pid>.urdf`.

## Verification
- Run: `ros2 launch generic_arm_controller robot_vision_ik_traj_setup.launch.py robot:=fr3_real` (needs the robot driver; not run here)
