# generic_arm_controller (Python package)

## Overview
Nodes, pure-logic modules and command-line tools of the robot-agnostic arm controller. Nodes
take everything robot-specific from parameters (the profile `config/robots/<robot>.yaml`).
Pure modules (`ik_safety`, `pose_store`, `sequence`, `teach_mode`, `marker_lock` averaging)
are kept apart from the ROS nodes so they can be unit tested without a robot. The user-facing
guide is the [repository README](../../README.md); hand-eye maths lives in
[`hand_eye/`](./hand_eye/README.md).

## Interface
Console scripts [../setup.py:entry_points]: `fk_node`, `ik_trajectory_node`, `task_saving_node_complete`, `task_executor_node_complete`, `gripper_node` (= `gripper_manager:main`), `validate_pipeline`, `install_hand_eye`, `capture_hand_eye`, `evaluate_hand_eye`, `check_saved_deltas`, `aruco_markers_tf`.

Nodes:
- `ik_trajectory_node.IKTrajectoryNode`: subscribes `pose_topic` (PoseStamped) and `joint_states_topic`; publishes `ik_result_topic` (Bool) and `ik_result_reason_topic` (String), RELIABLE depth 1; action client `FollowJointTrajectory` on `action_server_name`. Pinocchio damped least-squares IK; sends a 2-point trajectory.
- `fk_node.FKNode`: `/joint_states` -> `/fk_pose` (PoseStamped in `base_frame`).
- `gripper_manager.GripperManager` (in-code node `gripper_manager`; launched as `gripper_node`): services `/gripper/command` (refused while `/sequence_running` is true) and `/gripper/sequence_command` (`generic_arm_interfaces/GripperCommand`); handlers for `rg2`, `softhand`, `robotiq`, `franka_hand` (+ native `franka_msgs` Move when `franka_hand_native_actions`); `_auto_select` order Robotiq, Franka Hand, RG2.
- `task_saving_node_complete.PoseSaverNode` (in-code node `pose_saver_node`; launched as `task_saving_node_complete`): services `save_pose` (`SavePose`), `save_gripper_action`, `clear_saved_poses`, `relock_marker`; static TF `<marker>_locked_teach`.
- `task_executor_node_complete.TaskExecutorNode` (in-code node `task_executor_node`; launched as `task_executor_node_complete`): service `execute_saved_tasks` (`Trigger`); publishes `/target_cartesian_pose`, `/sequence_running` (Bool, transient local); subscribes `/ik_action_result[_reason]`; client `/gripper/sequence_command`; hosts `TeachModeService`.
- `aruco_markers_tf.ArucoMarkersTf`: `aruco_msgs/MarkerArray` on `markers_topic` (default `/aruco_markers/markers`) -> TF `camera_optical_frame -> aruco_marker_<id>` for ids in `marker_ids`; `primary_id` is also published as `aruco_marker`.

Pure / helper modules:
- `ik_safety`: `check_target_pose(position, quaternion, frame_id, base_frame)`, `plan_trajectory_duration(current, solution, base_duration, max_joint_speed, max_joint_step)`.
- `pose_store`: `DEFAULT_PATH`, `load`, `write`, `append`.
- `sequence`: `DEFAULT_SLEEP_S`, `run`, `check`, `pose_from_entry`, `step_label`.
- `teach_mode`: `check_request`, `controller_state`, `plan_switch`, `describe`, `ACTIVE`, `INACTIVE`; ROS side in `teach_mode_service.TeachModeService` (`/set_teach_mode`, latched `/teach_mode`).
- `marker_lock`: `MARKER_FRAME`, `is_marker_frame`, `average_transforms`, `MarkerLocker` (`sample_once`, `acquire`, `get_or_acquire`, `release`, `is_locked`, `locked_frames`, `info`); `marker_resolution.MarkerResolver` (`resolve`, `reset`; modes `MODES = ('once', 'live')`).
- `service_call.call_with_timeout(client, request, timeout_s)`; `urdf_loader.build_pinocchio_urdf(...)`.
- Tools: `validate_pipeline` (`--base-frame`, `--pose1`, `--pose2`), `capture_hand_eye`, `evaluate_hand_eye`, `install_hand_eye` (see the package README), `check_saved_deltas [json]`.
- Subpackage: [`./hand_eye/README.md`](./hand_eye/README.md).

## Invariants
- IK targets must be stamped in `base_frame` (when set), finite, with a non-zero quaternion; otherwise `false` plus a reason is published and no goal is sent [ik_safety.py:check_target_pose, ik_trajectory_node.py:pose_callback].
- The reason is published before the Bool result, because the executor reads it as soon as the Bool arrives [ik_trajectory_node.py:_publish_failure].
- A joint move above `max_joint_step_rad` is refused; duration is stretched to respect `max_joint_speed`; a limit `<= 0` disables that check [ik_safety.py:plan_trajectory_duration].
- `ik_trajectory_node` blocks at startup until the `FollowJointTrajectory` action server is available [ik_trajectory_node.py:IKTrajectoryNode.__init__].
- `save_mode` is 0 (base) or 1 (marker); other values are refused (2 gets a hint); `reference_frame` for mode 1 must satisfy `is_marker_frame` (`aruco_marker` or `aruco_marker_<id>`) [task_saving_node_complete.py:save_pose_callback, marker_lock.py:is_marker_frame].
- Saving is refused if no joint state arrived or the last one is older than `ARM_TF_MAX_AGE_S` (0.5 s) [task_saving_node_complete.py:save_pose_callback].
- The sequence file is re-read from disk on every change; a file that is not a JSON list raises `ValueError` and is never overwritten [pose_store.py:load].
- Marker-relative poses use a locked estimate (mean of `marker_lock_samples` detections younger than `marker_max_tf_age_s` and farther than `marker_min_reliable_distance_m`), not a fresh reading per waypoint, in `once` mode [marker_lock.py:MarkerLocker, marker_resolution.py:_resolve_once].
- The saving and executing nodes publish distinct locked frames (`_locked_teach` / `_locked_run`) to avoid conflicting TF [task_saving_node_complete.py:_locked_frame_name, marker_resolution.py:_locked_frame_name].
- `sequence.run` validates all entries before the first step, stops at the first failed step, and refuses moves whose `target_frame` differs from the profile's `end_effector_frame` [sequence.py:run, sequence.py:check].
- Only one sequence runs at a time (`_exec_lock`); a second `execute_saved_tasks` is refused, and so is execution while teach mode is on [task_executor_node_complete.py:execute_saved_tasks_callback].
- `/gripper/command` is refused while `/sequence_running` is true; the executor uses `/gripper/sequence_command` [gripper_manager.py:public_gripper_callback].
- Teach mode needs a non-empty `teach_mode_controller` and is refused while a sequence runs; the switch is STRICT [teach_mode.py:check_request, teach_mode_service.py:_switch].
- Gripper `move` position is clamped to [0, 1]; `open` = 1.0, `close` = 0.0 [gripper_manager.py:gripper_callback, gripper_manager.py:_resolve_position]. This logical value is the same for every gripper path and is mapped per type: RG2 width = `RG2_MAX_WIDTH_M * position`; SoftHand and Robotiq are inverted (`MAX - position * (MAX - MIN)`, so 1.0 = open); Franka Hand width = `MIN_WIDTH + position * (MAX_WIDTH - MIN_WIDTH)`, also in the native Move path [gripper_manager.py:_handle_rg2, _handle_softhand, _handle_robotiq, _handle_franka_hand, _handle_franka_hand_native_impl]. The request's `gripper_type` is ignored by `GripperManager` (profile `default_gripper_type`, or auto-select).
- Timeouts: IK completion 20 s, gripper 10 s (executor); controller manager 5 s [task_executor_node_complete.py:IK_COMPLETION_TIMEOUT_S, GRIPPER_TIMEOUT_S, teach_mode_service.py:CONTROLLER_MANAGER_TIMEOUT_S].
- Pure modules must stay free of ROS imports: `ik_safety`, `pose_store`, `sequence`, `teach_mode`, `hand_eye/*`.

## Side Effects
- Disk: `pose_store.write` replaces the sequence file (`ARM_POSES_FILE`, default `~/ros2_ws/src/task_result/robot_poses_ws.json`) atomically (temp file + `os.replace`); `clear_saved_poses` copies a non-empty file to `backup_poses_<timestamp>.json` in the same directory first [pose_store.py:write, task_saving_node_complete.py:clear_poses_callback].
- Disk: `/tmp/<robot_type>_pinocchio_final_<pid>.urdf` written by `urdf_loader.build_pinocchio_urdf`, which runs `ros2 run xacro xacro` as a subprocess [urdf_loader.py].
- Disk (tools): `capture_hand_eye` writes `<ws>/calibration_results/captures/<robot>_<UTC>.json`; `install_hand_eye` backs up and rewrites `calibration_results/hand_eye_transform_<robot>.yaml`, refusing changes above `MAX_DELTA_MM` (100) / `MAX_DELTA_DEG` (20) without `--force`.
- TF: static `<marker>_locked_teach` and `<marker>_locked_run`; dynamic `aruco_marker_<id>`.
- Topics/services: `/target_cartesian_pose`, `/sequence_running` (latched), `/teach_mode` (latched), IK results, `/fk_pose`, gripper commands (`/finger_width_trajectory_controller/joint_trajectory`, `/robotiq_gripper_controller/commands`, Robotiq/Franka Hand actions, QB `set_command`).
- Controller manager: `switch_controller` / `list_controllers` for teach mode.
- Executor steps sleep (default 0.4 s after a move, 1.5 s after a gripper step, `sleep_time` per step) [sequence.py:DEFAULT_SLEEP_S].
- Calls `time.sleep` inside callbacks (`MarkerLocker.acquire`, `call_with_timeout`), so callers must run on a multithreaded executor or a dedicated TF listener thread.

## Verification
- Run: `colcon test --packages-select generic_arm_controller && colcon test-result --verbose` or `python3 -m pytest test/` from the package root (not run here)
