# Changelog

## 0.1.0 (2026-12-17)

First tagged release.

- One repository with the control stack (`generic_arm_controller`) and its contract (`generic_arm_interfaces`: services and
  ROS4HRI skill declarations), previously a repository of its own.
- Independent of the language and gesture front-ends: the launch file no longer starts `llm_app` and `hand_gestures`, and
  the arguments `enable_llm` and `enable_gestures` are gone.
- The sequence file can be moved with `ARM_POSES_FILE`.
- `generic_arm_controller.repos` lists the packages to build from source.
- Checked in Gazebo (FR3): teach, replay, stop during a motion and replay again.
