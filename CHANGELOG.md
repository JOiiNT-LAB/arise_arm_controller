# Changelog

## Unreleased

- Poses relative to an object without a marker: `reference_frame: object_<description>`, located by the optional
  `arise_object_locator`.
- A stop received while the marker or object is being measured no longer lets the next move start.
- `/relock_marker` measures what is in use; it no longer fails for a marker that is not there.
- The `gripper` skill tells the LLM that "pick up the cube" is not a gripper command: it closed the gripper.
- `pick_object` is declared as implemented, so the chat offers it (before, "prendi il cubo rosso" closed the gripper).
- `/sequence_state` (`SequenceState`, latched): the saved steps as readable lines, the step running and the result
  of the last run or pick. Nothing existing changes: `/sequence_running` and the file format stay.
- `/pick_object` (`PickObject`, skill `pick_object`): finds an object with `arise_object_locator` and picks it up
  from above (open, above, down, close, lift), with the `pick_*` parameters of the robot profile (`fr3.yaml`).
  Tested in Gazebo with SAM 3: 10 picks out of 10. It refuses a name that describes nothing ("piece", "the object",
  "pezzo"), which would pick whatever the camera finds; "prendi il pezzo" in the chat closes the gripper.

## 0.1.0 (2026-12-17)

First tagged release.

- One repository with the control stack (`generic_arm_controller`) and its contract (`generic_arm_interfaces`: services and
  ROS4HRI skill declarations), previously a repository of its own.
- Independent of the language and gesture front-ends: the launch file no longer starts `llm_app` and `hand_gestures`, and
  the arguments `enable_llm` and `enable_gestures` are gone.
- The sequence file can be moved with `ARM_POSES_FILE`.
- `generic_arm_controller.repos` lists the packages to build from source.
- Checked in Gazebo (FR3): teach, replay, stop during a motion and replay again.
