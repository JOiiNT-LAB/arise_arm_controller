# hand_eye

## Overview
ROS-free logic behind the hand-eye command-line tools (`capture_hand_eye`, `evaluate_hand_eye`,
`install_hand_eye` in the parent package). `calibration_io` reads, validates, compares and
writes calibration YAML files and locates profiles and the workspace; `evaluate` scores a
calibration against a capture by how still a fixed marker stays in the base frame.

## Interface
- `calibration_io.py`
  - `CalibrationError(ValueError)`; constants `REQUIRED_KEYS`, `QUATERNION_NORM_TOLERANCE`.
  - `validate(data)`, `load_calibration(path)`, `normalized(data)`, `translation(data)`, `quaternion(data)`, `quaternion_norm(data)`, `same_frames(a, b)`, `delta(a, b)` (returns mm, degrees).
  - `save_calibration(path, data)` returns `(resolved_path, was_symlink)`.
  - `package_share_dir()`, `workspace_dir()`, `load_robot_profile(robot, share_dir=None)`, `calibration_file(robot, calibration_dir=None)`; these need a sourced ROS environment (`ament_index_python`).
- `evaluate.py`
  - `MIN_SAMPLES`, `mat(t, q)`, `calibration_matrix(cal)`, `load_capture(path)` returns `(G, M, camera_offset)`.
  - `marker_in_base(g, x, m)`, `stats(points)`, `evaluate(g, m, offset, cal)`, `fit(g, m, offset, start_cal)`.
- Calibration file schema: `parent_frame_id`, `child_frame_id`, `translation{x,y,z}`, `rotation{x,y,z,w}` [calibration_io.py:REQUIRED_KEYS].
- Capture file schema read by `load_capture`: `samples[]` with `ee_t`, `ee_q`, `marker_t`, `marker_q`, plus `camera_offset{t,q}` [evaluate.py:load_capture].

## Invariants
- A calibration is usable only if it is a YAML mapping with all `REQUIRED_KEYS`, non-empty string frame ids, finite numeric translation and rotation, and a non-zero quaternion [calibration_io.py:validate].
- `normalized` returns a new dict with a unit quaternion; the input is not modified [calibration_io.py:normalized].
- `calibration_io.py` and `evaluate.py` never touch ROS topics or nodes; only the location helpers import `ament_index_python` lazily [calibration_io.py:package_share_dir].
- A capture with fewer than `MIN_SAMPLES` (10) samples is rejected [evaluate.py:load_capture].
- Calibration files describe flange -> `camera_link`; the evaluated transform is `calibration @ camera_offset` [evaluate.py:evaluate].
- `fit` returns a calibration with the same `parent_frame_id`/`child_frame_id` as the starting one and a unit quaternion [evaluate.py:fit].
- The profile is read from `config/robots/<robot>.yaml` under `['/**']['ros__parameters']` [calibration_io.py:load_robot_profile].

## Side Effects
- `save_calibration` writes through a symlink without breaking it: temp file in the target's directory, then `os.replace`; creates the directory if missing; removes the temp file on failure [calibration_io.py:save_calibration].
- `load_calibration`, `load_robot_profile` and `load_capture` read files; `evaluate.fit` runs `scipy.optimize.least_squares` (CPU only).
- No network or global state.

## Verification
- Run: `python3 -m pytest test/test_hand_eye.py` (from the package root; not run here)
