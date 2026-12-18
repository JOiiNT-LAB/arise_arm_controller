"""
Pure logic of replaying a saved sequence (no ROS).

task_executor_node_complete runs the steps of robot_poses_ws.json in order: this module holds
the rules (stop at the first failure, pause after each step, result messages) and the parsing
of a saved pose, so they can be unit tested without a robot. The node supplies the function
that actually moves the arm or the gripper.
"""

import time

# Pause after a successful step, overridable per step with "sleep_time" in the JSON.
# After a move: FollowJointTrajectory reports success when the planned trajectory time is
# over, not when the real arm has stopped oscillating; a short pause keeps the next target
# from being sent while it is still settling.
DEFAULT_SLEEP_S = {'move': 0.4, 'gripper': 1.5}


def step_label(index, entry):
    """Name shown in logs and results: task_name, else the gripper command, else 'Task N'."""
    return entry.get('task_name', entry.get('command', f'Task {index + 1}'))


STOPPED = 'Sequence stopped by request'


def step_summary(entry):
    """One short line for people: what the step does and relative to what."""
    if entry.get('task_type', 'move') == 'gripper':
        command = entry.get('command', '?')
        if command == 'move':
            return f"gripper to {float(entry.get('position', 0.0)) * 100:.0f}%"
        return f'{command} gripper'
    frame = entry.get('source_frame', '')
    if frame.startswith('object_'):
        reference = frame[len('object_'):].replace('_', ' ')
    elif entry.get('type') == 'relative' or 'marker' in frame:
        reference = 'marker'
    else:
        reference = 'base'
    return f"move {entry.get('task_name', '')} ({reference})".replace('  ', ' ')


def run(entries, run_step, logger, sleep=time.sleep, end_effector_frame=None,
        should_stop=lambda: False, on_step=lambda index: None):
    """
    Run entries in order; return (success, message).

    run_step(task_type, entry) performs one 'move' or 'gripper' step and returns
    (ok, failure_reason). The sequence stops at the first failed step: the following
    steps were taught assuming it succeeded (e.g. closing the gripper after a move that
    never happened). logger needs info() and error() (a ROS logger does).
    should_stop() is checked before every step and after a failed one: if true the
    sequence ends with STOPPED. on_step(index) is called when a step starts.
    """
    problem = check(entries, end_effector_frame)
    if problem:
        logger.error(f"Sequence not started: {problem}")
        return False, f"Sequence not started: {problem}. No step executed."

    total = len(entries)
    done = 0
    for i, entry in enumerate(entries):
        if should_stop():
            logger.error(f"{STOPPED} before step {i + 1}/{total}.")
            return False, STOPPED
        on_step(i)
        task_type = entry.get('task_type', 'move')
        label = step_label(i, entry)
        logger.info(f"--- [{i + 1}/{total}] type={task_type}  label={label} ---")

        if task_type in DEFAULT_SLEEP_S:
            ok, reason = run_step(task_type, entry)
        else:
            ok, reason = False, f"Unrecognized task_type '{task_type}'"

        if not ok and should_stop():
            logger.error(f"{STOPPED} during step {i + 1}/{total}.")
            return False, STOPPED
        if not ok:
            reason = reason or 'unknown reason'
            skipped = total - (i + 1)
            logger.error(f"Sequence stopped at step {i + 1}/{total} ('{label}'): {reason}. "
                         f"{skipped} remaining steps not executed.")
            return False, (f"Stopped at step {i + 1}/{total} ('{label}'): {reason}. "
                           f"{done} steps OK before it, {skipped} not executed.")

        done += 1
        pause = float(entry.get('sleep_time', DEFAULT_SLEEP_S[task_type]))
        if pause > 0.0:
            logger.info(f"Attesa di stabilità per {pause} secondi...")
            sleep(pause)

    logger.info(f"Sequence completed: {done} steps OK.")
    return True, f"Executed {total} tasks: {done} OK, 0 failed."


def check(entries, end_effector_frame=None):
    """
    Return why the saved sequence cannot run, or None.

    Checked before the first step: a hand-edited typo ("sleep_time": "2s", "x": "abc") used to
    raise in the middle of the replay, with the arm already moving, and kill the executor node.
    A move saved for another end effector frame (another robot, an older profile) is refused:
    the IK would put this robot's end effector where that frame was, centimetres off.
    """
    for i, entry in enumerate(entries):
        if not isinstance(entry, dict):
            return f'step {i + 1} is not a JSON object'
        task_type = entry.get('task_type', 'move')
        try:
            float(entry.get('sleep_time', 0.0))
            if task_type == 'move':
                pose_from_entry(entry)
                saved = entry.get('target_frame')
                if end_effector_frame and saved and saved != end_effector_frame:
                    raise ValueError(f"saved for end effector '{saved}', this robot's IK "
                                     f"uses '{end_effector_frame}'")
            elif task_type == 'gripper':
                float(entry.get('position', 0.0))
                if not all(isinstance(entry.get(k, ''), str) for k in ('command', 'gripper_type')):
                    raise ValueError('command and gripper_type must be text')
        except (TypeError, ValueError) as e:
            return f"step {i + 1} ('{step_label(i, entry)}'): {e}"
    return None


def pose_from_entry(entry):
    """
    Return (source_frame, (x, y, z), (qx, qy, qz, qw)) of a saved 'move' step.

    Raise ValueError with the failure reason shown to the user if a field is missing.
    """
    if 'source_frame' not in entry:
        raise ValueError('Missing source_frame')
    if not isinstance(entry['source_frame'], str):
        raise ValueError('source_frame must be text')
    try:
        t = entry['transform']['translation']
        r = entry['transform']['rotation']
        return (entry['source_frame'], tuple(float(t[k]) for k in 'xyz'),
                tuple(float(r[k]) for k in 'xyzw'))
    except KeyError as e:
        raise ValueError(f'Incomplete transform: missing {e}') from None
    except (TypeError, ValueError) as e:  # "transform": null, "x": "abc", ...
        raise ValueError(f'Invalid transform: {e}') from None
