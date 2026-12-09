# lasr_manipulation_actions

Grasping pipeline for TIAGo's arm: detect an object with open-vocabulary detection, then
pick it with a pregrasp motion, a sideways alignment of the arm, and the gripper. Arm motion
is planned with MoveIt 2 through [pymoveit2](https://github.com/AndrejOrsula/pymoveit2)
(`arm_torso` group, `arm_tool_link` end effector).

The Python package is imported as `lasr_manipulation_actions` (source in
`manipulation_actions/`).

## Quick start

```bash
ros2 launch lasr_manipulation_actions manipulation.launch.py

# 1. detect objects (published on /object_centroids by the open-vocabulary visualizer)
ros2 topic pub --once /detect std_msgs/msg/String "{data: 'cup, bottle'}"

# 2. pick one of them
ros2 topic pub --once /command std_msgs/msg/String "{data: 'grasp cup'}"
```

Or drive everything from a window with `ros2 run lasr_manipulation_actions grasp_gui`.

`manipulation.launch.py` starts:

- `lasr_vision_open_vocabulary`'s `open_vocabulary_node` (with that package's
  `config/params.yaml`) and `detection_visualizer`;
- this package's `manipulation_actions_node` with `config/params.yaml`.

MoveIt 2 for TIAGo (`move_group`) and the arm, torso and gripper controllers must already
be running (on the robot, or via `ros2 launch simulation sim.launch.py`).

## Node: `lasr_manipulation_actions`

Executable: `manipulation_actions_node`

### Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/command` | `std_msgs/String` | sub | Commands, see below. Commands arriving while one is running are ignored. |
| `/object_centroids` | `lasr_vision_interfaces/Detection3DArray` | sub | Latest detections, with points in `map`. |
| `/joint_states` | `sensor_msgs/JointState` | sub | Current arm joint positions. |

### Commands

| Command | Action |
|---|---|
| `home` | Move arm and torso to the home configuration. |
| `init_grasp` | Run the pregrasp trajectory only. |
| `grasp <object>` | Find the first detection whose name contains `<object>`, transform its point from `map` to `target_frame`, and run the pick sequence. |

Pick sequence:

1. **Pregrasp**: a fixed three-waypoint joint trajectory that brings the arm up in front of the robot.
2. **Align Y**: rotate `arm_1_joint` in steps (`align_y_step_coarse` when more than 10 cm away,
   otherwise `align_y_step_fine`) until the gripper's y is within `align_y_tolerance` of the
   object's y, or `align_max_iterations` is reached.
3. **Approach**: open the gripper.
4. **Close** the gripper (`/gripper_controller/follow_joint_trajectory`).
5. **Retreat**: raise the torso by 5 cm (max 0.35 m).

### Parameters (`config/params.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `target_frame` | `base_footprint` | Frame the object point is transformed into before planning. |
| `align_y_tolerance` | `0.05` | Y alignment tolerance (m). |
| `align_y_step_coarse` | `0.15` | `arm_1_joint` step (rad) when far from the target. |
| `align_y_step_fine` | `0.10` | `arm_1_joint` step (rad) when close to the target. |
| `align_max_iterations` | `100` | Maximum alignment steps. |
| `pregrasp_motion` | `pregrasp` | Declared but not used (the pregrasp is a hard-coded trajectory). |
| `grasp_z` | `0.77` | Declared but not used. |
| `retreat_z` | `0.95` | Declared but not used. |

## Tools

### `grasp_gui`

A Tk window showing the head camera image and the current detections, with buttons for
**Detect** (publishes the typed comma-separated queries on `/detect`), **Home**,
**Init Grasp** and **Grasp Selected** (publish on `/command`). The arrow keys move the head
(`/head_controller/follow_joint_trajectory`). Needs a display.

### `arm_cli`

An interactive terminal tool for testing arm motions directly (it does not use
`manipulation_actions_node`). It reads `/object_centroids` and publishes collision objects
on `/collision_object`, base motions on `/cmd_vel` and debug markers on `/arm_cli_debug`.

| Key | Action |
|---|---|
| `1`–`9` | Select a target object from `/object_centroids` |
| `o` | List objects |
| `i` | Go to the init (pregrasp) pose |
| `g` | Full grab: init → approach → close gripper → retreat |
| `x` | Approach only (no gripper) |
| `a` | Auto-align `arm_1_joint` so the gripper's y matches the target |
| `l` / `r` | `arm_1_joint` left / right |
| `u` / `d` | Torso up / down |
| `+` / `-` | Change step size |
| `p` | Print status and error to target |
| `h` | Help |
| `q` | Quit |

## Dependencies

- `pymoveit2` must be installed in the workspace (it is not declared in `package.xml`).
- Python (from `requirements.txt`): `Pillow`, `numpy<2`. The GUI also needs `tkinter`.
- `lasr_vision_interfaces`, `lasr_vision_open_vocabulary`, `tf2_ros`, `control_msgs`.

## Known issues

- The approach step does not move the arm towards the object; only the Y alignment and
  torso retreat move the arm after the pregrasp.
- `pregrasp_motion`, `grasp_z` and `retreat_z` have no effect.
