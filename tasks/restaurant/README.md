# restaurant

The RoboCup@Home **Restaurant** task: the robot watches the dining area for a customer
waving at it, goes to their table, takes an order and serves it.

> **Status: early skeleton.** The state machine sketches the task flow, but ordering and
> serving are placeholders (the robot only speaks) and it does not run as-is; see
> [Known issues](#known-issues).

## Running

```bash
ros2 launch restaurant restaurant.launch.py
ros2 topic pub --once /restaurant/start std_msgs/msg/Empty "{}"
```

`restaurant.launch.py` loads the extra `play_motion2` motions (`skills`
`load_motions.launch.py`), the YOLO service and a `lasr_vision_bodypix` launch file, then runs
the `sm` executable as the node `restaurant` with `config/lab.yaml`.

## Task flow

```
WAIT_START     wait for /restaurant/start
SAY_START      "Start of the restaurant task."
FACE_TABLES    look_centre
SURVEY         look left / centre / right, running DetectWave at each
               → no one waving: back to FACE_TABLES
GO_TO_TABLE    GoToLocation (goal from the `location` blackboard key)
TAKE_ORDER     "Hello. What would you like to order?"
GO_TO_BAR      "Going to the bar."
SERVE          "Here's your order" → back to FACE_TABLES
```

## States (`restaurant/states/`)

### `Survey(node)`

Turns the head left, centre and right (`look_left`, `look_centre`, `look_right` motions)
and runs the `DetectWave` skill at each position (that skill no longer exists, see Known issues). Outcomes: `customer_found`,
`customer_not_found`. The waving person's position is left in `wave_position`.

Run on its own: `ros2 run restaurant survey`.

### `DetectWavingPersonRGB`

A more detailed waving detector (not used by the main state machine yet). It calls
`/yolo/detect3d_pose` on synchronised RGB/depth images from the head camera, treats a person
as waving if a wrist is above the shoulder, and returns the closest one. It also uses `/scan`
for fallback distance estimates and `/amcl_pose` for the robot position.

| Argument | Default |
|---|---|
| `image_topic` | `/head_front_camera/rgb/image_raw` |
| `depth_image_topic` | `/head_front_camera/depth/image_raw` |
| `depth_camera_info_topic` | `/head_front_camera/depth/camera_info` |
| `model` | `yolo11n-pose.pt` |
| `confidence` | `0.5` |
| `target_frame` | `map` |
| `slop` | `0.5` (s, RGB/depth synchronisation) |

**Outcomes:** `waving`, `not_waving`, `failed`.
**Blackboard out:** `wave_detected` (bool), `wave_position` (`PointStamped`),
`detection_confidence` (float).
**Debug topic:** `/restaurant/waving_person_markers`.

Run on its own: `ros2 run restaurant detect_waving_person_rgb`.

## Configuration (`config/lab.yaml`)

| Parameter | Description |
|---|---|
| `kitchen_bar_pose` | Pose of the kitchen bar (`position` / `orientation`). Not used by the state machine yet. |

## Known issues

- `Survey` imports the `DetectWave` skill, which was removed from `skills` in #478, so the state
  machine fails to import. The `DetectGesture` skill (`gesture="waving"`) is the replacement.
- `main()` passes `host_data={}` to `Restaurant`, which does not accept it.
- `WAIT_START` passes `topic=` to `yasmin_ros.MonitorState` (the argument is `topic_name`).
- `GO_TO_BAR` transitions to `SERVE`, but the state is registered as `SURVE`.
- `GO_TO_TABLE` reads a `location` (`Pose`) from the blackboard, but `DetectWave` writes
  `wave_position` (`PointStamped`).
- `restaurant.launch.py` includes `lasr_vision_bodypix`, which is not in this repository.
- The `detect_wave` executable points to `restaurant.states.detect_wave`, which does not exist.
- `config/lab.yaml` spells `position` as `posiiton`.
