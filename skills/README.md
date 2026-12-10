# skills

Reusable [YASMIN](https://github.com/uleroboticsgroup/yasmin) states and small state machines
for the LASR TIAGo stack. Tasks (`GPSR`, `HRI`, `restaurant`, `pick_and_place`, ...) build their
behaviour by chaining these skills together.

The Python package is `lasr_skills` (source in `src/lasr_skills`). Every skill listed below can be
imported directly:

```python
from lasr_skills import Say, GoToLocation, Detect3D
```

A small state machine chaining three skills:

```python
import yasmin
from lasr_skills import Say, PlayMotion, SafeGoToLocation

sm = yasmin.StateMachine(outcomes=["succeeded", "failed"])
sm.add_state(
    "SAY_HELLO",
    Say(text="Hello"),
    transitions={"succeeded": "LOOK", "aborted": "failed", "canceled": "failed"},
)
sm.add_state(
    "LOOK",
    PlayMotion("look_left"),
    transitions={"succeeded": "GO", "aborted": "failed", "canceled": "failed"},
)
sm.add_state(
    "GO",
    SafeGoToLocation(location_param="start_pose"),
    transitions={"succeeded": "succeeded", "failed": "failed"},
)
outcome = sm()
```

## Overview

| Skill | Type | Outcomes | What it does |
|---|---|---|---|
| [`Say`](#say) | ActionState | `succeeded`, `aborted`, `canceled` | Speak a sentence with TIAGo's TTS. |
| [`Listen`](#listen) | ActionState | `succeeded`, `aborted`, `canceled` | Transcribe one spoken phrase with Whisper. |
| [`AskAndListen`](#askandlisten) | StateMachine | `succeeded`, `failed` | Say a question, then listen (with two retries). |
| [`Wait`](#wait) | State | `succeeded`, `failed` | Sleep for a fixed number of seconds. |
| [`PlayMotion`](#playmotion) | ActionState | `succeeded`, `aborted`, `canceled` (+ `timeout`) | Play a predefined `play_motion2` motion. |
| [`LookToPoint`](#looktopoint) | ActionState | `succeeded`, `aborted`, `canceled`, `timeout` | Point the head at a 3D point. |
| [`GoToLocation`](#gotolocation) | State | `succeeded`, `failed` | Navigate to a pose with Nav2. |
| [`SafeGoToLocation`](#safegotolocation) | StateMachine | `succeeded`, `failed` | `pre_navigation` motion → navigate → `post_navigation` motion. |
| [`ContinuousGoToLocation`](#continuousgotolocation) | State | `succeeded`, `canceled`, `aborted` | Keep re-sending a moving Nav2 goal (for use in a Concurrence). |
| [`Rotate`](#rotate) | StateMachine | `succeeded`, `failed` | Turn on the spot by an angle or to face a point. |
| [`DetectDoorOpening`](#detectdooropening) | State | `door_opened`, `failed` | Wait for the door in front to open (laser scan). |
| [`StartDoorSM`](#startdoorsm) | StateMachine | `succeeded`, `failed` | Wait for the door to open, then go to the start pose. |
| [`DetectDoorbell`](#detectdoorbell) | State | `succeeded`, `failed` | Listen for a doorbell with YAMNet. |
| [`Detect3D`](#detect3d) | ServiceState | `succeeded`, `failed`, `aborted` | YOLO 3D object detection on the head camera. |
| [`Detect3DInArea`](#detect3dinarea) | StateMachine | `succeeded`, `failed` | `Detect3D`, then keep only detections inside a polygon. |
| [`DetectAllInPolygon`](#detectallinpolygon) | StateMachine | `succeeded`, `failed` | Sweep the head over a polygon and collect every object seen. |
| [`DetectObjectsOpenVocab`](#detectobjectsopenvocab) | State | `succeeded`, `failed` | Find objects described in free text (Grounding DINO), with 3D points. |
| [`DetectGesture`](#detectgesture) | ServiceState | `succeeded`, `failed`, `aborted` | Find people making a gesture (waving, pointing, ...) in 3D. |
| [`WaitForPersonInArea`](#waitforpersoninarea) | StateMachine | `succeeded`, `failed` | Loop until a person is detected inside a polygon. |
| [`DescribePeople`](#describepeople) | StateMachine | `succeeded`, `failed` | Describe a person's appearance with the VLM. |
| [`StartEyeTracker` / `StopEyeTracker`](#starteyetracker-and-stopeyetracker) | ActionState / CbState | see below | Start/stop looking at a person's eyes. |
| [`ReceiveObject`](#receiveobject) | StateMachine | `succeeded`, `failed` | Ask a person to place an object in the gripper. |
| [`HandoverObject`](#handoverobject) | StateMachine | `succeeded`, `failed` | Hand an object held in the gripper to a person. |
| [`FollowPerson`](#followperson) | StateMachine | `succeeded`, `failed` | Follow a person until they confirm arrival. |

Two vision helpers live in `lasr_skills.vision`: [`GetImage`](#getimage) and
[`CropImage3D`](#cropimage3d).

`ActionState`/`ServiceState` skills come from `yasmin_ros` and therefore also have YASMIN's
standard outcomes (`aborted`, `canceled`, and `timeout` when a timeout is configured), so map
those in your `transitions` too.

## Running

The package is built with `colcon` and uses `ament_virtualenv`; its extra Python
dependencies are in `requirements.txt` (`shapely`, `numpy<2`, `opencv-python`,
`tensorflow==2.16.2`, `kagglehub`).

Most skills need the matching ROS servers to be running (TTS, Nav2, `play_motion2`,
the YOLO service, ...). The dependencies are listed under each skill.

### Executables

Several skill modules have a small `main()` so they can be tried on their own:

| Command | Runs |
|---|---|
| `ros2 run skills say` | `Say("hello")` |
| `ros2 run skills ask_and_listen` | `AskAndListen` with a fixed question |
| `ros2 run skills play_motion` | `PlayMotion("look_down_right")` |
| `ros2 run skills look` | `LookToPoint` at a fixed point in `base_link` |
| `ros2 run skills go_to_location` | `GoToLocation(location_param="start_pose")` (pass the pose with `--ros-args --params-file <file>.yaml`) |
| `ros2 run skills rotate` | `Rotate(angle=180)` |
| `ros2 run skills detect_3d` | `Detect3D(target_frame="odom")` |
| `ros2 run skills detect_objects_open_vocab` | `DetectObjectsOpenVocab` once (`--config <file>`, `--vlm`, `--frame <frame>`) |
| `ros2 run skills detect_all_in_polygon` | `DetectAllInPolygon` test node |
| `ros2 run skills crop_image_3d` | `CropImage3D` test |
| `ros2 run skills receive_object` | `ReceiveObject(object_name="bag", can_hold=True)` |
| `ros2 run skills handover_object` | `HandoverObject(object_name="bag", can_hold=True)` |
| `ros2 run skills follow_person` | `FollowPerson` with the YASMIN viewer |
| `ros2 run skills detect_doorbell` | `DetectDoorbell` (needs `ros2 run microphone mic`) |
| `ros2 run skills safety` | The safety-inspection task state machine (use `safety.launch.py`) |

### Launch files

| Launch file | Description |
|---|---|
| `load_motions.launch.py` | Loads `config/motions.yaml` into `/play_motion2_mgr` and cycles its lifecycle (deactivate → cleanup → configure → activate) so the new motions become available. |
| `follow_person.launch.py` | Starts everything `FollowPerson` needs: the motions above, the YOLO service, `lasr_person_following`, the microphone and Whisper servers, and (after 10 s) the `follow_person` executable. Declares a `sim` argument (default `False`) that is passed to the YOLO launch file but has no effect there. |
| `safety.launch.py` | Runs the `safety` executable with `config/safety.yaml`. |

### Config files

- `config/motions.yaml`: extra `play_motion2` motions: `reach_arm_vertical_gripper`,
  `reach_arm_horizontal_gripper`, `cml_arm_away`, `open_gripper`, `pre_navigation`,
  `post_navigation`, `look_left`, `look_down_left`, `look_right`, `look_down_right`,
  `look_centre`, `look_down_centre`, `raise_torso`, `pointing_to_the_right`,
  `pointing_to_the_left`, `raising_right_arm`, `raising_left_arm`, `close_gripper_pringle`
  (gripper closed to 0.03, used by `ReceiveObject`), and the shelf-viewing poses `u1l`, `u1m`,
  `u1r`, `ml`, `mm`, `mr`. Load them with `load_motions.launch.py`.
- `config/safety.yaml`: `start_point` and `end_point` poses for the safety task.
- `config/open_vocab_objects.yaml`: default `prompts` / `names` lists for `DetectObjectsOpenVocab`.

### Poses and polygons from parameters

Skills that take a `location_param` or `polygon_param` read them from the parameters of
the node used for YASMIN logging (`yasmin_ros.logger_node`). That node must be created with
`automatically_declare_parameters_from_overrides=True` and started with a params file, for
example:

```yaml
my_task:
  ros__parameters:
    start_pose:
      position: {x: 1.0, y: 2.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    wait_area:
      top_left: [0.0, 1.0]
      top_right: [1.0, 1.0]
      bottom_left: [0.0, 0.0]
      bottom_right: [1.0, 0.0]
```

## Speech

### Say

`Say(text=None, format_str=None)`: speaks through the `/tts_engine/tts` action
(`tts_msgs/action/TTS`, locale `en_GB`).

The text comes from, in order of priority:

1. `text`, the fixed sentence;
2. `format_str` formatted with the `placeholders` blackboard key (a single value or a
   list/tuple of values);
3. the `text` blackboard key.

**Blackboard in:** `placeholders`, `text` (only used as described above).

If `tts_msgs` is not installed, `Say` falls back to a plain state that only logs the text and
always returns `succeeded`, so state machines can still run in simulation.

```python
sm.add_state("GREET", Say(text="Hello, I am TIAGo."),
             transitions={"succeeded": "NEXT", "aborted": "failed", "canceled": "failed"})

sm.add_state("GREET_GUEST", Say(format_str="Nice to meet you, {}."),
             transitions={...}, remappings={"placeholders": "guest_name"})
```

### Listen

`Listen()`: sends an empty goal to the `transcribe_speech` action
(`lasr_speech_recognition_interfaces/action/TranscribeSpeech`) and stores the result.

**Blackboard out:** `sequence`, the transcribed text (empty string if nothing was heard).

**Requires:** `lasr_speech_recognition_whisper`'s transcription server and the `microphone` node.

### AskAndListen

`AskAndListen(tts_phrase=None, tts_phrase_format_str=None)`: says a question with `Say`, then
runs `Listen`. If nothing usable is heard, it says *"Sorry, I didn't catch that, could you
please repeat?"*, then *"Sorry, I still couldn't hear you, could you please repeat more
loudly?"*, so the person gets three attempts in total.

The question is either `tts_phrase`, `tts_phrase_format_str` formatted with the
`tts_phrase_placeholders` blackboard key, or (if neither is given) the `tts_phrase` blackboard key.

**Blackboard in:** `tts_phrase_placeholders` or `tts_phrase` (see above).
**Blackboard out:** `transcribed_speech`.
**Outcomes:** `succeeded` (non-empty speech heard), `failed` (all attempts empty, or TTS/ASR failed).

### DetectDoorbell

`lasr_skills.DetectDoorbell` listens for a doorbell (or similar ringing/beeping sound) using
Google's [YAMNet](https://www.kaggle.com/models/google/yamnet) audio classifier.

**Outcomes:** `succeeded` (a matching sound was heard), `failed` (timeout, cancelled, or the
microphone service is unavailable)

**Blackboard:** none read or written

**Requires:** the `microphone` node to be running (`/microphone/record` service).

```python
from lasr_skills import DetectDoorbell

sm.add_state(
    "WAIT_FOR_DOORBELL",
    DetectDoorbell(),
    transitions={"succeeded": "ASK_OPEN_DOOR", "failed": "SAY_MISSED_DOORBELL"},
)
```

Run it on its own (with `ros2 run microphone mic` running):

```bash
ros2 run skills detect_doorbell
```

| Argument           | Default         | Description                                                        |
|--------------------|-----------------|--------------------------------------------------------------------|
| `score_threshold`  | `0.20`          | Minimum mean YAMNet score for the top class to count as a detection. |
| `included_classes` | doorbell-like classes (`Doorbell`, `Bell`, `Buzzer`, `Chime`, `Beep, bleep`, `Alarm clock`, `Music`, ...) | YAMNet class names accepted as a doorbell. |

How it works:

1. On construction the YAMNet model is loaded from `~/.cache/kagglehub/models/google/yamnet/tensorFlow2/yamnet/1`,
   downloading it with `kagglehub` the first time. This takes a few seconds, so construct the state
   before the robot needs it (e.g. when building the state machine).
2. On execute it repeatedly requests 0.5 s of audio from `/microphone/record` (`fixed` mode) and keeps a
   rolling buffer of the latest 15600 samples (~0.975 s at 16 kHz, YAMNet's input window).
3. Each time the buffer is full, YAMNet runs on it. If the highest-scoring class is in
   `included_classes` and its score exceeds `score_threshold`, the state returns `succeeded`.
4. If nothing is detected within 15 s (`WAIT_FOR_DOORBELL_TIMEOUT`), it returns `failed`.

The included classes are deliberately broad (they even include `Music`) because real doorbells
are often classified as other ringing/electronic sounds. If you get false positives (e.g. from
music or speech), raise `score_threshold` or narrow `included_classes`.

Python dependencies: `tensorflow==2.16.2`, `kagglehub` (see `requirements.txt`).
TensorFlow is imported only when the state is constructed, so importing `lasr_skills` stays fast.

## Motion

### Wait

`Wait(wait_time)`: sleeps for `wait_time` seconds and returns `succeeded`.

### PlayMotion

`PlayMotion(motion_name, timeout=None)`: sends a goal to the `/play_motion2` action
(`play_motion2_msgs/action/PlayMotion2`, with planning enabled).

- If `motion_name` is `None`, the motion name is read from the `motion_name` blackboard key.
- If `timeout` (seconds) is set, the state returns `timeout` instead of waiting forever, which is
  useful when `play_motion2` drops a goal response.

Motions must be known to `play_motion2`. This package's own motions are loaded with
`load_motions.launch.py`; others (`home`, `open`, `close`, `head_tour`, ...) come from the
robot's PAL configuration.

### LookToPoint

`LookToPoint(pointstamped=None)`: points `head_2_link`'s x-axis at a
`geometry_msgs/PointStamped` through `/head_controller/point_head_action`
(`control_msgs/action/PointHead`). If `pointstamped` is not given it is read from the
`pointstamped` blackboard key. Uses a 5 s response timeout with no retries.

### StartEyeTracker and StopEyeTracker

Used together in a `yasmin.Concurrence` or across states to keep the robot looking at a person.

- `StartEyeTracker()` sends the `person_point` blackboard key
  (`geometry_msgs/Point`) to `/lasr_vision_eye_tracker/track_eyes`
  (`lasr_vision_interfaces/action/EyeTracker`), and sets `cancel_eye_tracker` to `False`.
  While the action is running, it cancels itself once `cancel_eye_tracker` becomes `True`.
- `StopEyeTracker()` sets `cancel_eye_tracker = True` and returns `succeeded`.

**Requires:** the `lasr_vision_eye_tracker` action server.

## Navigation

### GoToLocation

`GoToLocation(location=None, location_param=None)`: navigates to a pose in the `map` frame
with `nav2_simple_commander`'s `BasicNavigator` and blocks until Nav2 finishes.

The goal is taken from, in order: `location` (`geometry_msgs/Pose`), the parameter group
named by `location_param` (`<name>.position.{x,y,z}`, `<name>.orientation.{x,y,z,w}`, see
[Poses and polygons from parameters](#poses-and-polygons-from-parameters)), or the `location`
blackboard key.

**Outcomes:** `succeeded` if Nav2 reports success, otherwise `failed`.

### SafeGoToLocation

`SafeGoToLocation(location_pose=None, location_param=None)`: plays `pre_navigation`
(torso down, head centred), runs `GoToLocation(location_param=...)` (retrying until it
succeeds), then plays `post_navigation` (torso up). Motion failures are ignored.

> Only `location_param` is used. `location_pose` is accepted but not passed on, and
> `location_param` must be set.

### ContinuousGoToLocation

`ContinuousGoToLocation()`: for following a goal that changes over time, run concurrently
with whatever updates the goal. It reads the `location` blackboard key (a `Pose` in `map`)
every 0.1 s and re-sends it to Nav2 whenever it has moved more than 0.15 m.

- Setting `stop_robot_requested = True` cancels the current Nav2 goal until it is set back to `False`.
- Setting `cancel_nav = True` stops the robot and ends the state.

**Blackboard in:** `location`, `cancel_nav`, `stop_robot_requested` (missing keys default to `None`/`False`).
**Blackboard out:** `stop_robot_requested`.
**Outcomes:** `canceled` when cancelled, otherwise `succeeded` when ROS shuts down.

### Rotate

`Rotate(angle=None, target_point=None, mode=None)`: turns the robot in place using the
current `/amcl_pose`, then sends the new pose to `GoToLocation`.

- `angle` (degrees, relative to the current heading) or `target_point`
  (`geometry_msgs/Point` in `map`) can be passed in or read from the `angle` /
  `target_point` blackboard keys (`target_point` may also be a `PointStamped`).
- `mode` selects `"angle"` or `"point"` when both are given; otherwise the angle wins.

### DetectDoorOpening

`DetectDoorOpening(lasr_scan_topic="/scan", opened_delta=0.5, timeout=15.0)`: records the
mean distance of a first laser scan, then waits until the mean distance grows by more than
`opened_delta` metres. Returns `door_opened`, or `failed` if no scan arrives within 5 s or
the door doesn't open within `timeout` seconds.

### StartDoorSM

`StartDoorSM(location=None, location_param="start_pose")`: the usual start of a RoboCup task:
`DetectDoorOpening`, then `SafeGoToLocation(location_param=...)`.

## Vision

Most vision skills use the head camera (`/head_front_camera/rgb/image_raw`,
`/head_front_camera/depth/image_raw`, `/head_front_camera/depth/camera_info`) by default and call
the services of `lasr_vision_yolo`, so `ros2 launch lasr_vision_yolo service_launch.xml` must be running (`DetectObjectsOpenVocab` and `DetectGesture` use other services, listed below).

### GetImage

`lasr_skills.vision.GetImage()`: stores the latest image from
`head_front_camera/rgb/image_raw` in the `img_msg` blackboard key. (The `topic` argument is
currently ignored.)

### Detect3D

`Detect3D(image_topic, depth_image_topic, depth_camera_info_topic, model="yolo11n-seg.pt",
filter=None, confidence=0.5, target_frame="map")`: waits up to 30 s for a synchronised
RGB/depth pair and calls `/yolo/detect3d` (`lasr_vision_interfaces/srv/YoloDetection3D`).

**Blackboard out:**
- `detections_3d`: the whole `YoloDetection3D` **response**; the list is in `.detected_objects`.
- `image_raw`: the RGB image the detection ran on.

### Detect3DInArea

`Detect3DInArea(area_polygon=None, ..., z_min=None, z_max=None)`: runs `Detect3D` (same
keyword arguments), then keeps only detections whose (x, y) is inside a
`shapely.Polygon` and whose z is in `[z_min, z_max]`. The polygon is published on
`/skills/detect3d_in_area/debug` and each detection on `objects_points` for RViz.

**Blackboard in:** `polygon` (if `area_polygon` not given), `z_sweep_min` / `z_sweep_max`
(if neither z bound is given).
**Blackboard out:** `detections_3d`, here a **list** of `Detection3D` messages, and `image_raw`.

### DetectAllInPolygon

`DetectAllInPolygon(polygon, min_coverage=0.8, model="yolo11n-seg.pt", object_filter=None,
min_confidence=0.5, min_new_object_dist=0.1, use_lang_sam=False, prompt=None)`:
computes a set of head look-points that cover at least `min_coverage` of the polygon (using
the camera's field of view), looks at each one in turn, runs `Detect3DInArea`, and
de-duplicates objects of the same class closer than `min_new_object_dist` metres.

**Blackboard out:** `detected_objects`, a list of `Detection3D`.
**Debug topics:** `/sweep_points`, `projected_fov_polygon`, `/detect_all_in_polygon/debug`
(annotated images).

### WaitForPersonInArea

`WaitForPersonInArea(polygon=None, polygon_param=None)`: repeats
`Detect3DInArea(filter=["person"])` until at least one person is inside the polygon. The
polygon is either a `shapely.Polygon` or a parameter group with `top_left`, `top_right`,
`bottom_left`, `bottom_right` `[x, y]` corners.

**Blackboard out:** `detections_3d` (list of `Detection3D`).

### DescribePeople

`DescribePeople()`: grabs a camera image with `GetImage`, then calls `/vlm/describe_people`
(`lasr_vision_interfaces/srv/VlmDescribePeople`).

**Blackboard in:** `image_raw` (see the note below).
**Blackboard out:** `attributes`, a dict with `hair_color`, `hair_length`, `glasses`, `hat`,
`shirt_color`.

**Requires:** `lasr_vlm`'s service.

### CropImage3D

`lasr_skills.vision.CropImage3D(robot_pose_topic="/amcl_pose", filters=None,
crop_logic="nearest", crop_type="masked")`: crops the RGB image around the detection
nearest to (or farthest from) the robot for each class in `filters`, using the
segmentation mask (`"masked"`) or the bounding box (`"bbox"`).

**Blackboard in:** `detections_3d`, `image_raw` (e.g. from `Detect3D`).
**Blackboard out:** `cropped_images`, a dict of class name → image (or `None`).

### DetectObjectsOpenVocab

`DetectObjectsOpenVocab(prompts=None, names=None, config=None, box_threshold=0.35,
text_threshold=0.35, nms_iou=0.5, vlm=False, vlm_model="qwen2.5vl:3b",
vlm_host="http://localhost:11434", vlm_timeout=30.0, drop_rejected=True, require_point=False,
target_frame="map", image_topic=..., depth_image_topic=..., camera_info_topic="/head_front_camera/rgb/camera_info",
timeout=120.0)`: finds objects that YOLO's classes don't cover (crisps tubes, cereal boxes, ...)
with Grounding DINO through `/open_vocab/detect`, and gives each one a 3D point from the depth
image. It does not move the head, so look at the objects first.

What to look for is given as two lists of the same length:

- `prompts`: what Grounding DINO is told. Describe what the camera sees (colour + brand +
  shape: "green pringles crisps tube" works much better than "pringles").
- `names`: the label returned in `Detection3D.name` for each prompt (defaults to the prompts).

Or pass `config` with a YAML file holding both lists (a bare file name is looked up in this
package's installed `config/` folder; see `config/open_vocab_objects.yaml`).

```python
DetectObjectsOpenVocab(prompts=["red coca cola can", "white paper cup"], names=["coke can", "paper cup"])
DetectObjectsOpenVocab(config="open_vocab_objects.yaml", vlm=True)
```

With `vlm=True`, a local VLM (Ollama, `qwen2.5vl:3b`) checks each crop ("is this a <name>?")
and can relabel it from your list; rejected objects are dropped unless `drop_rejected=False`.
If Ollama does not answer, this step is skipped.

**Blackboard out:** same as `Detect3D`, so it can replace it: `detections_3d` (a
`YoloDetection3D` response; `.detected_objects` sorted with 3D points first, then by
confidence; `xywh` is top-left x, top-left y, width, height) and `image_raw`. Objects without a
depth reading keep the point `(0, 0, 0)` unless `require_point=True`.
**Outcomes:** `succeeded` (also when nothing is found, so check the list), `failed` (no camera
image or no answer from the detector).
**Debug topic:** `/detect_objects_open_vocab/image`.
**Requires:** `lasr_vision_open_vocabulary`'s `open_vocabulary_node`.

### DetectGesture

`DetectGesture(gesture, area_polygon=None, target_frame="map", timeout=5.0)`: calls
`/gesture/detect` (`lasr_vision_interfaces/srv/DetectGesture`) in 3D mode and, if
`area_polygon` (shapely) is given, keeps only people inside it. Gestures: `waving`,
`raising_left_arm`, `raising_right_arm`, `pointing_left`, `pointing_right`, `lying_down`,
`sitting`, `standing`.

**Blackboard out:** `gesture_locations`, a list of `geometry_msgs/PointStamped` (empty if
nobody was found). Returns `failed` if a polygon is given but the points are not in
`target_frame` (no depth).
**Requires:** `lasr_vision_gesture` and the YOLO service.

## Manipulation and interaction

### ReceiveObject

`ReceiveObject(object_name=None, vertical=True, can_hold=False)`: gets an object from a person.

- `can_hold=False`: asks the person to put the object in the gripper, opens it, waits, warns
  them, and closes it.
- `can_hold=True`: looks around (`head_tour`), reaches the arm out
  (`reach_arm_vertical_gripper` or `reach_arm_horizontal_gripper`, depending on `vertical`),
  opens the gripper, asks for the object, waits, closes the gripper, and moves the arm away
  (`cml_arm_away`).

If `object_name` is `None` it is read from the `object_name` blackboard key.

### HandoverObject

`HandoverObject(object_name=None, vertical=True, can_hold=False)`: the reverse of
`ReceiveObject`: reaches out, asks the person to take the object, opens the gripper, waits,
then returns the arm to `home` and closes the gripper.

### FollowPerson

`FollowPerson(stationary_time=4.0, max_lost_attempts=3, max_ask_attempts=3,
max_wait_attempts=4, lost_wait=8.0)`: follows a person (the "host") until they stop and say
they have arrived.

The tracking and driving run in the `lasr_person_following` nodes (`/person_tracker` and
`/follow_manager`). This state machine only:

1. enables the tracker, plays `pre_navigation`, and waits for someone to stand in front
   (asking up to `max_wait_attempts` times);
2. locks onto them and starts following;
3. when the host has walked at least 1 m and stood still for `stationary_time` seconds,
   stops and asks *"Have we arrived?"*. "Yes" finishes; "no" starts a new leg;
4. if the host is lost, waits `lost_wait` seconds for them to reappear, then asks them to come
   back (up to `max_lost_attempts` times).

**Blackboard out:** `transcribed_speech` (the last answer).
**Outcomes:** `succeeded` (arrived, or no clear answer after `max_ask_attempts` tries) or
`failed` (no host found or lost too many times).

Start everything it needs with `ros2 launch skills follow_person.launch.py`.

## Known issues

These are documented as found in the code; they have not been changed.

- `DescribePeople`: `GetImage` writes `img_msg`, but the VLM step reads `image_raw`, so
  `image_raw` must already be on the blackboard (or be remapped).
- `GetImage` ignores its `topic` argument.
- `SafeGoToLocation` ignores `location_pose`.
- The `say` executable passes `transitions` to `Say(...)` instead of `add_state`, so
  `ros2 run skills say` fails.
- `Detect3D` returns the string `"failed"` from its request handler when no camera frames
  arrive, rather than an outcome.
- `DetectKeypoints3D` and `DetectWave` were removed from this package, but `setup.py` still
  defines the `detect_keypoints_3d` and `detect_wave` executables, and HRI's `PlaceBag` and
  restaurant's `Survey` still import them, so those fail to import.
