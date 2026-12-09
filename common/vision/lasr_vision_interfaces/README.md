# lasr_vision_interfaces

Message, service and action definitions for the LASR vision packages. This package
contains no code; the full field definitions appear in the generated interface pages
(rosdoc2) and in the `msg/`, `srv/` and `action/` folders.

## Messages

| Message | Description |
|---|---|
| `Detection` | One 2D detection: class `name`, `confidence`, bounding box `xywh` and, for segmentation models, the mask polygon `xyseg` (flattened x, y pixel pairs; empty otherwise). `xywh` is centre x, centre y, width, height in pixels from `/yolo/detect` and `open_vocab/detect`, but top-left x, top-left y, width, height from `/yolo/detect3d` and the `DetectObjectsOpenVocab` skill. |
| `Detection3D` | A `Detection` plus `point`, its 3D position (`geometry_msgs/Point`) in the frame requested by the caller. |
| `Detection3DArray` | A list of `Detection3D`. Published by `lasr_vision_open_vocabulary`'s visualizer on `/object_centroids`, and used by `lasr_manipulation_actions`. |
| `Keypoint` | One named 2D pose keypoint (`keypoint_name`, pixel `x`, `y`). |
| `KeypointList` | The keypoints of one person. |
| `Keypoint3D` | One named pose keypoint as a 3D `point`. |
| `Keypoint3DList` | The 3D keypoints of one person. |

Keypoint names follow the COCO order used by `lasr_vision_yolo`: `nose`, `left_eye`,
`right_eye`, `left_ear`, `right_ear`, `left_shoulder`, `right_shoulder`, `left_elbow`,
`right_elbow`, `left_wrist`, `right_wrist`, `left_hip`, `right_hip`, `left_knee`,
`right_knee`, `left_ankle`, `right_ankle`.

## Services

| Service type | Served on | By | Description |
|---|---|---|---|
| `YoloDetection` | `/yolo/detect` | `lasr_vision_yolo` | 2D object detection/segmentation with a chosen YOLO `model`, `confidence`, `nms` and class `filter`. Returns `Detection[] detected_objects`. |
| `YoloDetection3D` | `/yolo/detect3d` | `lasr_vision_yolo` | As above, plus `depth_image`, `depth_camera_info` and `target_frame`; returns `Detection3D[] detected_objects`. The `pcl` field is not used. |
| `YoloPoseDetection` | `/yolo/detect_pose` | `lasr_vision_yolo` | 2D pose estimation; returns `KeypointList[] detections`, one per person. |
| `YoloPoseDetection3D` | `/yolo/detect3d_pose` | `lasr_vision_yolo` | 3D pose estimation in `target_frame`; returns `Keypoint3DList[] detections`. |
| `OpenVocabDetect` | `open_vocab/detect` | `lasr_vision_open_vocabulary` | Detect objects matching free-text `queries`, with `box_threshold` and `text_threshold`. |
| `OpenVocabDetectAndSegment` | `open_vocab/detect_and_segment` | `lasr_vision_open_vocabulary` | As above, plus one `mono8` mask image per detection and their `ids`. |
| `AddFace` | `/lasr_vision_reid/add_face` | `lasr_vision_reid` | Store the face in `image_raw` under `name`; returns `success`. |
| `Recognise3D` | `/lasr_vision_reid/recognise` | `lasr_vision_reid` | Recognise known faces (similarity ≥ `threshold`) and return them as `Detection3D[] detections` in `target_frame`. |
| `DetectGesture` | `/gesture/detect` | `lasr_vision_gesture` | Look for people making `gesture` (e.g. `waving`, `raising_left_arm`, `pointing_right`) for up to `timeout` s; returns one `geometry_msgs/PointStamped` per person in `locations`, in `target_frame` when `use_3d` is true, otherwise in pixels with `frame_id` `image`. |
| `VlmDescribePeople` | `/vlm/describe_people` | `lasr_vlm` | Describe the person in `image_raw`: `hair_color`, `hair_length`, `glasses`, `hat`, `shirt_color`. |

## Actions

| Action type | Served on | By | Description |
|---|---|---|---|
| `EyeTracker` | `/lasr_vision_eye_tracker/track_eyes` | `lasr_vision_eye_tracker` | Goal `person_point` (`map` frame); feedback `running`; result `person_lost`. Runs until cancelled. |

## Usage

```python
from lasr_vision_interfaces.msg import Detection3D
from lasr_vision_interfaces.srv import YoloDetection3D
from lasr_vision_interfaces.action import EyeTracker
```

Add `<depend>lasr_vision_interfaces</depend>` to the `package.xml` of any package that uses them.
