# lasr_vision_yolo

ROS 2 services for YOLO object detection, instance segmentation and human pose
(keypoint) estimation, in 2D and in 3D using a depth image. Inference uses
[Ultralytics](https://docs.ultralytics.com/) (`ultralytics==8.3.113`).

Maintainer: Maayan Armony (<maayan.armony@gmail.com>)

## Quick start

```bash
ros2 launch lasr_vision_yolo service_launch.xml
```

This starts the `yolo_service` node, which advertises the four services below.
Models are downloaded by Ultralytics the first time they are used and cached in
memory, one per model name.

## Node: `yolo_service`

Executable: `yolo_service_node`

### Services

All service types are defined in `lasr_vision_interfaces`.

| Service | Type | Description |
|---|---|---|
| `/yolo/detect` | `YoloDetection` | 2D detection (and segmentation masks, if the model is a `-seg` model). |
| `/yolo/detect3d` | `YoloDetection3D` | Detection + segmentation, projected to 3D using the depth image and transformed to `target_frame`. |
| `/yolo/detect_pose` | `YoloPoseDetection` | 2D pose keypoints (17 COCO keypoints). |
| `/yolo/detect3d_pose` | `YoloPoseDetection3D` | 3D pose keypoints in `target_frame`. |

Request fields common to all services:

- `image_raw`: RGB image (converted to `bgr8`).
- `model`: Ultralytics model name or path, e.g. `yolo11n.pt`, `yolo11n-seg.pt`, `yolo11n-pose.pt`.
- `confidence`: minimum detection confidence.

Service-specific behaviour:

- **`filter`** (`detect`, `detect3d`): class names to keep, e.g. `["person", "cup"]`. Empty means
  all classes. If any name is not a class of the model, the filter is ignored.
- **`nms`** (`detect`, `detect3d`): present in the request but currently not used.
- **`target_frame`** (3D services): frame for the output points; defaults to `map` when empty.
  If the TF lookup from the depth frame fails, `detect3d` returns no detections and
  `detect3d_pose` returns points in the camera frame.
- **`depth_image` / `depth_camera_info`** (3D services): the depth image and the
  intrinsics used for the projection. The `pcl` field of `YoloDetection3D` is not used.

How the 3D position is computed:

Bounding boxes (`Detection.xywh`) differ between the services:

- `detect`: `[centre x, centre y, width, height]` in pixels (as the `Detection` message comment says).
- `detect3d`: `[top-left x, top-left y, width, height]` in pixels.

- `detect3d`: every pixel inside the segmentation mask is back-projected with the depth image,
  and the **median** 3D point is returned in `Detection3D.point`. A segmentation model
  (`*-seg.pt`) is required; detections without a mask get no 3D point. `uint16` depth
  images are treated as millimetres, float images as metres.
- `detect3d_pose`: each keypoint with confidence > 0 is back-projected from its pixel.
  Depth is assumed to be in millimetres, and keypoints closer than 0.1 m or further than
  20 m are dropped. The image is assumed to be 640×480.

Keypoint names (`Keypoint.keypoint_name`): `nose`, `left_eye`, `right_eye`, `left_ear`,
`right_ear`, `left_shoulder`, `right_shoulder`, `left_elbow`, `right_elbow`, `left_wrist`,
`right_wrist`, `left_hip`, `right_hip`, `left_knee`, `right_knee`, `left_ankle`, `right_ankle`.

### Published topics (for debugging)

Topic names contain the model name with `-` and `.` replaced by `_`
(e.g. `yolo11n-seg.pt` → `yolo11n_seg_pt`). Publishers are created on the first request.

| Topic | Type | Content |
|---|---|---|
| `/yolo/detect/<model>` | `sensor_msgs/Image` | Annotated image for every request. |
| `/yolo/detect3d/<model>` | `visualization_msgs/Marker` | One marker per 3D detection. |
| `/yolo/pose3d/<model>` | `visualization_msgs/MarkerArray` | 3D keypoints and skeleton lines. |

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `~device` | `cuda:0` if CUDA is available, else `cpu` | Torch device for inference. |
| `~preload` | `["yolo11n-seg.pt", "yolo11n.pt", "yolo11n-pose.pt"]` | Models loaded at start-up. |

The parameters are declared with a leading `~` in the node, while `service_launch.xml`
sets a parameter called `preload`.

## Example client

```python
import rclpy
from rclpy.node import Node
from lasr_vision_interfaces.srv import YoloDetection

rclpy.init()
node = Node("yolo_client")
client = node.create_client(YoloDetection, "/yolo/detect")
client.wait_for_service()

request = YoloDetection.Request()
request.image_raw = image_msg          # sensor_msgs/Image
request.model = "yolo11n.pt"
request.confidence = 0.5
request.filter = ["person"]

future = client.call_async(request)
rclpy.spin_until_future_complete(node, future)
for det in future.result().detected_objects:
    print(det.name, det.confidence, det.xywh)  # xywh = centre x, centre y, width, height (px)
```

The 3D services take full depth images and camera info, so they are easiest to call through
the `skills` states below rather than by hand.

## Calling from state machines (`skills`)

The `skills` package wraps the services as YASMIN states. They default to
`/head_front_camera/rgb/image_raw`, `/head_front_camera/depth/image_raw` and
`/head_front_camera/depth/camera_info`.

- `Detect3D`: calls `/yolo/detect3d`; writes the response to `detections_3d` (read
  `.detected_objects`) and the RGB frame to `image_raw`.
- `Detect3DInArea`: `Detect3D`, then keeps detections inside a shapely polygon and a z range;
  `detections_3d` is then a plain list of `Detection3D`.
- `DetectAllInPolygon`: moves the head over a polygon and collects every object seen.
- `DetectGesture` (through `lasr_vision_gesture`): uses `/yolo/detect_pose` and `/yolo/detect3d_pose`.

```python
from shapely.geometry import Polygon
from lasr_skills import Detect3D, Detect3DInArea

Detect3D(model="yolo11n-seg.pt", filter=["cup", "bottle"], confidence=0.5, target_frame="map")

Detect3DInArea(
    area_polygon=Polygon([(0, 0), (2, 0), (2, 2), (0, 2)]),
    z_min=0.3,
    z_max=1.2,
    filter=["cup"],
)
```

From the terminal, with the service running:

```bash
ros2 run skills detect_3d                 # one Detect3D call, logs each detection
ros2 run skills detect_all_in_polygon     # sweep a hard-coded polygon
ros2 run rqt_image_view rqt_image_view /yolo/detect3d/yolo11n_seg_pt
```

## Launch files

| Launch file | Arguments | Description |
|---|---|---|
| `service_launch.xml` | `preload` (default `['yolo11n-seg.pt']`) | Starts the `yolo_service` node. |
| `camera_launch.xml` | `model` (default `yolo11n-seg.pt`) | Starts the service and `rqt_image_view` on `/yolo/debug`. |
| `demo_launch.xml` | `model` (default `yolo11n.pt`) | Starts the service, `rqt_image_view`, and the `relay` test client on `/image_raw`. |

## Other executables

- `relay`: test client. `ros2 run lasr_vision_yolo relay <image_topic> <model>` subscribes to
  an image topic (default `/image_raw`, model `yolo11n.pt`) and calls `/yolo/detect` on each
  frame, logging the result.
- `yolo_node`: points at `src/lasr_vision_yolo/yolo.py`, a partly ported ROS 1 helper module.
  It is not used by the service and does not provide a working node.

## Dependencies

- ROS: `lasr_vision_interfaces`, `cv_bridge`, `tf2_ros`, `tf2_geometry_msgs`,
  `visualization_msgs`.
- Python (installed into the package's virtualenv by `ament_virtualenv` from
  `requirements.txt`): `ultralytics`, `torch`, `opencv`, `numpy`.

## Known issues

- `nms` and `YoloDetection3D.pcl` are ignored.
- `detect3d_pose` assumes a 640×480 image and a depth image in millimetres.
- `camera_launch.xml` and `demo_launch.xml` open `/yolo/debug`, which the service does not
  publish; the annotated images are on `/yolo/detect/<model>`.
- `camera_launch.xml` starts a second `yolo_service_node` instance with extra arguments.
- There is no `sim` launch argument: `HRI.launch.py` and `skills` `follow_person.launch.py` pass
  `sim` to `service_launch.xml`, but it is not declared there and has no effect. Depth units are
  handled automatically for `detect3d` (see above).
