# lasr_vision_reid

Face re-identification: remember people's faces by name and recognise them later, with a
3D position for each recognised face. Uses [DeepFace](https://github.com/serengil/deepface)
with the `VGG-Face` model.

Known faces are kept **in memory** only; they are lost when the node restarts.

## Quick start

```bash
ros2 run lasr_vision_reid service

# register a person from the head camera (10 images)
ros2 run lasr_vision_reid add_face --ros-args -p name:=alice -p num_images:=10

# continuously recognise faces from the head camera
ros2 run lasr_vision_reid relay_3d
```

## Node: `lasr_vision_reid_service`

Executable: `service`

### Services

| Service | Type | Description |
|---|---|---|
| `/lasr_vision_reid/add_face` | `lasr_vision_interfaces/srv/AddFace` | Store a face embedding under a name. |
| `/lasr_vision_reid/recognise` | `lasr_vision_interfaces/srv/Recognise3D` | Detect faces and match them against stored names. |

**`add_face`**: `image_raw` should contain one face (only the first one found is used);
`name` must not be empty. Calling it several times with the same name adds more samples
for that person, which makes recognition more robust. Returns `success = false` if no
face is found or the name is empty.

**`recognise`**: for every face in `image_raw`, the embedding is compared (cosine
similarity) with every stored sample. The best match becomes `Detection3D.name`, or
`"unknown"` if its similarity is below `threshold`. The 3D `point` is the median of the
valid depth pixels inside the face box, back-projected with `depth_camera_info` (depth
assumed in millimetres) and transformed to `target_frame` (the depth frame if empty).
If the transform fails, an empty response is returned.

### Published topics

| Topic | Type | Content |
|---|---|---|
| `/lasr_vision_reid/recognise/detections` | `sensor_msgs/Image` | Image with recognised faces and names drawn. |
| `/lasr_vision_reid/recognise/points` | `visualization_msgs/Marker` | 3D positions of recognised faces. |
| `/lasr_vision_reid/recognise/debug` | `sensor_msgs/Image` | The face used by each `add_face` call. |

## Helper executables

### `add_face`

Collects `num_images` images from `/head_front_camera/rgb/image_raw` and sends each one to
`/lasr_vision_reid/add_face` until that many succeed, then exits.

| Parameter | Default | Description |
|---|---|---|
| `name` | `guest1` | Name to store the face under. |
| `num_images` | `10` | Number of successful samples to collect. |

### `relay_3d`

Subscribes to synchronised RGB and depth images from the camera and calls
`/lasr_vision_reid/recognise` on each pair (threshold 0.5, `map` frame), logging the result.

| Parameter | Default | Description |
|---|---|---|
| `camera` | `head_front_camera` | Camera namespace: uses `/<camera>/rgb/image_raw`, `/<camera>/depth/image_raw`, `/<camera>/depth/camera_info`. |

## Dependencies

Python (from `requirements.txt`, installed by `ament_virtualenv`): `deepface`,
`tensorflow[and-cuda]`, `numpy`, `scikit-learn`. The `VGG-Face` weights are downloaded by
DeepFace on first start.
