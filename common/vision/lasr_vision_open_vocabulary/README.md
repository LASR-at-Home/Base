# lasr_vision_open_vocabulary

ROS 2 service wrapper for open-vocabulary object detection and segmentation: detect objects
described by free text (e.g. `"red cup"`, `"cereal box"`) rather than a fixed class list.

Supports **Grounding DINO** and **YOLO-World** for detection, and **EfficientViT-SAM** for
segmentation.

---

## Configuration

Edit `config/params.yaml` before launching:

| Parameter | Type | Default (node) | Description |
|---|---|---|---|
| `model` | string | `grounding_dino` | Detection model: `grounding_dino` or `yoloworld` |
| `model_device` | string | `cuda` (`cpu` in `params.yaml`) | Device: `cuda` or `cpu` |
| `grounding_dino_weights` | string | `''` | Local directory with Grounding DINO weights. Empty, or a folder that does not exist, uses `IDEA-Research/grounding-dino-base` from the Hugging Face cache (`~/.cache/huggingface`, downloaded once). |
| `yoloworld_weights` | string | `yolov8s-world.pt` | YOLO-World weights file (only if `model: yoloworld`) |
| `use_sam` | bool | `false` | Enable EfficientViT-SAM segmentation |
| `sam_encoder_path` | string | `''` | Path to SAM encoder ONNX model |
| `sam_decoder_path` | string | `''` | Path to SAM decoder ONNX model |

Grounding DINO on CPU can take up to a minute per image; set `model_device: 'cuda'` if a GPU
is available.

---

## Launch

```bash
colcon build --packages-select lasr_vision_open_vocabulary
source install/setup.bash
ros2 launch lasr_vision_open_vocabulary open_vocab.launch.py
```

`open_vocab.launch.py` starts two nodes:

| Node | Executable | Description |
|---|---|---|
| `lasr_vision_open_vocabulary` | `open_vocabulary_node` | The detection services, configured by `config/params.yaml`. |
| `detection_visualizer` | `detection_visualizer` | Optional client that turns detections into 3D markers (see below). |

---

## Services

### `open_vocab/detect`

Detect objects in an image given a list of text queries.

**Request**
```
sensor_msgs/Image image
string[]          queries
float32           box_threshold
float32           text_threshold
```

**Response**
```
lasr_vision_interfaces/Detection[] detections
```

Each `Detection` has:
- `name`: matched label
- `confidence`: detection score
- `xywh`: bounding box as `[cx, cy, w, h]` in pixels

---

### `open_vocab/detect_and_segment`

Same as `detect`, but also returns segmentation masks via EfficientViT-SAM.
Requires `use_sam: true` and valid ONNX model paths.

**Request**: same as `detect`

**Response**
```
lasr_vision_interfaces/Detection[] detections
sensor_msgs/Image[]                masks      # mono8, one per detection
int32[]                            ids
```

Both service types are defined in `lasr_vision_interfaces`.

---

## Detection visualizer

`detection_visualizer` waits for RGB, depth and camera info from the head camera and a
`map` transform, then runs a detection each time a query is published on `/detect`:

```bash
ros2 topic pub --once /detect std_msgs/msg/String "{data: 'cup, bottle'}"
```

Queries are comma-separated; an empty string uses a built-in default list (`can`,
`bottle`, ...). It calls `open_vocab/detect` with `box_threshold=0.3`,
`text_threshold=0.1`, estimates each object's 3D position from the depth image, and publishes:

| Topic | Type | Content |
|---|---|---|
| `/detection_markers` | `visualization_msgs/MarkerArray` | Markers in the `map` frame. |
| `/object_centroids` | `lasr_vision_interfaces/Detection3DArray` | Detections with 3D points in `map`. |

Subscribed: `/head_front_camera/rgb/image_raw`, `/head_front_camera/depth/image_raw`,
`/head_front_camera/rgb/camera_info`.

---

## Testing

Use the `test_detect.py` script. It saves the result image with bounding boxes drawn to `/tmp/open_vocab_result.jpg`.

### From an image file

```bash
python3 common/vision/lasr_vision_open_vocabulary/test_detect.py --image /path/to/image.jpg person cup table
```

### From Tiago camera topic (`/head_front_camera/rgb/image_raw`)

```bash
python3 common/vision/lasr_vision_open_vocabulary/test_detect.py person cup table
```

### With segmentation (requires `use_sam: true` in params)

```bash
# From image file:
python3 common/vision/lasr_vision_open_vocabulary/test_detect.py --image /path/to/image.jpg --segment person cup

# From Tiago camera:
python3 common/vision/lasr_vision_open_vocabulary/test_detect.py --segment person cup
```

### Options

| Argument | Description |
|---|---|
| `queries` (positional) | One or more text queries to detect |
| `--image` | Path to image file. If omitted, uses Tiago camera topic |
| `--output` | Output image path (default: `/tmp/open_vocab_result.jpg`) |
| `--segment` | Use `detect_and_segment` service and overlay masks on the result image |

---

## Dependencies

Python (from `requirements.txt`): `torch`, `torchvision`, `ultralytics`,
`transformers==4.45.2` (5.x renamed `box_threshold`), `pillow==10.4.0`, `opencv-python`,
`numpy<2`, `onnxruntime-gpu`.

Used by the `DetectObjectsOpenVocab` skill (`skills`), GPSR's object skills and
`lasr_manipulation_actions`.
