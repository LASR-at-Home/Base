# cv2_img

Small Python helpers for converting between ROS 2 `sensor_msgs/Image` messages, OpenCV
images (numpy arrays) and Pillow images, without needing `cv_bridge`.

Maintainer: Paul Makles (<me@insrt.uk>)

## Usage

```python
import cv2_img

frame = cv2_img.msg_to_cv2_img(image_msg)      # sensor_msgs/Image -> BGR numpy array
pil = cv2_img.msg_to_pillow_img(image_msg)     # sensor_msgs/Image -> RGB PIL.Image
msg = cv2_img.cv2_img_to_msg(frame)            # BGR numpy array -> sensor_msgs/Image (bgr8)
```

Add `<depend>cv2_img</depend>` to your `package.xml`.

## Functions

| Function | Description |
|---|---|
| `cv2_img_to_msg(img, stamp=None)` | Wraps a 3-channel BGR numpy array in a `bgr8` `sensor_msgs/Image`. The header stamp is set to `stamp`, or the current time if `None`. The `frame_id` is left empty. |
| `msg_to_pillow_img(msg)` | Converts an image message to an RGB Pillow image. Supported encodings: `rgb8`, `bgr8`, `8UC3`, `yuv422_yuy2`; anything else raises an exception. |
| `msg_to_cv2_img(msg)` | Same as above, returned as a BGR numpy array for OpenCV. |
| `extract_mask_region(frame, mask, expand_x=0.5, expand_y=0.5)` | Crops `frame` to the bounding box of the largest contour in a binary `mask`, enlarged by `expand_x` / `expand_y` (fractions of width/height) and clipped to the image. Returns `None` if the mask is empty. |

## Package notes

This is an `ament_cmake` package that installs the Python module from `src/cv2_img` with
`ament_python_install_package`. It has no nodes or launch files.

Used by: the `DetectAllInPolygon` skill (`skills`).

## Dependencies

`numpy`, `opencv-python` (`cv2`), `Pillow`, `rclpy`, `sensor_msgs`.
