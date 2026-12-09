# lasr_helper_interfaces

Interface definitions for LASR helper utilities and task services. This package contains no code.

## Services

### `TransformPoint`

Transform a point into another TF frame.

| Request field | Type | Description |
|---|---|---|
| `input_point_stamped` | `geometry_msgs/PointStamped` | The point and the frame it is in. |
| `target_frame` | `string` | Frame to transform into. |

| Response field | Type | Description |
|---|---|---|
| `transformed_point_stamped` | `geometry_msgs/PointStamped` | The point in `target_frame`. |

No package in this repository currently serves or calls this service; code that needs a
transform uses `tf2_ros` and `tf2_geometry_msgs.do_transform_point` directly.

### `GPSRQuery`

Run one GPSR command. Served by the `GPSR` package's `service` executable on `/gpsr/single_query`.

| Request field | Type | Description |
|---|---|---|
| `command` | `std_msgs/String` | The command to plan. If empty, the robot asks for it and listens on the microphone. |
| `dispatch_plan` | `bool` | `true`: plan and execute the skills. `false`: plan only (the robot does not move). |

| Response field | Type | Description |
|---|---|---|
| `success` | `bool` | Whether the run succeeded. |
| `message` | `string` | Outcome message. |

```bash
ros2 service call /gpsr/single_query lasr_helper_interfaces/srv/GPSRQuery \
  "{command: {data: 'go to the kitchen'}, dispatch_plan: false}"
```
