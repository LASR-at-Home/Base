# lasr_vision_eye_tracker

An action server that keeps TIAGo's head pointed at a person's eyes, so the robot appears
to make eye contact while it talks to them.

## Quick start

```bash
ros2 launch lasr_vision_yolo service_launch.xml        # required
ros2 run lasr_vision_eye_tracker eye_tracker_action_server
```

From a state machine, use the `StartEyeTracker` / `StopEyeTracker` skills in the `skills`
package.

## Node: `eye_tracker_action_server`

### Action server

| Name | Type |
|---|---|
| `/lasr_vision_eye_tracker/track_eyes` | `lasr_vision_interfaces/action/EyeTracker` |

- **Goal** `person_point` (`geometry_msgs/Point`, `map` frame): roughly where the person is.
  The head first looks at this point.
- **Feedback** `running`: `true` while tracking. Published continuously.
- **Result** `person_lost`: currently always `false`.

The action runs until it is cancelled. On cancel the head returns to the centre.

### How it works

1. The head is pointed at `person_point`.
2. Synchronised RGB/depth images from the head camera are sent to `/yolo/detect3d_pose`
   (`yolo11n-pose.pt`, confidence 0.5, `map` frame).
3. For each detected person, the midpoint of the two eyes is computed (or one eye if only one
   is visible). The person whose eyes are closest to the robot, and within 1.5 m of it
   (horizontal distance), is chosen.
4. The head is pointed at that eye position (`/head_controller/point_head_action`,
   `head_2_link`). If no eyes are found, the head tilts up by 0.25 rad to look for a face;
   after two tilts it returns to the centre and starts again.

### Interfaces used

| Name | Type | Purpose |
|---|---|---|
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` (sub) | Robot position, for the distance check. |
| `/head_front_camera/rgb/image_raw` | `sensor_msgs/Image` (sub) | RGB image. |
| `/head_front_camera/depth/image_raw` | `sensor_msgs/Image` (sub) | Depth image. |
| `/head_front_camera/depth/camera_info` | `sensor_msgs/CameraInfo` (sub) | Depth intrinsics. |
| `/yolo/detect3d_pose` | `YoloPoseDetection3D` (client) | Keypoint detection. |
| `/head_controller/point_head_action` | `control_msgs/action/PointHead` (client) | Look at a point. |
| `/head_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` (client) | Tilt/centre the head. |
| `/head_controller/query_state` | `control_msgs/srv/QueryTrajectoryState` (client) | Current head joint positions. |

The node waits for the YOLO service and both head action servers at start-up, and the
action waits for an `/amcl_pose` message before it starts tracking, so localisation must be
running.

## Known issues

- `person_lost` in the result is never set.
