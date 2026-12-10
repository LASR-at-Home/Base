# simulation

Gazebo simulation of TIAGo (public simulation) in the RoboCup arena or the house world, with
MoveIt, object grasping and an optional Nav2 setup on a pre-built map.
It wraps PAL's `tiago_gazebo` launch file, adding this package's worlds, models, maps and a
grasping plugin.

Maintainer: Aldrich Fernandes

## Quick start

```bash
# Gazebo + TIAGo + MoveIt
ros2 launch simulation sim.launch.py

# the same plus map, localisation, Nav2 and RViz (use this if using YOLO)
ros2 launch simulation nav.launch.py
```

Both need PAL's TIAGo simulation packages (`tiago_gazebo` and its dependencies), which are
available in the LASR container.

| Argument | Launch files | Default | Description |
|---|---|---|---|
| `world` | both | `robocup` | World in `worlds/` and map in `maps/`, without extension: `robocup` or `house`. |
| `rviz` | both | `False` | Open RViz with MoveIt's MotionPlanning display (with `nav.launch.py`, next to its mapping RViz). |
| `gzclient` | both | `True` | `False` runs Gazebo without its GUI (passed on to PAL's launch files). |
| `nav_params` | `nav.launch.py` | `config/nav2_params_scan_raw.yaml` | Nav2 / AMCL parameter file. |

## Launch files

### `sim.launch.py`

Starts `tiago_gazebo.launch.py` with `world_name:=<world>`, `is_public_sim:=True`,
`tuck_arm:=True` and PAL's navigation turned off. This package's `models/` folder is added to
`GAZEBO_MODEL_PATH` and its plugin folder to `GAZEBO_PLUGIN_PATH`. Once TIAGo publishes
`/joint_states`, PAL's `move_group` is started with MoveIt Task Constructor's
`ExecuteTaskSolutionCapability` (see [Grasping](#grasping)).

### `nav.launch.py`

1. Include `sim.launch.py` with the selected world.
2. Wait until TIAGo is ready: PAL's `arm_tucker` has finished and the laser publishes on
   `/scan_raw`. Moving earlier makes the robot fall or flail its arm.
3. `robocup` only: teleport TIAGo to its start pose with `/gazebo/set_entity_state`
   (`tiago_gazebo` always spawns it at the world origin).
4. Start `map_server` with `maps/<world>.yaml` and `amcl` (managed by
   `lifecycle_manager_localization`), the Nav2 stack (`controller_server`, `smoother_server`,
   `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`,
   `velocity_smoother`, managed by `lifecycle_manager_navigation`) and RViz with
   `config/mapping.rviz`.
5. Once AMCL is active, publish the start pose on `/initialpose`.

| World | Start pose in the map (x, y, yaw) | Notes |
|---|---|---|
| `robocup` | 2.373, -0.973, -0.141 | The map is in the Gazebo world frame; TIAGo is teleported there. |
| `house` | 9.151, -6.340, 2.204 | TIAGo stays at the world origin, which is this pose in the map. `lasr_person_following`'s sim tests use this. |

All nodes use simulated time.

## Grasping

Gazebo can't hold objects in TIAGo's gripper by friction (the fingers are position
controlled and sink into objects), so both worlds load the `grasp_assist` world plugin
(`src/grasp_assist.cpp`). When both fingers touch an object for 20 ms, the object is attached
to the gripper; it is released when the fingers open again. Any non-static model up to
`<max_mass>` (2 kg) can be grasped, including models spawned at runtime; add
`<object>name</object>` entries to the plugin to restrict it to specific models. Its messages
go to `~/.gazebo/server-11345/default.log`.

Close the fingers to about 5 mm inside the object's surface rather than fully: they stop at
the object, and with a larger error the gripper controller (2 cm goal tolerance) may report
the motion as failed.

## Package contents

| Path | Description |
|---|---|
| `worlds/robocup.world`, `worlds/house.world` | The Gazebo worlds. Also installed under `pal_gazebo_worlds_private` so `tiago_gazebo` can find them by name. |
| `models/sitting/` | A seated-person model used in the house world. |
| `maps/robocup.*`, `maps/house.*` | Occupancy maps of each world (0.05 m/pixel). |
| `maps/locations.yaml` | Named poses in the map. |
| `maps/label_locations.py` | Click on the map to create named locations (see below). |
| `src/grasp_assist.cpp` | Gazebo world plugin that holds grasped objects in the gripper. |
| `config/nav2_params_scan_raw.yaml` | Nav2 and AMCL parameters, using the `/scan_raw` laser topic. |
| `config/slam_params.yaml` | `slam_toolbox` parameters for building a new map. |
| `config/mapping.rviz` | RViz layout used by `nav.launch.py`. |
| `monitor.sh` | Navigation diagnostics: writes a report of running nodes, topics and Nav2 state (`--watch-bt` also records 20 s of `/behavior_tree_log`). |

## Making a new map

`slam_toolbox` may not be installed in every environment.

```bash
ros2 launch simulation sim.launch.py world:=<world>
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file <path to config/slam_params.yaml>
# drive the robot around, then save:
ros2 run nav2_map_server map_saver_cli -f <path/to/maps/<world>>
```

## Labelling locations

```bash
python3 maps/label_locations.py [--map robocup] [--output locations.yaml]
```

Click on the map, type a name in the text box and press Enter. Press `u` to undo, `s` or
`q` to save and quit. The output is a `locations:` dictionary of `position` / `orientation`
poses in the format used by `maps/locations.yaml`.

## Using the simulation with LASR packages

- The YOLO service's 3D projection reads depth as millimetres for `uint16` images and as
  metres for float images, so it works with the simulated camera without changes.
- Use `use_sim_time:=true` for your own nodes.
