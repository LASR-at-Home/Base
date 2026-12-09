# simulation

Gazebo simulation of TIAGo in a house world, with an optional Nav2 setup on a pre-built map.
It wraps PAL's `tiago_gazebo` launch file, adding this package's world, models and map.

Maintainer: Michele Brienza (<brienza@diag.uniroma1.it>)

## Quick start

```bash
# Gazebo + TIAGo only
ros2 launch simulation sim.launch.py

# Gazebo + TIAGo + map + localisation + Nav2 + RViz (currently broken, see below)
ros2 launch simulation nav.launch.py
```

Both need PAL's TIAGo simulation packages (`tiago_gazebo` and its dependencies), which are
available in the LASR container.

## Launch files

### `sim.launch.py`

Starts `tiago_gazebo.launch.py` with `world_name:=house`, `is_public_sim:=True`,
`moveit:=True`, `tuck_arm:=True`, and PAL's navigation and RViz turned off. This package's
`models/` folder is added to `GAZEBO_MODEL_PATH`.

### `nav.launch.py`

> **Currently broken:** since #478 this file fails to load (`NameError`): it uses
> `RegisterEventHandler` and `OnProcessExit` without importing them, and its final
> `LaunchDescription` still lists `tiago` and `nav2_nodes`, which no longer exist. The
> description below is what the file is written to do.

Intended sequence:

1. Include `sim.launch.py` (Gazebo, TIAGo, MoveIt).
2. Wait until the robot's laser publishes on `/scan_raw` (i.e. TIAGo has spawned).
3. Then start `map_server` with `maps/map.yaml` and `amcl` (managed by
   `lifecycle_manager_localization`), the Nav2 stack (`controller_server`, `smoother_server`,
   `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`,
   `velocity_smoother`, managed by `lifecycle_manager_navigation`) and RViz with
   `config/mapping.rviz`.
4. Once AMCL is active, publish the initial pose on `/initialpose`: x = 9.151, y = -6.340,
   yaw = 2.204 rad.

| Argument | Default | Description |
|---|---|---|
| `nav_params` | `config/nav2_params_scan_raw.yaml` | Nav2 / AMCL parameter file. |

All nodes use simulated time. The map path is resolved by writing `/tmp/map_resolved.yaml`.

## Package contents

| Path | Description |
|---|---|
| `worlds/house.world` | The Gazebo world. Also installed under `pal_gazebo_worlds_private` so `tiago_gazebo` can find it by name. |
| `models/sitting/` | A seated-person model used in the world. |
| `maps/map.pgm`, `maps/map.yaml` | Occupancy map of the house (0.05 m/pixel). |
| `maps/locations.yaml` | Named poses in the map (`bedroom`, `kitchen`). |
| `maps/label_locations.py` | Click on the map to create named locations (see below). |
| `config/nav2_params_scan_raw.yaml` | Nav2 and AMCL parameters, using the `/scan_raw` laser topic. |
| `config/slam_params.yaml` | `slam_toolbox` parameters for building a new map. |
| `config/mapping.rviz` | RViz layout used by `nav.launch.py`. |
| `monitor.sh` | Navigation diagnostics: writes a report of running nodes, topics and Nav2 state (`--watch-bt` also records 20 s of `/behavior_tree_log`). |

## Making a new map

`slam_toolbox` may not be installed in every environment.

```bash
ros2 launch simulation sim.launch.py
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file <path to config/slam_params.yaml>
# drive the robot around, then save:
ros2 run nav2_map_server map_saver_cli -f <path/map>
```

## Labelling locations

```bash
python3 maps/label_locations.py [--output locations.yaml]
```

Click on the map, type a name in the text box and press Enter. Press `u` to undo, `s` or
`q` to save and quit. The output is a `locations:` dictionary of `position` / `orientation`
poses in the format used by `maps/locations.yaml`.

## Using the simulation with LASR packages

- The YOLO service's 3D projection reads depth as millimetres for `uint16` images and as
  metres for float images, so it works with the simulated camera without changes.
- Use `use_sim_time:=true` for your own nodes.
