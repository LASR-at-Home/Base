# pick_and_place

The RoboCup@Home **Pick and Place** (storing groceries) task, ported from the ROS 1 SMACH
implementation to YASMIN. The robot finds the table, detects the objects on it, works out
which cabinet shelf each object belongs on, and **instructs a human operator** to move them
(it does not grasp them itself in this version).

> **Status: work in progress.** The port is not complete and the state machine does not run
> as-is; see [Known issues](#known-issues).

## Running

There is no launch file; run the node with the config file directly (the config is not
installed by `setup.py`, so use the path in the source tree):

```bash
ros2 run pick_and_place state_machine --ros-args \
  -r __node:=pick_and_place \
  --params-file <path to Base>/tasks/pick_and_place/config/config.yaml
```

Then start the task:

```bash
ros2 topic pub --once /pick_and_place/start std_msgs/msg/Empty "{}"
```

The task needs Nav2, the YOLO service (`lasr_vision_yolo`), TTS and `play_motion2`.

## Task flow

```
START                  wait for /pick_and_place/start, say start, wait for the door to open,
                       go to the table, ask the referee to open the cabinet doors
SCAN_SHELVES           for each shelf: set torso height, look at it, detect objects, and
                       classify the shelf's category
FIND_AND_GO_TO_TABLE   detect the table in a search polygon, compute reachable approach
                       poses (Nav2 ComputePathToPose) and go to the closest
DETECT_OBJECTS         look at the table and run DetectAllInPolygon on the table polygon
SELECT_OBJECT          pick the first object, say it, and publish an image of it on /referee_view
CLASSIFY_CATEGORY      object category: config → built-in map → LLM
CHOOSE_SHELF           shelf with the same category → most of that category → empty → least full
INSTRUCT_PICK          "I have selected the <object>. Please pick it up and hold it ready."
GO_TO_CABINET
INSTRUCT_PLACE         "Please place the <object> on <shelf>, <hint>. I will give you 5 seconds..."
GO_TO_TABLE            and back to DETECT_OBJECTS until the table is empty
```

## States (`pick_and_place/states/`)

| State | Description |
|---|---|
| `Start` | Entry sequence (start signal, door, go to table, ask for cabinet doors). |
| `ScanShelves` | Detects objects on each shelf and builds `shelf_data` (objects and category per shelf). |
| `FindAndGoToTable` | Finds the table and navigates to it, using `ComputeApproach`. |
| `ComputeApproach` | Computes reachable approach poses around table candidates. Outputs `table_approach_poses`. |
| `DetectObjects` | Detects objects on the table. Outputs `detected_objects` (`Detection3D` list). |
| `SelectAndVisualiseObject` | Chooses the first detection. Outputs `selected_object`, `selected_object_name`; publishes `/referee_view`. |
| `ClassifyCategory(task)` | `task="object"` classifies `object_name`; `task="shelf"` classifies a list `object_names`. Outputs `object_category`. |
| `ChooseShelf` | Uses `object_category` and `shelf_data` to choose a shelf. Outputs `chosen_shelf`, `chosen_shelf_str` (e.g. "near the cereal"). |
| `InstructPick` / `InstructPlace` | Speak the operator instructions. |

## Configuration (`config/config.yaml`)

Parameters of the `pick_and_place` node; coordinates in `map`.

```yaml
table:
  pose:            {position: {...}, orientation: {...}}   # where to stand at the table
  look_point:      {x, y, z}                                # where to look at the table
  polygon:         {top_left, top_right, bottom_right, bottom_left}  # table top
  search_polygon:  {...}                                    # where to look for the table
  z_min, z_max:    # height range of objects on the table
cabinet:
  pose:            {...}                                    # where to stand at the cabinet
  shelves:
    <shelf name>:                                           # e.g. top, bottom
      torso_lift_joint: <height>
      look_point: {x, y, z}
      polygon:    {...}
      z_min, z_max:
objects:
  <object name>:
    category: <category>                                    # e.g. cocacola: drinks
```

The cabinet pose and shelf polygons in the committed file are placeholders (zeros / unit squares).

## Executables

| Command | Description |
|---|---|
| `ros2 run pick_and_place state_machine` | The task. |
| `ros2 run pick_and_place test_detect` | Runs `DetectObjects` once and prints the detections. |

## Known issues

- `classify_category.py` imports `lasr_llm_msgs.srv.Llm` and calls `/lasr_llm/llm`; neither
  exists in this repository (`lasr_llm` provides `/storing_groceries/query_llm`), so importing
  the state machine fails.
- Parameter names are inconsistent: some states read `table.*` (matching `config.yaml`), others
  read `pick_and_place.table.*` / `pick_and_place.cabinet.*` / `pick_and_place.objects.*`.
- `config/config.yaml` is not installed, and there is no launch file.
- `package.xml` depends on `lasr_speech`, which does not exist in this repository, and does not
  declare `skills` or `lasr_vision_interfaces`.
