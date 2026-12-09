# HRI

The RoboCup@Home **HRI** task (receptionist-style): TIAGo waits for the doorbell, greets two
guests at the door, learns their names, favourite drinks, faces and appearance, seats them on
the sofa, introduces them to each other, then takes a bag and follows the host to place it
where the host points.

The state machine is built with YASMIN from the `skills` package plus HRI-specific states in
`HRI/states/`.

## Running

Two launch files: one for the services the task needs, one for the state machine itself.

```bash
# 1. robot (or simulation), localisation and Nav2 must already be running

# 2. supporting services
ros2 launch HRI HRI.launch.py

# 3. the task state machine (reads config/lab.yaml)
ros2 launch HRI HRI_only.launch.py
```

The task starts when the **ready** button on the tablet is pressed (see `robot_ui`), or
when a message is published on `/tablet/ready`:

```bash
ros2 topic pub --once /tablet/ready std_msgs/msg/Empty "{}"
```

An Ollama server must be running for the LLM and VLM services (`ollama serve`), with the
`qwen2.5:3b` and `gemma3:4b` models available.

### `HRI.launch.py`

Starts everything the task depends on (a `sim` argument, default `False`, is passed to the YOLO
launch file but has no effect there):

| Component | From |
|---|---|
| Extra `play_motion2` motions | `skills` `load_motions.launch.py` |
| YOLO services | `lasr_vision_yolo` `service_launch.xml` |
| Person tracker and follow manager | `lasr_person_following` `person_following.launch.py` |
| Face re-identification | `lasr_vision_reid` `service` |
| Appearance description (VLM) | `lasr_vlm` `vlm_service` |
| Name / drink extraction (LLM) | `lasr_llm` `hri_task_service` |
| Eye tracking | `lasr_vision_eye_tracker` `eye_tracker_action_server` |
| Microphone | `microphone` `mic` |
| Speech recognition | `lasr_speech_recognition_whisper` `transcribe_microphone_server` |

It does not start `robot_ui`; launch `ros2 launch robot_ui robot_ui.launch.py` if you use the tablet.

### `HRI_only.launch.py`

Runs the `sm` executable as the node `hri` with `config/lab.yaml`.

### `seat_guest_test.launch.py`

Loads the motions, YOLO and re-id services, then (after 10 s) runs the `seat_guest`
executable with `config/lab.yaml` to test seating on its own.

## Task flow

```
START_TABLET            show the "ready" button on /tablet/screen
WAIT_START              wait for /tablet/ready
WAIT_FOR_HOST_TO_MOVE   5 s
START_TIMER
SAY_START → SAY_WAITING_DOORBELL
WAIT_FOR_DOORBELL       DetectDoorbell (on failure: "I missed the doorbell." and carry on)
GO_TO_DOOR              SafeGoToLocation(door_pose)
GREET                   LookAndGreetGuest(guest1)
GUIDE_TO_SEAT           SafeGoToLocation(seat_pose)
SEAT_GUEST              SeatGuest(guest1)
CHECK                   → back to the door for guest2, then repeat GREET / GUIDE / SEAT
INTRODUCE               Introduce (failures are ignored)
GRAB_BAG                ReceiveObject("bag", can_hold=True)
ROTATE                  Rotate(180°)
ASK_FOR_HOST            "Can the host please stand in front of me to lead the way."
FOLLOW_HOST             FollowPerson
PLACE_BAG               PlaceBag
STOP_TIMER → SAY_STOP   says how long the task took
```

## HRI states (`HRI/states/`)

| State | Description |
|---|---|
| `LookAndGreetGuest(guest_id)` | Waits for a person inside `door_polygon` (`WaitForPersonInArea`), looks at them, then runs `GreetGuest`. |
| `GreetGuest` | Starts the eye tracker, asks for the guest's name and favourite drink, and in parallel learns their face (`HRILearnFaces`, 5 images) and appearance (`GetGuestAttributes`). When greeting the second guest it also tells them what the first guest looks like. Ends with "Please follow me to be seated." |
| `GetNameAndDrink(guest_id, last_resort)` | Sends the transcription to `/hri_task/query_llm` (tasks `name` and `drink`). If a value is missing, `SpeechRecovery` tries to recover it; if that fails too, it asks again. |
| `SpeechRecovery` | Corrects a misheard name or drink by comparing the transcription with the lists of known names and drinks, by spelling (Damerau–Levenshtein) and by sound (Soundex). |
| `HRILearnFaces(guest_id, dataset_size)` | Checks that eyes are visible (`/yolo/detect_pose`), crops the face (`CropImage3D`) and adds it to `/lasr_vision_reid/add_face` until `dataset_size` images are stored. |
| `GetGuestAttributes(guest_id)` | Calls the `DescribePeople` skill and stores the result in `guest_data[guest_id]["attributes"]`. |
| `SeatGuest(id)` | Centres the head, detects people inside `sofa_area`, splits the sofa into left / middle / right parts, and tells the guest which part is free (or to use the free chair if the sofa is full), then waits 5 s. |
| `Introduce` | Detects the people in `sofa_area`, looks at each, recognises them (`Recognise`) and introduces the new guest to them (with a generic fallback sentence when recognition fails). |
| `Recognise` | Calls `/lasr_vision_reid/recognise`. |
| `PlaceBag` | Asks the host to point at the floor with their right hand, detects the arm with `DetectKeypoints3D`, intersects the elbow→wrist line with the floor (`CalculateDropPoint`, published on `/place_bag/debug/drop_point`), turns to that point, lowers the bag and releases it. |
| `StartTimer` / `StopTimer` | Measure the task time; `StopTimer` writes `time_text` for the final `Say`. |
| `GetGuestData`, `GetIntroductionStr`, `ClearSeatingDetections`, `GetPersonPoint` | Small helpers that move data around the blackboard. |

### Blackboard

`main()` in `HRI/state_machine.py` initialises the blackboard before running the task. The
main key is `guest_data`:

```python
bb["guest_data"] = {
    "host":   {...},
    "guest1": {"name": "", "drink": "", "detection": False, "seating_detection": False,
               "attributes": {}, "seated_point": None},
    "guest2": {...},
}
```

## Configuration

The state machine node is `hri`; its parameters come from a file in `config/`
(`HRI_only.launch.py` uses `lab.yaml`). All coordinates are in the `map` frame.

| Parameter | Format | Used for |
|---|---|---|
| `door_pose` | `position` {x, y, z} + `orientation` {x, y, z, w} | Where the robot waits for guests. |
| `door_polygon` | `top_left`, `top_right`, `bottom_right`, `bottom_left`: `[x, y]` | Area where an arriving guest is expected. |
| `seat_pose` | pose | Where the robot stands to seat guests. |
| `left_sofa_point`, `middle_sofa_point`, `right_sofa_point` | {x, y, z} | Required by `SeatGuest` (passed to its detection step but not currently used to choose a seat). |
| `sofa_area` | four corners | The sofa. `SeatGuest` splits it into left, middle and right thirds; `Introduce` looks for people inside it. |

`lab_arena1.yaml`, `lab_arena2.yaml` and `lab_arena3.yaml` hold the same parameters for other
arenas, plus `max_people_on_sofa` (and, in `lab_arena1.yaml`, `start_point`, `grab_pose` and
`seat_area`). To use one, change the file name in `HRI_only.launch.py` or run the node
yourself:

```bash
ros2 run HRI sm --ros-args -r __node:=hri --params-file <path>/lab_arena2.yaml
```

`config/debug.rviz` and `config/place_bag_debug.rviz` are RViz layouts for watching the task
and the bag placement.

## Executables

| Command | Description |
|---|---|
| `ros2 run HRI sm` | The full task (use `HRI_only.launch.py` to load the parameters). |
| `ros2 run HRI seat_guest` | Seat-guest test (use `seat_guest_test.launch.py`). |
| `ros2 run HRI place_bag` | Bag-placement test. |
| `ros2 run HRI recognise` | Add a face, then recognise it. |
| `ros2 run HRI n_and_d` | Ask for and extract a name and drink. |
| `ros2 run HRI start_sm` | Broken: points to `HRI.states.start_door_sm`, which does not exist. Use the `StartDoorSM` skill instead. |

## Dependencies

Python (from `requirements.txt`): `shapely`, `jellyfish==1.0.4`, `numpy<2`, `pybind11`.
ROS packages: `skills`, `lasr_vision_interfaces`, `lasr_llm_interfaces`,
`lasr_speech_recognition_interfaces`, plus the services started by `HRI.launch.py`.

## Known issues

- `PlaceBag` imports the `DetectKeypoints3D` skill, which was removed from `skills` in #478, so
  the HRI state machine (and `ros2 run HRI place_bag`) currently fails to import.
