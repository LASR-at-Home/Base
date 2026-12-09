# lasr_vlm

Vision-language model (VLM) inference for LASR, using a local
[Ollama](https://ollama.com/) server. Currently it provides one service that describes a
person's appearance from a camera image.

## Quick start

The Ollama server must be running and the model must already be pulled (the service does
not download it):

```bash
ollama serve &              # if it is not already running
ollama pull gemma3:4b
ros2 run lasr_vlm vlm_service
```

From a state machine, use the `DescribePeople` skill in the `skills` package.

## Node: `vlm_describe_people_service`

Executable: `vlm_service`

### Service

| Service | Type |
|---|---|
| `/vlm/describe_people` | `lasr_vision_interfaces/srv/VlmDescribePeople` |

The request image (`image_raw`) is saved to a temporary JPEG and sent to `gemma3:4b` with a
prompt asking for exactly `hair_color: _, hair_length: _, glasses: _, hat: _, shirt color: _`.
The answer is parsed into the response:

| Response field | Type | Value |
|---|---|---|
| `hair_color` | string | e.g. `"brown"`, or `"unknown"` |
| `hair_length` | string | e.g. `"short"`, or `"unknown"` |
| `glasses` | bool | `true` only if clearly visible |
| `hat` | bool | `true` only if clearly visible |
| `shirt_color` | string | e.g. `"blue"`, or `"unknown"` |

If inference fails, the error is logged and the default values are returned.

## Python API

`lasr_vlm.vlm_inference` can also be used directly:

```python
from lasr_vlm.vlm_inference import ModelConfig, VLMInference, visually_describe_people

vlm = VLMInference(ModelConfig(model_name="gemma3:4b"))  # pulls the model if missing
print(vlm.query_text("Say hello"))
print(vlm.query_vision("What is in this image?", image_path="/tmp/person.jpg"))
print(visually_describe_people("/tmp/person.jpg", vlm))
```

- `ModelConfig`: `model_name` (default `gemma3:4b`), `system_prompt`, `host`
  (default `http://localhost:11434`).
- `VLMInference.query_text(prompt, system_prompt=None, force_json=False)` and
  `VLMInference.query_vision(prompt, image_path, system_prompt=None, force_json=False)`
  return the model's reply as a string.

## Testing

`lasr_vlm/test_vlm_service.py` has two modes:

```bash
python3 test_vlm_service.py --unit                  # test the response parser, no ROS needed
python3 test_vlm_service.py --e2e /path/to/person.jpg   # call the running service
```

## Dependencies

Python: `ollama~=0.6.2` (from `requirements.txt`, installed by `ament_virtualenv`).
The Ollama server is installed in the LASR container by `ros2.def`.
