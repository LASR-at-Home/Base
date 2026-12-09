# lasr_llm

LLM-based language understanding for LASR tasks: pulling names, drinks and interests out
of transcribed speech, and classifying objects into categories. Inference runs on a local
[Ollama](https://ollama.com/) server; the service definitions are in `lasr_llm_interfaces`.

## Quick start

```bash
ollama serve &                               # if it is not already running
ros2 run lasr_llm hri_task_service           # or receptionist_service / storing_groceries_service
```

All services use the Ollama model **`qwen2.5:3b`** at `http://127.0.0.1:11434`. If the model
is not available locally, it is pulled automatically on start-up (once). Without internet
access and without the model, the node fails to start. Pull it in advance with
`ollama pull qwen2.5:3b` to run offline.

GPU use is chosen automatically: full offload with ≥ 4 GB free VRAM, partial offload with
less, CPU if no GPU is available.

## Nodes

| Executable | Node | Service | Type |
|---|---|---|---|
| `hri_task_service` | `hri_task_query_llm_service` | `/hri_task/query_llm` | `HRITaskQueryLlm` |
| `receptionist_service` | `receptionist_query_llm_service` | `/receptionist/query_llm` | `ReceptionistQueryLlm` |
| `storing_groceries_service` | `storing_groceries_query_llm_service` | `/storing_groceries/query_llm` | `StoringGroceriesQueryLlm` |

### `/hri_task/query_llm`

| `task` | Fills in |
|---|---|
| `name` | `response.name` |
| `drink` | `response.favourite_drink` |

Any other `task` value is treated as `name` (a warning is logged). `response.llm_response`
always holds the raw model output. Used by the `HRI` task.

```bash
ros2 service call /hri_task/query_llm lasr_llm_interfaces/srv/HRITaskQueryLlm \
  "{llm_input: 'Hi, my name is Alex and I love orange juice', task: 'name'}"
```

### `/receptionist/query_llm`

| `task` | Fills in |
|---|---|
| `name_and_interest` | `response.name`, `response.interests` |
| `drink` | `response.favourite_drink` |
| `interest_commonality` | `response.interest_commonality`: a short sentence about what the given interests have in common |

Any other `task` raises an error in the node.

### `/storing_groceries/query_llm`

`llm_input` is a list of strings; the result is a single lower-case word in `category`.

| `task` | `llm_input` | Result |
|---|---|---|
| `ClassifyObject` | `[object]` | Category of the object. |
| `ClassifyCabinet` | `[object, object, ...]` | One category describing the whole group (e.g. a shelf). |
| `LinkCategory` | `[object, category1, category2, ...]` | The category the object belongs to, or `new` if the answer is not one of the given categories. |

If inference fails, `category` is `"error"`. An unknown `task` raises an error in the node.

## Python API

- `lasr_llm.llm_inference.LLMInference(ModelConfig(model_name=..., model_type="llm"))`:
  `run_inference(query, context=None, max_tokens=56)` sends one chat message (with an
  optional system `context`) and returns the reply as a string.
- `lasr_llm.llm_inference.classify_category(objects)` and `link_category(object, categories)`:
  helper functions for storing groceries.
- `lasr_llm.utils.create_query(text, task, fields=None)` builds the prompts (`task` is
  `extract_fields` with a list of `fields`, or `interest_commonality`);
  `parse_llm_output_to_dict(output, fields)` parses `Field: value` lines back into a dict;
  `truncate_llm_output(output)` keeps the first sentence.

`ModelConfig.model_name` is currently ignored: `LLMInference` always uses `qwen2.5:3b`
(the `models` dict in `llm_inference.py`).

## Tests

`test/test_utils.py` tests the prompt builder and output parser without ROS or Ollama:

```bash
python3 -m pytest test/test_utils.py
```

## Dependencies

Python (from `requirements.txt`, installed by `ament_virtualenv`): `ollama`, `torch`,
`numpy<2.0`. The Ollama server is installed in the LASR container by `ros2.def`.

## Known issues

- `interest_commonality_llm` and `introduce_llm` in `llm_inference.py` call
  `LLMInference(config, query)` with two arguments, which the constructor does not accept.
