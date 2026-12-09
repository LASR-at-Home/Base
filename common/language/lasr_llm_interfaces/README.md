# lasr_llm_interfaces

Message and service definitions for the LASR language (LLM) packages. This package contains
no code. The services are implemented in `lasr_llm`.

## Messages

| Message | Fields | Description |
|---|---|---|
| `ReceptionistResponse` | `name`, `favourite_drink`, `interests`, `interest_commonality`, `llm_response` | Information extracted from a guest's speech. Fields that were not requested are left empty. `llm_response` is the raw LLM output. |
| `HRITaskResponse` | `name`, `favourite_drink`, `llm_response` | Defined but not currently used (`HRITaskQueryLlm` returns a `ReceptionistResponse`). |

## Services

| Service type | Request | Response | Description |
|---|---|---|---|
| `ReceptionistQueryLlm` | `llm_input` (transcribed speech), `task`: `name_and_interest`, `drink`, or `interest_commonality` | `ReceptionistResponse response` | Extract receptionist-task information from what a guest said. |
| `HRITaskQueryLlm` | `llm_input`, `task`: `name` or `drink` | `ReceptionistResponse response` | Extract a guest's name or favourite drink for the HRI task. |
| `StoringGroceriesQueryLlm` | `llm_input` (list of strings), `task`: `ClassifyObject`, `ClassifyCabinet`, or `LinkCategory` | `string category` | Classify objects/shelves for the storing-groceries task. |
| `SentenceEmbedding` | `sentences` | `most_similar` (the two most similar sentences), `cosine_similarity` | Defined but no server exists in this repository. |

See the `lasr_llm` README for the service names and how each task is handled.

## Usage

```python
from lasr_llm_interfaces.srv import HRITaskQueryLlm

req = HRITaskQueryLlm.Request(llm_input="Hi, I'm Alex and I like coffee", task="name")
```
