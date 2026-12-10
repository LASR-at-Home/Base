# lasr_speech_recognition_interfaces

Message, service and action definitions for LASR speech recognition. This package contains
no code.

Maintainer: Maayan Armony (<maayan.armony@gmail.com>)

## Overview

| Interface | Kind | Served by | Used by |
|---|---|---|---|
| `RecordAudio` | service | `microphone` on `/microphone/record` | `lasr_speech_recognition_whisper`, the `DetectDoorbell` skill |
| `TranscribeSpeech` | action | `lasr_speech_recognition_whisper` on `/transcribe_speech` | the `Listen` / `AskAndListen` skills |
| `Transcription` | message | — | not currently used |

## Messages

### `Transcription`

|  Field   |  Type  | Description |
|:--------:|:------:|-------------|
| `phrase` | string | Transcribed text. |
| `finished` | bool | Whether the phrase is complete. |

No node in this repository currently publishes it; the Whisper server publishes plain
`std_msgs/String` on `/live_speech_transcription` instead.

## Services

### `RecordAudio`

Served by the `microphone` node on `/microphone/record`. See the `microphone` package
README for details.

| Request field     | Type    | Description                                                              |
|-------------------|---------|--------------------------------------------------------------------------|
| `mode`            | string  | `"phrase"` (wait for speech, record until a pause) or `"fixed"`.         |
| `duration`        | float32 | `fixed` mode: seconds to record.                                         |
| `start_timeout`   | float32 | `phrase` mode: seconds to wait for speech (0 = node default).            |
| `pause_threshold` | float32 | `phrase` mode: seconds of silence that end the phrase (0 = node default). |

| Response field | Type      | Description                                                    |
|----------------|-----------|----------------------------------------------------------------|
| `success`      | bool      | False on invalid request, start timeout, or recording error.   |
| `message`      | string    | Status or error message.                                       |
| `samples`      | float32[] | Mono samples in [-1, 1].                                       |
| `sample_rate`  | uint32    | Sample rate of `samples` (16000).                              |

## Actions

### `TranscribeSpeech`

Served by `lasr_speech_recognition_whisper` on `/transcribe_speech`.

| Goal field         | Type    | Description                                                     |
|--------------------|---------|-----------------------------------------------------------------|
| `energy_threshold` | float32 | Unused.                                                         |
| `max_phrase_limit` | float32 | Seconds of silence that end the phrase (0 = server default).    |

| Result field | Type   | Description                                      |
|--------------|--------|--------------------------------------------------|
| `sequence`   | string | Transcribed phrase, or `""` if nothing was heard. |

| Feedback field | Type   | Description |
|----------------|--------|-------------|
| `sequence`     | string | Defined for partial transcriptions; the current server does not publish feedback. |

## Usage

```python
from lasr_speech_recognition_interfaces.action import TranscribeSpeech
from lasr_speech_recognition_interfaces.srv import RecordAudio
```

```bash
ros2 action send_goal /transcribe_speech \
  lasr_speech_recognition_interfaces/action/TranscribeSpeech "{max_phrase_limit: 0.0}"
```
