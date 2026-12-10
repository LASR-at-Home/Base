# Speech

Whisper-based speech-to-text (STT).

## Packages

- `lasr_speech_recognition_whisper`: the `/transcribe_speech` action server. It gets audio from
  the `microphone` node (`common/microphone`) and transcribes it with OpenAI Whisper.
- `lasr_speech_recognition_interfaces`: the `TranscribeSpeech` action, `RecordAudio` service and
  `Transcription` message.

Run both `ros2 run microphone mic` and
`ros2 run lasr_speech_recognition_whisper transcribe_microphone_server`, then use the `Listen` /
`AskAndListen` skills.
