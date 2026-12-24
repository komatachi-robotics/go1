# An AI agent in the robot

The robot is the body, an agent on another computer is the mind. You speak to the robot, the agent answers through its
speaker, looks through its cameras and gives it short orders.

| Layer | Where | Rate | Works without a network |
|---|---|---|---|
| Balance, limits, fault stop: `go1-core`, `go1-policy` | Raspberry Pi | 500 and 50 Hz | yes |
| Way around obstacles, missions: `go1d`, `eye` | Raspberry Pi, camera computers | 10 Hz | yes |
| Wake word, "Hermes stop", end of a sentence: `go1-voice` | Raspberry Pi | 50 Hz | yes |
| Microphone, speaker, lights: `go1-face` | head computer | stream | yes |
| Speech to text, text to speech | API | about 1 s each | no |
| Thinking, choice of skills | agent, over `go1-body` | seconds | no |

The agent is never in a control loop. Its orders are skills with limits (`stand_up`, `walk`, `turn`, `go_to`, `come_back`,
`lie_down`, `look`, `feel`, `stop`, `wait`, `lights`). A skill returns after at most 8 s with what happened so far, so the agent
can speak, look or stop meanwhile. A new order replaces the old one.

## Install

`go1-body` is an MCP server (Streamable HTTP, `/mcp`, bearer key). `go1-voice` needs an agent and a speech service with
OpenAI-style APIs. Tried with Hermes Agent and DeepInfra.

1. Put into one directory: `libonnxruntime.so` for aarch64 ([ONNX Runtime](https://github.com/microsoft/onnxruntime), tried with 1.28.2),
   `melspectrogram.onnx` and `embedding_model.onnx` of [openWakeWord](https://github.com/dscripka/openWakeWord/releases/tag/v0.5.1),
   `silero_vad.onnx` of [Silero VAD](https://github.com/snakers4/silero-vad).
2. `make arm`, `deploy/nano/face.sh on`, `deploy/pi/voice.sh on <directory>`, `deploy/pi/voice.sh keys`.
3. Give the agent the MCP address `http://<robot>:8020/mcp` and the key. Use a private network, such as a VPN.

`GO1_BODY_MOVE=0` leaves only looking, feeling and stopping. The phrases are "Hey Hermes" and "Hermes, stop" (`models/wake.bin`).

## Limits

- Anyone near the robot can speak to it. A wake word is no password. Give this agent no tools for mail, files or money.
- If it hears only its name it answers with one of `GREETINGS` (separated by `|`) and listens. `TTS_VOICE` and `TTS_GAIN` set the voice and its level; the character is part of the agent.
- What is said after the wake word goes to the speech service and the agent. For 6 s after an answer it listens without the wake word.
- While the robot speaks it hears itself, so only the wake word and the stop phrases work then.
- The stop phrase is a convenience. The handheld remote and the power button are the emergency stop.

## Measured

The microphone sits next to motors and fans: with the controller running the noise is as loud as a voice, strongest at 3 kHz. A
general wake word model found nothing in it. `models/wake.bin` is trained with this noise (`tools/wake`). Voices it never
heard, in artificial noise with the measured spectrum:

| | Found | False per hour, other sound |
|---|---|---|
| "Hey Hermes" | about 88 % | 3 |
| "Hermes, stop" | 85 % | 12 |

Speech to text in the same noise: 7 to 10 % wrong words. Full chain with real APIs: first spoken word about 4 s after the end of
the sentence. On the real robot, without motor permission, computer voices from its own speaker
woke it over its real noise; the agent told the charge and described the room. **Not yet there:** any movement.
