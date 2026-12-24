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

1. Download from the [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) releases: `sherpa-onnx-v2.0.4-linux-aarch64-shared-cpu-lib` and
   the model `sherpa-onnx-kws-zipformer-gigaspeech-3.3M-2024-01-01` (not the `-mobile` one, it crashes). Put the libraries
   and `tokens.txt` in one directory, with the model files as `encoder.onnx`, `decoder.onnx` and `joiner.onnx`.
2. `make arm`, `deploy/nano/face.sh on`, `deploy/pi/voice.sh on <directory>`, `deploy/pi/voice.sh keys`.
3. Give the agent the MCP address `http://<robot>:8020/mcp` and the key. Use a private network, such as a VPN.

`GO1_BODY_MOVE=0` leaves only looking, feeling and stopping. Other wake words: `crates/go1-voice/keywords.txt`.

## Limits

- Anyone near the robot can speak to it. A wake word is no password. Give this agent no tools for mail, files or money.
- What is said after the wake word goes to the speech service and the agent. For 6 s after an answer it listens without the wake word.
- While the robot speaks it hears itself, so only the wake word and the stop phrases work then.
- The stop phrase is a convenience. The handheld remote and the power button are the emergency stop.

## Measured

Simulated robot, real APIs, spoken orders with noise at the level of the real microphone: "stand up", "walk one metre",
"Hermes stop" were understood; first spoken word 4.6 to 7.2 s after the end of the order; "Hermes stop" ended speech and
walk. By text: stand, look, walk 2 m, turn, come back, lie down, 20 cm from the start. On the Raspberry Pi the wake word takes
18 % of one core. On the real robot, without motor permission, the agent read battery and posture and described the pictures of its cameras. **Not yet there:** a spoken conversation, and any movement.
