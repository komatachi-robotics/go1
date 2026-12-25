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

## Live conversation

Two minds: a fast voice model (Gemini Live) hears and speaks at the same time, and the agent decides and acts.

```mermaid
flowchart LR
  mic["Microphone"] --> echo["Echo canceller<br/>on the robot"] --> live["Voice model<br/>small talk, 0.6 s"]
  live --> speaker["Speaker"]
  live -- "ask_brain" --> agent["Agent<br/>decides, sees, moves"] -- "answer" --> live
  live -- "stop" --> go1d["go1d"]
```

- It is connected only during a conversation: from the wake word to 8 s of silence (`LIVE_IDLE_S`), at most 60 minutes in 24 h (`LIVE_MINUTES`). Waiting costs nothing.
- You can speak into its speech: it is quiet at once. "Stop" is found on the robot and also in the text of the voice model.
- While the agent works the voice model talks on. It gets the answer when it is ready.
- Set `LIVE_KEY` to a Gemini API key, and `LIVE_LANGUAGES` to what people around the robot speak: `en-US,uk-UA`. Without the key or without an answer, the slower way works: speech to text, agent, text to speech.
- During a conversation the voice model gets the state of the body in words and one picture of each camera: at the start and after
  each own speech. So it answers "what do you see" and "how are you" in about one second, without the agent. These pictures go to
  Google. `LIVE_EYES=0` sends no pictures, only the state.
- `go1-voice echo FILE` plays speech and shows how much of it the canceller leaves.

## Whose voice

In a live conversation the robot tells its owner from other people. Say "learn my voice" and talk for 20 s. A network on the
robot (WeSpeaker CAM++) turns speech into 512 numbers; only those of the owner are stored, in `owner.voice` on the robot. The
voice model hears "your owner" or "someone else", and each order to the agent says who spoke. So the agent can refuse to
move for a stranger. Once a voice is learned, only that voice can change it; delete the file to start again.

This is a help, not a lock: a recording can fool it, and a word of less than 1.5 s counts for the last known speaker.

## Install

`go1-body` is an MCP server (Streamable HTTP, `/mcp`, bearer key). `go1-voice` needs an agent and a speech service with
OpenAI-style APIs. Tried with Hermes Agent and DeepInfra.

1. Put into one directory: `libonnxruntime.so` for aarch64 ([ONNX Runtime](https://github.com/microsoft/onnxruntime), tried with 1.28.2),
   `melspectrogram.onnx` and `embedding_model.onnx` of [openWakeWord](https://github.com/dscripka/openWakeWord/releases/tag/v0.5.1),
   `silero_vad.onnx` of [Silero VAD](https://github.com/snakers4/silero-vad), and as `speaker.onnx` the file `voxceleb_CAM++_LM.onnx` of
   [WeSpeaker](https://huggingface.co/Wespeaker/wespeaker-voxceleb-campplus-LM).
2. `make arm`, `deploy/nano/face.sh on`, `deploy/pi/voice.sh on <directory>`, `deploy/pi/voice.sh keys`.
3. Give the agent the MCP address `http://<robot>:8020/mcp` and the key. Use a private network, such as a VPN.

`GO1_BODY_MOVE=0` leaves only looking, feeling and stopping. The phrases are "Hey Hermes" and "Hermes, stop" (`models/wake.bin`).

## Limits

- Anyone near the robot can speak to it. A wake word is no password. Give this agent no tools for mail, files or money.
- If it hears only its name it answers with one of `GREETINGS` (separated by `|`) and listens. `TTS_VOICE` and `TTS_GAIN` set the voice and its level; the character is part of the agent.
- What is said after the wake word goes to the speech service and the agent. For 6 s after an answer it listens without the wake word.
- Without the live conversation the robot hears itself while it speaks: only the wake word and the stop phrases work then.
- The stop phrase is a convenience. The handheld remote and the power button are the emergency stop.

## Tools

Everything the agent can do is a tool, one entry in one table; the loop finds the entry and runs it, nothing else.

- Body, for the brain: `crates/go1-body/src/tools.rs`. Without permission to move, the moving tools are not in the table.
- Fast voice: `TOOLS` in `crates/go1-voice/src/main.rs`. What it feels: `SENSES` in `feel.rs`, one small function each.

A tool is short, has limits, can be replaced by the next one or by `stop`, and answers with what the body measured, not with what was
ordered. A tool that does not really work is not offered: our walking network leans the body by 2 to 4 degrees when asked for 15, so there is no tool
for leaning. `sim/check_body.py` uses the tools as the agent does. Raw foot sensor values are passed on; what they mean is not calibrated yet.

## Measured

The microphone sits next to motors and fans: with the controller running the noise is as loud as a voice, strongest at 3 kHz. A
general wake word model found nothing in it. `models/wake.bin` is trained with this noise (`tools/wake`). Voices it never
heard, in artificial noise with the measured spectrum:

| | Found | False per hour, other sound |
|---|---|---|
| "Hey Hermes" | about 88 % | 3 |
| "Hermes, stop" | 85 % | 12 |

Those numbers are for two clear steps in a row. Real people often gave only one, so now one is enough if a voice was heard at
that moment. How many more false wakes this gives is not measured.

A quiet voice is made louder before the wake word and the voice detector, but noise below a limit is not: raised noise hid every word from
the voice detector. The name counts only with a voice near it. The voice detector starts fresh after 4 s
without speech: its memory of the noise hid later words (3.8 s of speech found in 3 minutes without this, 15.4 s with it, same sound). `go1-voice ears SECONDS` on the robot compares such settings, live: it prints
numbers only and keeps no sound. Locked motors must stay without current: braking motors are 16 dB louder at the microphone.

Speech to text in the same noise: 7 to 10 % wrong words. Full chain with real APIs: first spoken word about 4 s after the end of
the sentence. Live conversation with the real service: first sound 0.6 s after the end of the sentence. Echo canceller on the real robot at full
volume, with the automatic level of the microphone off: own voice from -36 dB to -76 dB, below the motor noise; none of it was taken
for speech; 7 % of one core. With the automatic level on, up to -31 dB was left and people were not understood.
A full
conversation on the robot with a computer voice: connected 0.4 s after the wake word, the agent looked through the camera in 8 s while
the voice talked on. Two people speaking at once has not been measured.

Owner's voice: 45 computer voices in artificial noise of the robot, learned from 5 sentences, noise 5 dB below the voice. With 3 s of
speech 98 % of the owner's sentences are found when 1 % of the strangers pass, with 1.5 s 90 %. Real people and a street are not
measured yet. One judgement of 2 s takes 0.44 s on the Raspberry Pi.

On the real robot, without motor permission, computer voices from its own speaker
woke it over its real noise; the agent told the charge and described the room. **Not yet there:** any movement.
