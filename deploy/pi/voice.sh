#!/bin/bash
# On the Mac: voice and body tools for an AI agent on the robot's Raspberry Pi. First: make arm.
#   deploy/pi/voice.sh on <dir>   install and start. dir: wake word model and libraries, see docs/agent.md
#   deploy/pi/voice.sh keys       ask for the addresses and keys, write them to the robot only
#   deploy/pi/voice.sh off | state
set -e
here=$(cd "$(dirname "$0")" && pwd); target=${CARGO_TARGET_DIR:-$here/../../target}/aarch64-unknown-linux-gnu/release
on() { ssh -o BatchMode=yes -o ConnectTimeout=8 -o LogLevel=ERROR "${GO1_PI:-pi@192.168.1.182}" "$1"; }
case $1 in
  on) [ -f "$2/encoder.onnx" ] || { sed -n 2,5p "$0"; exit 1; }
      COPYFILE_DISABLE=1 tar -cf - -C "$target" go1-voice go1-body -C "$here" go1-voice.service go1-body.service -C "$here/../../crates/go1-voice" keywords.txt \
        -C "$(cd "$2" && pwd)" encoder.onnx decoder.onnx joiner.onnx tokens.txt libonnxruntime.so libsherpa-onnx-c-api.so |
      on 'set -e; d=~/go1/voice; mkdir -p -m 700 $d $d/new; tar xmf - -C $d/new; sudo -n mv $d/new/*.service /etc/systemd/system/; sudo -n chown root:root /etc/systemd/system/go1-voice.service /etc/systemd/system/go1-body.service
          mv $d/new/* $d/; rmdir $d/new; sync; sudo -n systemctl daemon-reload; sudo -n systemctl enable -q go1-voice go1-body
          if [ -f $d/keys.env ]; then sudo -n systemctl restart go1-voice go1-body; sleep 2; systemctl is-active go1-voice go1-body; else echo "installed; now: deploy/pi/voice.sh keys"; fi';;
  keys) read -rp "Agent API, http://address:port/v1: " url; read -rsp "Agent key: " agent; echo; read -rsp "Speech API key (DeepInfra): " speech; echo
      read -rp "Address of this robot for the agent, ip:8020: " body; read -rsp "Body key, 32 characters or more: " key; echo
      printf 'AGENT_URL=%s\nAGENT_KEY=%s\nSPEECH_KEY=%s\nGO1_BODY_LISTEN=%s\nGO1_BODY_KEY=%s\n' "$url" "$agent" "$speech" "$body" "$key" |
      on 'umask 077; mkdir -p ~/go1/voice; cat > ~/go1/voice/keys.env; sudo -n systemctl restart go1-voice go1-body; sleep 2; systemctl is-active go1-voice go1-body';;
  off) on 'sudo -n systemctl disable -q --now go1-voice go1-body; echo off';;
  state) on 'systemctl is-active go1-voice go1-body; sudo -n journalctl -u go1-voice -u go1-body -n 20 -o cat --no-pager';;
  *) sed -n 2,5p "$0"; exit 1;;
esac
