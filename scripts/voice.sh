#!/usr/bin/env bash
# Operator-laptop voice: the microphone and speech models run here (audio_recog), and every
# event is forwarded to the robot's dashboard chat. Voice commands then run like typed ones
# (motion only while the dashboard's "let chat and voice move the robot" switch is on).
#
#   scripts/voice.sh 'http://<tailscale-ip>:8080/?token=<control token>' [audio_recog run flags]
#   scripts/voice.sh "$(ssh jetson '~/merge_test/scripts/dashboard_url.sh' | sed -n 's/^control: //p')"
#
# First time: (cd audio_recog && scripts/setup.sh). The first run downloads the speech model.
# --no-speak keeps the laptop quiet; leave it off to hear replies through `say`.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LINK="${1:?usage: scripts/voice.sh '<control link>' [run flags]}"
shift
cd "$ROOT/audio_recog"
[[ -x .venv/bin/python ]] || { echo "run: (cd audio_recog && scripts/setup.sh)" >&2; exit 1; }
scripts/run --json "$@" | python3 "$ROOT/scripts/voice_bridge.py" "$LINK"
