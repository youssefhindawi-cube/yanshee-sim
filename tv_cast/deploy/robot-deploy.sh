#!/usr/bin/env bash
# Deploy the caster, the pairing tool, and (if present) the prebuilt slideshow to the Yanshee,
# then install the play-once service. The robot discovers, wakes, and casts to the TV itself.
# Prereq: key-based SSH to the robot (run `ssh-copy-id pi@<robot>` once).
set -euo pipefail
ROBOT=${1:-pi@raspberrypi.local}
MP4=${2:-$HOME/robot-slideshow.mp4}
HERE=$(cd "$(dirname "$0")/.." && pwd)
SSH="ssh -o StrictHostKeyChecking=no -o ConnectTimeout=12"
SCP="scp -o StrictHostKeyChecking=no -q"

echo "== copy caster + pairing tool to $ROBOT =="
$SCP "$HERE/robot/rcast.py"   "$ROBOT:/home/pi/rcast.py"
$SCP "$HERE/robot/tv-pair.py" "$ROBOT:/home/pi/tv-pair.py"
if [ -f "$MP4" ]; then $SCP "$MP4" "$ROBOT:/home/pi/robot-slideshow.mp4"; else echo "  (no $MP4 yet; build it with build/build-slideshow.sh)"; fi

echo "== install the play-once service (discovers + wakes the TV itself) =="
$SSH "$ROBOT" 'sudo tee /etc/systemd/system/rcast-slideshow.service >/dev/null; sudo systemctl daemon-reload' < "$HERE/robot/rcast-slideshow.service"

echo "== done =="
echo "1) Pair the robot with the TV once (TV ON; approve the prompt on the TV screen):"
echo "   ssh $ROBOT 'python3 ~/tv-pair.py'"
echo "2) Cast (robot discovers + wakes the TV, plays once):"
echo "   ssh $ROBOT 'sudo systemctl start rcast-slideshow'"
