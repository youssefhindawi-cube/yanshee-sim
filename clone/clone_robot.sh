#!/bin/bash
# Copy the Yanshee's whole live filesystem over Wi-Fi to ../robot_clone (next to this repository; CLONE_DIR to
# choose), resumable: run again to continue or refresh. 1-2 MB/s on the office Wi-Fi, so about 1.5 hours for the
# robot's 8.2 GB; clone/usb_copy_on_robot.sh does the same onto a USB stick in the robot in 20 minutes.
#   clone/clone_robot.sh            # finds the robot's IP by itself (tools/find_robot.py)
#   clone/clone_robot.sh 192.168.89.80
# Shows live progress (bytes, %, speed, time left). Root-owned files keep their owner via --fake-super.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
DEST="${CLONE_DIR:-$HERE/../robot_clone}"
IP="${1:-$(cd "$HERE" && python3 tools/find_robot.py --json 2>/dev/null | python3 -c 'import sys,json; r=json.load(sys.stdin); print(r["ip"] if r else "")')}"
[ -n "$IP" ] || { echo "robot not found on the network"; exit 1; }
mkdir -p "$DEST"
echo "copying everything from pi@$IP:/ to $DEST/ ..."
SSHPASS="${YANSHEE_PASSWORD:-raspberry}" exec sshpass -e rsync -aAXH --numeric-ids --fake-super --info=progress2,stats1 \
  --rsync-path="sudo rsync" -e "ssh -o StrictHostKeyChecking=no" \
  --exclude='/proc/*' --exclude='/sys/*' --exclude='/dev/*' --exclude='/run/*' --exclude='/tmp/*' \
  --exclude='/mnt/*' --exclude='/media/*' --exclude='/lost+found' --exclude='/var/swap' \
  "pi@$IP:/" "$DEST/"
