#!/bin/bash
# Live progress of the robot -> USB stick copy (clone/usb_copy_on_robot.sh running on the robot): MB written so far,
# speed, the copy's last log line. Ctrl-C leaves the copy running.  clone/watch_usb_copy.sh [ROBOT_IP]
IP="${1:-$(cat ~/.yanshee_robot_ip 2>/dev/null)}"
TOTAL_MB=8300   # the filesystem archive is about 8.2 GB; a 3 GB recovery image follows it
prev=0; prevt=$(date +%s)
while true; do
  out=$(SSHPASS=raspberry sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 pi@"$IP" \
        'd=$(ls -d "/media/pi/16 GB"/yanshee_clone_* 2>/dev/null | tail -1); [ -n "$d" ] || { echo "0 waiting"; exit; }; echo "$(du -sm "$d" | cut -f1) $(tail -1 "$d/copy.log" 2>/dev/null | cut -c1-70)"; [ -f "$d/DONE" ] && echo DONE' 2>/dev/null)
  mb=$(echo "$out" | head -1 | cut -d" " -f1); now=$(date +%s); dt=$((now - prevt)); [ $dt -lt 1 ] && dt=1
  rate=$(( (mb - prev) / dt )); pct=$(( mb * 100 / TOTAL_MB )); [ $pct -gt 100 ] && pct=100
  printf "\r%6d MB written  ~%3d%% of the archive  %4d MB/s   %s          " "$mb" "$pct" "$rate" "$(echo "$out" | head -1 | cut -d" " -f2- | cut -c1-45)"
  if echo "$out" | grep -q '^DONE'; then echo; echo "COPY FINISHED: $(echo "$out" | head -1)"; break; fi
  prev=$mb; prevt=$now; sleep 5
done
