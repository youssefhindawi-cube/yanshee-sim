#!/bin/bash
# Runs ON THE ROBOT as root: the whole live filesystem as a tar archive in 3.5 GB parts on a USB stick plugged into
# the robot (FAT32 is fine: tar keeps owners and permissions), then the SD card's RECOVERY and SETTINGS partitions as
# images and the partition table. Log and DONE marker beside them. 11 MB/s, 21 minutes for 8.2 GB on 9 Nov 2026.
#   scp clone/usb_copy_on_robot.sh pi@ROBOT:/tmp/ && ssh pi@ROBOT 'chmod +x /tmp/usb_copy_on_robot.sh; sudo setsid nohup /tmp/usb_copy_on_robot.sh >/dev/null 2>&1 </dev/null &'
#   clone/watch_usb_copy.sh ROBOT_IP            # live progress from the laptop
# If the stick is mounted with the `flush` option (udisks does that) remount it without, or the copy runs at 4 MB/s.
# Afterwards, on the laptop: cat yanshee_root.tar.part* | tar xpf - -C ../robot_clone --no-same-owner
DEST="${1:-/media/pi/16 GB}"   # where the stick is mounted (ls /media/pi)
OUT="$DEST/yanshee_clone_$(date +%Y%m%d)"
mkdir -p "$OUT"
LOG="$OUT/copy.log"
echo "start $(date)  src / -> $OUT" >> "$LOG"
cd /
tar cf - --warning=no-file-changed --warning=no-file-removed \
  --exclude=./proc --exclude=./sys --exclude=./dev --exclude=./run --exclude=./tmp --exclude=./mnt \
  --exclude=./media --exclude=./lost+found --exclude=./var/swap . ./media/pi/SETTINGS9 2>>"$LOG" \
  | split -b 3500m -d - "$OUT/yanshee_root.tar.part" 2>>"$LOG"
rc=${PIPESTATUS[0]}
echo "tar exit $rc at $(date)" >> "$LOG"
sfdisk -d /dev/mmcblk0 > "$OUT/sdcard_partitions.sfdisk" 2>>"$LOG"
dd if=/dev/mmcblk0p1 of="$OUT/recovery_p1.img" bs=4M 2>>"$LOG" && echo "recovery image done $(date)" >> "$LOG"
dd if=/dev/mmcblk0p5 of="$OUT/settings_p5.img" bs=4M 2>>"$LOG" && echo "settings image done $(date)" >> "$LOG"
cp /boot/config.txt /boot/cmdline.txt "$OUT/" 2>>"$LOG"
sync
echo "ALL DONE tar_rc=$rc $(date)" | tee -a "$LOG" > "$OUT/DONE"
ls -la "$OUT" >> "$LOG"
