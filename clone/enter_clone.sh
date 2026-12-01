#!/bin/bash
# Run a command inside the robot's cloned filesystem (ARM Raspbian 9, ROS Kinetic) on this laptop, with QEMU
# user-mode emulation (binfmt_misc, package qemu-user-static) and an unprivileged user namespace: no sudo needed.
#   clone/enter_clone.sh                       # an interactive shell inside the clone, ROS environment sourced
#   clone/enter_clone.sh roscore               # one command
#   CLONE_DIR=/elsewhere clone/enter_clone.sh  # another copy of the clone
# The clone shares the laptop's network: a ROS master or the REST server started inside listens on this machine's
# ports (11311, 9090). /dev, /sys are the host's; /proc, /tmp and /run are private to the session.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
C="${CLONE_DIR:-$HERE/../robot_clone}"
LOGHOST="${CLONE_LOG_DIR:-/tmp/yanshee_clone}"   # the clone's /tmp/log is this host folder (launch output lands here)
[ -x "$C/bin/bash" ] || { echo "no clone at $C (see robot_clone/README_CLONE.md)"; exit 1; }
[ -e /proc/sys/fs/binfmt_misc/qemu-arm ] || { echo "ARM emulation is not registered: sudo apt install qemu-user-static binfmt-support"; exit 1; }
mkdir -p "$C"/{dev,proc,sys,tmp,run,mnt,media}
INNER='source /opt/ros/kinetic/setup.bash; source /opt/yanshee/setup.bash >/dev/null 2>&1; export ROS_HOSTNAME=localhost ROS_MASTER_URI=http://localhost:11311'
if [ $# -eq 0 ]; then CMD="$INNER; exec bash -i"; else CMD="$INNER; exec \"\$@\""; fi
exec unshare -Urmpf --kill-child bash -c "
  mount --rbind /dev '$C/dev' && mount -t proc proc '$C/proc' && mount --rbind /sys '$C/sys' &&
  mount -t tmpfs tmpfs '$C/tmp' && mount -t tmpfs tmpfs '$C/run' &&
  mkdir -p '$C/tmp/log' '$LOGHOST' && mount --bind '$LOGHOST' '$C/tmp/log' &&
  mkdir -p '$C/tmp/action' '$C/tmp/photo' '$C/tmp/clone' && cp -r '$HERE/clone/inside/.' '$C/tmp/clone/' &&
  exec env -i HOME=/root TERM=\"\$TERM\" LANG=C PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    chroot '$C' /bin/bash -c '$CMD' bash \"\$@\"" bash "$@"
