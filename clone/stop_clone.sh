#!/bin/bash
# Stop everything the clone started: the emulated ARM processes (they run under the QEMU loader), the namespace and
# the simulator bridge. Harmless when nothing runs.
pkill -f '^/bin/bash /.*clone/run_clone.sh' 2>/dev/null
pkill -f '^unshare -Urmpf --kill-child' 2>/dev/null
pkill -9 -f '^/usr/libexec/qemu-binfmt/arm-binfmt-P ' 2>/dev/null
pkill -f '^python3 /.*clone/sim_bridge.py' 2>/dev/null
sleep 1
ss -ltn 2>/dev/null | grep -qE ':9090 |:11311 |:17777 ' && echo "a port is still busy: $(ss -ltn | grep -E ':9090 |:11311 |:17777 ' | awk '{print $4}' | tr '\n' ' ')" || echo "clone stopped"
