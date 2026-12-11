#!/usr/bin/env bash
# Make ~/px4_ws/src/px4_msgs match the message definitions of the firmware in $PX4_DIR (default ~/px4_ws/PX4-remora-wt, the REMORA firmware).
# The AAM fork can carry custom uORB messages, so stock px4_msgs may not match it.
# Rerun after switching firmware branches or changing messages, then rebuild px4_msgs.
#
# Usage: ~/px4_ws/src/px4-mpc/scripts/sync_px4_msgs.sh
set -euo pipefail

WS="$HOME/px4_ws"
FW="${PX4_DIR:-$WS/PX4-remora-wt}"
MSGS="$WS/src/px4_msgs"

if [ ! -d "$MSGS" ]; then
    git clone -q https://github.com/PX4/px4_msgs.git "$MSGS"
fi

rm -f "$MSGS"/msg/*.msg "$MSGS"/srv/*.srv
# Current (unversioned) messages, plus the latest version of versioned ones. Skip
# msg/px4_msgs_old and msg/translation_node, which belong to PX4's message translation node.
cp "$FW"/msg/*.msg "$FW"/msg/versioned/*.msg "$MSGS/msg/"
cp "$FW"/srv/*.srv "$MSGS/srv/"

echo "px4_msgs synced from $(git -C "$FW" rev-parse --abbrev-ref HEAD)@$(git -C "$FW" rev-parse --short HEAD):" \
     "$(ls "$MSGS"/msg/*.msg | wc -l) msgs, $(ls "$MSGS"/srv/*.srv | wc -l) srvs"
