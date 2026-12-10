#!/usr/bin/env bash
# Micro XRCE-DDS Agent: bridges PX4's uxrce_dds_client (UDP 8888) to ROS 2 topics (/fmu/...).
# Built from source (v2.4.3) into ~/.local, no sudo needed.
"$HOME/.local/bin/MicroXRCEAgent" udp4 -p 8888
# Exit cleanly so Windows Terminal closes the tab after a stop.
exit 0
