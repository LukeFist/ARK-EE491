#!/bin/sh
# Starts, stops or checks the whole ARK system on this rover:
# CLDP, the vision viewer, the helm (Navigation) and the mock AIS traffic.
#
#   ~/start_ark.sh start [HMI_LAPTOP_IP]   start everything
#   ~/start_ark.sh restart [HMI_LAPTOP_IP] start everything fresh
#   ~/start_ark.sh status                  what is running
#   ~/start_ark.sh stop                    stop everything
#
# HMI_LAPTOP_IP is the laptop running the HMI. Over ssh it defaults to the
# laptop you connected from, so you can leave it out.
# INDOOR=1 ~/start_ark.sh start runs only the helm and the viewer (no GPS).
# Logs go in ~/demo_run. All the settings are listed at the top of
# ~/arknav/deploy/demo_rover.sh.
#
# Where the code lives:
#   Navigation  ~/arknav
#   CLDP        ~/ARK-EE491  (clone of github.com/LukeFist/ARK-EE491)
#   Vision      /srv/ark/vision
export ARKNAV="$HOME/arknav"
export CLDP_DIR="$HOME/ARK-EE491"
export VISION_DIR="/srv/ark/vision"
exec sh "$ARKNAV/deploy/demo_rover.sh" "$@"
