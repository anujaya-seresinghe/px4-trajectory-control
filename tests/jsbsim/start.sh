#!/bin/bash
# Runs in the px4_jsbsim container: JSBSim bridge, PX4, and the MAVLink instance for the ROS 2 mode.
mkdir -p /log

# Speed factor 0: main.cpp does the real-time pacing (the bridge's own pacing runs slow)
HEADLESS=1 PX4_SIM_SPEED_FACTOR=0 "$PX4_BUILD/build_jsbsim_bridge/jsbsim_bridge" rascal \
  -s "$BRIDGE/scene/sea_level.xml" > /log/bridge.log 2>&1 &

(
  until grep -q "Ready for takeoff" /log/px4.log 2>/dev/null; do sleep 1; done
  "$PX4_BUILD/bin/px4-mavlink" start -u 14591 -o 14590 -r 4000000 -m minimal -f
) > /log/mavlink.log 2>&1 &

# Runtime parameters: there is no ground station or RC transmitter in this test
cd "$PX4_BUILD" || exit 1
export PX4_SIM_MODEL=jsbsim_rascal PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_MIS_TAKEOFF_ALT=80
exec ./bin/px4 -d > /log/px4.log 2>&1
