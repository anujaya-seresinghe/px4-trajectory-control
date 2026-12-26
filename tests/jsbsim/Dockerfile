# PX4 SITL with JSBSim (Rascal 110 fixed-wing) and controllable wind. PX4 itself is the one already built in the
# image of DockerfilePX4 and is not changed; only its JSBSim bridge (not built there) is added.
FROM trajectory-control-vtp-los-angle-px4_sitl

ARG JSBSIM_VERSION=1.3.3
ARG JSBSIM_BUILD=2002

RUN apt-get update && apt-get install -y --no-install-recommends libtinyxml-dev libboost-filesystem-dev \
    && for p in JSBSim JSBSim-devel; do \
         wget -q -O /tmp/$p.deb https://github.com/JSBSim-Team/jsbsim/releases/download/v${JSBSIM_VERSION}/${p}_${JSBSIM_VERSION}-${JSBSIM_BUILD}.jammy.amd64.deb || exit 1; \
       done \
    && apt-get install -y /tmp/JSBSim.deb /tmp/JSBSim-devel.deb \
    && rm -rf /tmp/*.deb /var/lib/apt/lists/*

ENV BRIDGE=/app/PX4-Autopilot/Tools/simulation/jsbsim/jsbsim_bridge
ENV PX4_BUILD=/app/PX4-Autopilot/build/px4_sitl_default

# main.cpp: the bridge's main loop plus wind control and a log of the true state.
# hil_gps_msg{}: the bridge leaves the GPS yaw uninitialised.
# GPS: 5 Hz as in PX4's other simulators; the bridge's 1 Hz is slower than any real autopilot GPS.
# Throttle: at least 0.05 % (0.5 W). JSBSim's electric motor gives power / RPM as torque, so throttle on a stopped
# propeller flips the aircraft over on the runway; a turning one behaves normally.
COPY main.cpp $BRIDGE/src/main.cpp
RUN sed -i 's/_update_rate = 1.0;/_update_rate = 5.0;/' $BRIDGE/src/sensor_gps_plugin.cpp \
    && grep -q '_update_rate = 5.0;' $BRIDGE/src/sensor_gps_plugin.cpp \
    && sed -i 's/mavlink_hil_gps_t hil_gps_msg;/mavlink_hil_gps_t hil_gps_msg{};/' $BRIDGE/src/mavlink_interface.cpp \
    && sed -i 's/^  string /  std::string /' $BRIDGE/include/actuator_plugin.h \
    && sed -i 's#^ *</channel>#<fcs_function name="Throttle idle"><function><max><value>0.0005</value><property>fcs/throttle-cmd-norm</property></max></function><clipto><min>0</min><max>1</max></clipto><output>fcs/throttle-pos-norm</output></fcs_function>\n&#' $BRIDGE/models/Rascal/Rascal110-JSBSim.xml \
    && [ "$(grep -c 'Throttle idle' $BRIDGE/models/Rascal/Rascal110-JSBSim.xml)" = 1 ] \
    && sed -i 's/-std=c++14/-std=c++17/' $BRIDGE/CMakeLists.txt \
    && cmake -S $BRIDGE -B $PX4_BUILD/build_jsbsim_bridge -DCMAKE_BUILD_TYPE=Release \
    && cmake --build $PX4_BUILD/build_jsbsim_bridge -j"$(nproc)"

# The same airfield at sea level: PX4's TECS starts its altitude reference near 0 m AMSL and ramps it at 5 m/s, so at
# the real 419 m it commands a descent for more than a minute after takeoff
RUN sed 's#> 419.2 </elevation>#> 0 </elevation>#' $BRIDGE/scene/LSZH.xml > $BRIDGE/scene/sea_level.xml \
    && grep -q '> 0 </elevation>' $BRIDGE/scene/sea_level.xml

COPY start.sh /start.sh
ENTRYPOINT ["/bin/bash", "/start.sh"]
