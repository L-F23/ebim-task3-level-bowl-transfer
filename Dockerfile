# syntax=docker/dockerfile:1.7

ARG ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:5.1.0
ARG ROS_IMAGE=ros:jazzy-ros-base

FROM scratch AS benchmark

# Carry the minimal baseline runtime in the build context, then apply the
# audited Task 3 changes. No mutable branch or build-time source download is
# involved.
COPY src/runtime/ /workspace/EBiM_Challenge/
COPY src/overlay/ /workspace/EBiM_Challenge/


FROM ${ISAAC_SIM_IMAGE} AS simulator

USER root
RUN apt-get update && \
    apt-get install -y --no-install-recommends libdbus-1-3 && \
    rm -rf /var/lib/apt/lists/*

COPY --from=benchmark /workspace/EBiM_Challenge /workspace/EBiM_Challenge
COPY bin/run_simulator.sh /opt/ebim-task3/run_simulator.sh
RUN chmod 0755 /opt/ebim-task3/run_simulator.sh

ENV ACCEPT_EULA=Y \
    PRIVACY_CONSENT=Y \
    OMNI_KIT_ALLOW_ROOT=1 \
    HOME=/root \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/lib

WORKDIR /workspace/EBiM_Challenge
ENTRYPOINT ["/opt/ebim-task3/run_simulator.sh"]


FROM ${ROS_IMAGE} AS policy

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3-numpy \
        ros-jazzy-geometry-msgs \
        ros-jazzy-nav-msgs \
        ros-jazzy-sensor-msgs && \
    rm -rf /var/lib/apt/lists/*

COPY --from=benchmark \
    /workspace/EBiM_Challenge/task1_isaacsim/scripts \
    /workspace/EBiM_Challenge/task1_isaacsim/scripts
COPY --from=benchmark \
    /workspace/EBiM_Challenge/task3_isaacsim/scripts/run_complete_task3_policy.py \
    /workspace/EBiM_Challenge/task3_isaacsim/scripts/run_complete_task3_policy.py
COPY --from=benchmark \
    /workspace/EBiM_Challenge/task3_isaacsim/collected_data/adapted_policy \
    /workspace/EBiM_Challenge/task3_isaacsim/collected_data/adapted_policy
COPY bin/run_policy.sh /opt/ebim-task3/run_policy.sh
RUN chmod 0755 /opt/ebim-task3/run_policy.sh

ENV ROS_DISTRO=jazzy \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    PYTHONPATH=/workspace/EBiM_Challenge/task1_isaacsim/scripts

WORKDIR /workspace/EBiM_Challenge
ENTRYPOINT ["/opt/ebim-task3/run_policy.sh"]


FROM ${ROS_IMAGE} AS browser

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-jazzy-geometry-msgs \
        ros-jazzy-sensor-msgs && \
    rm -rf /var/lib/apt/lists/*

COPY --from=benchmark \
    /workspace/EBiM_Challenge/task1_isaacsim/services/browser_controller \
    /workspace/EBiM_Challenge/task1_isaacsim/services/browser_controller
COPY --from=benchmark \
    /workspace/EBiM_Challenge/task1_isaacsim/scripts \
    /workspace/EBiM_Challenge/task1_isaacsim/scripts

ENV ROS_DISTRO=jazzy \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    PYTHONPATH=/workspace/EBiM_Challenge/task1_isaacsim/scripts

EXPOSE 8090
WORKDIR /workspace/EBiM_Challenge
ENTRYPOINT ["bash", "-lc"]
CMD ["source /opt/ros/jazzy/setup.bash && exec python3 task1_isaacsim/services/browser_controller/app.py --host 0.0.0.0 --port ${BROWSER_PORT:-8090} --publish-rate 60.0"]
