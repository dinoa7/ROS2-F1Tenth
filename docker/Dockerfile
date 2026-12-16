# F1TENTH racing stack on ROS 2 Humble with the f1tenth_gym_ros simulator.
#
# Targets:
#   headless  simulator bridge + this workspace, no GUI. Used by CI and tests.
#   desktop   adds RViz and the map server for the noVNC setup in compose.
#   train     adds Stable-Baselines3 and PyTorch, only needed to retrain the PPO driver.
#
# Build from the repository root:
#   docker build -f docker/Dockerfile --target headless -t f1tenth-stack .
ARG BASE_IMAGE=ros:humble
FROM ${BASE_IMAGE} AS headless

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Simulator sources are pinned so a rebuild next year gives the same sim.
ARG F1TENTH_GYM_REF=4fdb9c7e6fb7c701290f4dc18377d07c1681724f
ARG F1TENTH_GYM_ROS_REF=883394df0964c555ee05bea69c3002daf6f2d405

RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        python3-pip \
        python3-pytest \
        ros-humble-ackermann-msgs \
    && rm -rf /var/lib/apt/lists/*

# f1tenth_gym (physics + lidar simulation) and the bridge's Python dependency.
RUN git clone https://github.com/f1tenth/f1tenth_gym /opt/f1tenth_gym \
    && git -C /opt/f1tenth_gym checkout ${F1TENTH_GYM_REF} \
    && pip3 install --no-cache-dir -e /opt/f1tenth_gym \
    && pip3 install --no-cache-dir transforms3d

# The workspace lives at /sim_ws because f1tenth_gym_ros hard-codes its map
# path as /sim_ws/src/f1tenth_gym_ros/maps/levine.
WORKDIR /sim_ws
RUN git clone https://github.com/f1tenth/f1tenth_gym_ros src/f1tenth_gym_ros \
    && git -C src/f1tenth_gym_ros checkout ${F1TENTH_GYM_ROS_REF}

COPY src /sim_ws/src/f1tenth_stack
RUN source /opt/ros/humble/setup.bash \
    && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY docker/entrypoint.sh docker/run_tests.sh /
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

FROM headless AS desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-rviz2 \
        ros-humble-xacro \
        ros-humble-joint-state-publisher \
        ros-humble-robot-state-publisher \
        ros-humble-nav2-map-server \
        ros-humble-nav2-lifecycle-manager \
        ros-humble-teleop-twist-keyboard \
        tmux \
    && rm -rf /var/lib/apt/lists/*

# --- train: everything in headless plus the reinforcement learning libraries.
# Driving with the trained policy does not need these (it runs on NumPy), so
# they stay out of the other images. numpy is held at the version f1tenth_gym
# was installed with.
FROM headless AS train
RUN pip3 freeze | grep -i '^numpy==' > /tmp/constraints.txt \
    && pip3 install --no-cache-dir -c /tmp/constraints.txt "stable-baselines3>=2.3,<2.5"
