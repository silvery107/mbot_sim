# syntax=docker/dockerfile:1
#
# mbot_sim image: ROS 2 Jazzy, Gazebo Harmonic and the MBot workspace
# (DESIGN.md section 10). Multi-arch: works for linux/amd64 and linux/arm64.
#
# The build context is the directory that holds mbot_ros2_ws and mbot_sim:
#   cd <Codebase> && docker build -f mbot_sim/docker/Dockerfile -t mbot_sim:jazzy .
# docker/compose.yaml sets this up for you.
#
# Stages: sim-base (everything), vnc (optional noVNC desktop), sim (default target).

FROM ros:jazzy-ros-base AS sim-base

ARG USER_UID=1000
ARG USER_GID=1000

ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Runtime tools. Mesa provides software GL/EGL when there is no GPU.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-xacro \
      ros-jazzy-slam-toolbox \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-image-proc \
      ros-jazzy-apriltag-ros \
      ros-jazzy-camera-calibration \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-rviz2 \
      ros-jazzy-tf2-tools \
      ros-jazzy-rqt-image-view \
      x11-xserver-utils \
      libegl1 \
      libegl-mesa0 \
      libgl1-mesa-dri \
      mesa-utils \
      sudo \
 && rm -rf /var/lib/apt/lists/*

# Underlay /opt/mbot_ws. Package manifests come first so the rosdep layer
# stays cached while sources change. Robot-only drivers are not built.
WORKDIR /opt/mbot_ws
COPY mbot_ros2_ws/mbot_interfaces/package.xml    src/mbot_interfaces/
COPY mbot_ros2_ws/mbot_description/package.xml   src/mbot_description/
COPY mbot_ros2_ws/mbot_navigation/package.xml    src/mbot_navigation/
COPY mbot_ros2_ws/mbot_vision/package.xml        src/mbot_vision/
COPY mbot_sim/mbot_sim_gazebo/package.xml        src/mbot_sim/mbot_sim_gazebo/
COPY mbot_sim/mbot_sim_emulators/package.xml     src/mbot_sim/mbot_sim_emulators/
COPY mbot_sim/mbot_sim_tools/package.xml         src/mbot_sim/mbot_sim_tools/
RUN apt-get update \
 && rosdep update --rosdistro jazzy \
 && rosdep install -y --from-paths src --ignore-src --rosdistro jazzy \
      --skip-keys "sllidar_ros2 camera_ros libcamera" \
 && rm -rf /var/lib/apt/lists/*

COPY mbot_ros2_ws/mbot_interfaces    src/mbot_interfaces
COPY mbot_ros2_ws/mbot_description   src/mbot_description
COPY mbot_ros2_ws/mbot_navigation    src/mbot_navigation
COPY mbot_ros2_ws/mbot_vision        src/mbot_vision
COPY mbot_sim                        src/mbot_sim
RUN source /opt/ros/jazzy/setup.bash \
 && colcon build --merge-install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

# Non-root user. ros:jazzy (Ubuntu 24.04) ships a user "ubuntu" with uid 1000,
# so free the requested uid first and reuse an existing group with the gid.
RUN existing_user="$(id -nu "${USER_UID}" 2> /dev/null || true)" \
 && if [ -n "${existing_user}" ]; then userdel --remove "${existing_user}"; fi \
 && if ! getent group "${USER_GID}" > /dev/null; then groupadd --gid "${USER_GID}" mbot; fi \
 && useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home --shell /bin/bash mbot \
 && echo "mbot ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/mbot \
 && chmod 0440 /etc/sudoers.d/mbot \
 && mkdir -p /ws/src \
 && chown -R "${USER_UID}:${USER_GID}" /ws

# Create the directory first: COPY --chmod would also apply 0644 to a directory it creates.
RUN install -d -m 0755 /usr/local/share/mbot
COPY --chmod=0644 mbot_sim/docker/ros_env.sh    /usr/local/share/mbot/ros_env.sh
COPY --chmod=0755 mbot_sim/docker/entrypoint.sh /usr/local/bin/mbot_entrypoint.sh
# Interactive shells (docker exec, VS Code terminals) skip the entrypoint.
RUN echo "source /usr/local/share/mbot/ros_env.sh" >> /etc/bash.bashrc

# BASH_ENV also sources ROS in non-interactive shells (docker exec ... bash -c, scripts).
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    GZ_IP=127.0.0.1 \
    BASH_ENV=/usr/local/share/mbot/ros_env.sh

USER mbot
# rosdep keeps its cache per user, so initialise it for mbot too.
RUN rosdep update --rosdistro jazzy
WORKDIR /ws
ENTRYPOINT ["/usr/local/bin/mbot_entrypoint.sh"]
CMD ["bash"]


# Optional browser desktop (compose profile "vnc"): http://localhost:6080/vnc.html
FROM sim-base AS vnc

ARG DEBIAN_FRONTEND=noninteractive
USER root
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      xvfb \
      x11vnc \
      novnc \
      websockify \
      fluxbox \
      xterm \
 && rm -rf /var/lib/apt/lists/*
COPY --chmod=0755 mbot_sim/docker/vnc_start.sh /usr/local/bin/mbot_vnc_start.sh

USER mbot
ENV DISPLAY=:1
EXPOSE 6080
CMD ["/usr/local/bin/mbot_vnc_start.sh"]


FROM sim-base AS sim
