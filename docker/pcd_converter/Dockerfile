FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]

# Minimal dependencies for pickit_camera_msgs and pcd_converter (zivid_to_simulated_camera).
# Excludes heavy unused packages (ros-jazzy-pcl-ros, open3d, rmw_cyclonedds_cpp).
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-message-filters \
    ros-jazzy-ros2cli \
    ros-jazzy-ros2launch \
    ros-jazzy-sensor-msgs \
    ros-jazzy-sensor-msgs-py \
    python3-colcon-common-extensions \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/jazzy/setup.bash \
    && command -v ros2

# Build Pickit virtual-camera message package
WORKDIR /ros2_ws
COPY pickit-sim-camera-bridge/ros2_src src/

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build

# Source underlay and message workspace for interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> ~/.bashrc

WORKDIR /workspace

CMD ["bash"]
