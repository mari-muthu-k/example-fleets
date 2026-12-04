# Shared image for the Gazebo simulator and both robots.
# desktop-full ships Gazebo but NOT the navigation stack, so it is added here and the
# workspace is pre-built into the image.
FROM osrf/ros:noetic-desktop-full
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-yaml \
        ros-noetic-navigation \
        ros-noetic-dwa-local-planner \
    && rm -rf /var/lib/apt/lists/*
# Our packages. They are also bind-mounted at runtime (docker-compose.yaml), so launch,
# config, URDF and map edits apply without rebuilding the image.
COPY src /root/catkin_ws/src
WORKDIR /root/catkin_ws
RUN source /opt/ros/noetic/setup.bash && catkin_make
RUN echo "source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc
