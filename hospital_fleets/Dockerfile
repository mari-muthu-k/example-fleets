# Shared image for the Gazebo simulator and every robot container.
# desktop-full ships Gazebo but NOT the navigation stack or the AWS hospital world,
# so both are added here and the workspace is pre-built into the image.
FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        python3-pip \
        ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
        ros-jazzy-dwb-core \
        ros-jazzy-rmw-zenoh-cpp \
        ros-jazzy-rmf-traffic-ros2 ros-jazzy-rmf-task-ros2 \
        ros-jazzy-rmf-fleet-adapter ros-jazzy-rmf-demos-fleet-adapter \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/catkin_ws/src

# AWS RoboMaker hospital world (ROS 1 branch) + its Gazebo Fuel furniture models
# doctor-ros: removed the git clone of a vendored package, fleet.repos provides it (vcs import)

# Our package. It is also bind-mounted at runtime (docker-compose.yaml), so launch,
# config, URDF and map edits apply without rebuilding the image.
COPY src/hospital_fleets /root/catkin_ws/src/hospital_fleets

WORKDIR /root/catkin_ws
# doctor-ros: fetch the vendored packages listed in fleet.repos so that colcon builds them
COPY fleet.repos fleet.repos
RUN apt-get update \
    && apt-get install -y --no-install-recommends git python3-vcstool \
    && rm -rf /var/lib/apt/lists/* \
    && vcs import src < fleet.repos

# Jazzy has no gazebo_ros (Gazebo Classic); the world only installs models/worlds, so drop it
ENV PIP_BREAK_SYSTEM_PACKAGES=1
RUN sed -i '/gazebo_ros/d' src/aws_robomaker_hospital_world/CMakeLists.txt \
    && sed -i -e '/<exec_depend>gazebo/d' -e '/<gazebo_ros /d' src/aws_robomaker_hospital_world/package.xml

RUN source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

RUN echo "source /root/catkin_ws/install/setup.bash" >> /root/.bashrc

# Gazebo GUI opens looking straight down at the corridor (0, -14.6)
RUN f=$(find /opt/ros/jazzy -path '*gz-sim8/gui/gui.config' | head -1) \
    && grep -q '<camera_pose>' "$f" \
    && sed 's#<camera_pose>[^<]*</camera_pose>#<camera_pose>0 -14.6 9 0 1.5697 0</camera_pose>#' "$f" > /root/gui_corridor.config