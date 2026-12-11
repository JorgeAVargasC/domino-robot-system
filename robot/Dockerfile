# ROS 2 Jazzy + driver UR + MoveIt 2 + RViz + rosbridge. ur_rtde: lectura de la RG2 (rg2_driver).
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ur \
        ros-jazzy-moveit \
        ros-jazzy-rosbridge-suite \
        ros-jazzy-rviz2 \
        ros-jazzy-xacro \
        python3-colcon-common-extensions \
        python3-pip \
        libgl1-mesa-dri \
        cmake libboost-all-dev python3-dev \
    && pip install --break-system-packages ur_rtde \
    && rm -rf /var/lib/apt/lists/*

# Corre cualquier comando con ROS y el workspace cargados
COPY with-ros.sh /usr/local/bin/with-ros
RUN chmod +x /usr/local/bin/with-ros
ENTRYPOINT ["with-ros"]
