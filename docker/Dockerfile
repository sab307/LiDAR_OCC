# One Dockerfile for both sides. Not built or run by the author of this
# repository's first version: treat it as a starting point.
#
#   docker build -f docker/Dockerfile --build-arg ROS_DISTRO=foxy   --build-arg SIDE=sender   -t pcstream-sender:foxy .
#   docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy  --build-arg SIDE=receiver -t pcstream-receiver:jazzy .
#
# SIDE=sender   supports ROS_DISTRO foxy | humble | jazzy
# SIDE=receiver supports ROS_DISTRO humble | jazzy
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG SIDE=receiver
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-pytest python3-yaml \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp iproute2 \
    && rm -rf /var/lib/apt/lists/*
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

WORKDIR /ws
COPY common/pcstream_core src/pcstream_core
COPY ${SIDE}/pcstream_${SIDE} src/pcstream_${SIDE}
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
