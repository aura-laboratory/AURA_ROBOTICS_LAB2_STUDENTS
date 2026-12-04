ARG ROS_BASE=ros:jazzy-ros-base@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6
FROM ${ROS_BASE}

# The ROS base image already contains Jazzy, colcon, the generators and NumPy.
# All extra packages come from the signed Ubuntu archive.
RUN --mount=type=secret,id=lab2_ca,mode=0444 \
    set -eu; \
    sed 's|http://|https://|g' /etc/apt/sources.list.d/ubuntu.sources > /tmp/ubuntu.sources; \
    set -- -o Dir::Etc::sourcelist=/tmp/ubuntu.sources -o Dir::Etc::sourceparts=-; \
    if [ -s /run/secrets/lab2_ca ]; then set -- "$@" -o Acquire::https::CAInfo=/run/secrets/lab2_ca; fi; \
    apt-get "$@" -o APT::Update::Error-Mode=any update; \
    apt-get "$@" install -y --no-install-recommends python3-matplotlib; \
    rm -rf /var/lib/apt/lists/* /tmp/ubuntu.sources

WORKDIR /opt/aura-lab2
COPY . src/aura_lab2_msgs/
RUN bash -ec 'source /opt/ros/jazzy/setup.bash && colcon build --base-paths src --packages-select aura_lab2_msgs'
