# Showcase simulation in a container: nothing is installed on the host except the image.
# Works on x86_64 and on Jetson (arm64, JetPack 6; GPU via --runtime nvidia).
FROM ros:humble-ros-base-jammy
ENV DEBIAN_FRONTEND=noninteractive
COPY packages.txt /tmp/packages.txt
RUN apt-get update \
 && grep -vE '^\s*(#|$)' /tmp/packages.txt | xargs apt-get install -y --no-install-recommends \
 && apt-get install -y --no-install-recommends libgl1 libegl1 libglvnd0 \
 && rm -rf /var/lib/apt/lists/*
ENV NVIDIA_DRIVER_CAPABILITIES=all
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc
WORKDIR /ws
