# pbal: contact configuration regulation estimator (Taylor, Doshi, Rodriguez, IROS 2023).
# Headless, CPU-only replay of the paper's ablation (Table I: V only / K+V / K only RMSE)
# on the authors' recorded experiments (Dropbox, ~101 MB, fetched at build time).
#
# Build:  docker build -t osrr/mcubelab__pbal:demo .
# Run:    docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mcubelab__pbal:demo
#         (one trial only: -e DEMO_TRIALS=object_corner; seed of the random vision shape
#          prior: -e PBAL_SEED=<int>, default 0, or none = unseeded as upstream)
# Shell:  docker run --rm -it osrr/mcubelab__pbal:demo bash
#
# ROS Noetic is only needed for `import rospy` at module level in some nodes; the replay
# uses ros_manager(load_mode=True) and never contacts a ROS master.
FROM ros:noetic-ros-core-focal

ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip curl ca-certificates libgl1 libglib2.0-0 \
        build-essential cmake ros-noetic-catkin ros-noetic-message-generation \
        ros-noetic-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
        numpy==1.24.4 scipy==1.10.1 matplotlib==3.7.5 cvxopt==1.3.2 \
        opencv-python-headless==4.8.1.78 gtsam==4.2

COPY docker/fetch_data.sh /opt/pbal/docker/fetch_data.sh
RUN /opt/pbal/docker/fetch_data.sh /data/IROS_ablation_data && chmod -R a+rX /data

COPY . /opt/pbal
# The pbal/msg messages are imported by Helpers/pbal_msg_helper.py: build them with catkin
# (at most 3 parallel jobs) and source the workspace in the entrypoint.
RUN mkdir -p /opt/ws/src && ln -s /opt/pbal /opt/ws/src/pbal \
    && . /opt/ros/noetic/setup.sh && cd /opt/ws && catkin_make -j3 \
    && printf '#!/bin/bash\nsource /opt/ws/devel/setup.bash\nexec "$@"\n' > /opt/entrypoint.sh \
    && chmod +x /opt/entrypoint.sh
RUN useradd -m -u 1000 pbal
USER pbal
ENV PBAL_ROOT=/opt/pbal PBAL_DATA=/data/IROS_ablation_data
WORKDIR /opt/pbal
ENTRYPOINT ["/opt/entrypoint.sh"]
CMD ["/opt/pbal/docker/run_demo.sh"]
