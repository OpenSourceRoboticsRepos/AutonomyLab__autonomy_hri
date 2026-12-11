# AutonomyLab autonomy_hri (Autonomy Lab, Simon Fraser University), ROS 1 catkin packages for
# multi-modal human detection for HRI:
#   - autonomy_human:          OpenCV Haar face detector + Kalman face tracker + stabilised optical-flow
#                              hand-wave cue (Monajjemi et al., "HRI in the Sky", IROS 2013)
#   - autonomy_leg_detection:  laser leg detector built on AutonomyLab/miarn_ros
#   - likelihood_grid:         polar likelihood grids for leg / torso (vision) / sound (HARK) cues and
#                              their weighted fusion into a human-location grid (Pourmehr et al.)
# ROS 1 Indigo (Ubuntu 14.04, OpenCV 2.4.8), the code's own era (it uses OpenCV-2.4-only API such as
# operator* on cv::MatCommaInitializer_, and patches the HARK Indigo stack); CPU only.
#
# External ROS packages that are not in the repo are fetched at pinned commits:
#   AutonomyLab/miarn_ros @ 6568479 (leg detection library), furushchev/hark_msgs @ aab7c73 (HARK
#   message definitions, catkinized; replaces the HARK hark_common_msgs stack the repo patches).
# The autonomy_hri metapackage is not built (it run-depends on misspelled/nonexistent packages).
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/autonomylab__autonomy_hri:demo .
#
# Demo (headless, ~60 s, synthetic sensors, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_autonomy_hri -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=96 \
#       osrr/autonomylab__autonomy_hri:demo
#   Part 1 (fusion): a synthetic 2D laser scan (two people's legs + room walls), a torso ROI and a HARK
#     sound source for ONE of them are fed to leg_detection -> leg/sound/vision grid nodes ->
#     human_grid_node; PASS if the fused maximum lies on the speaking, visible person (< 0.75 m) and
#     not on the silent distractor that the leg detector also sees.
#   Part 2 (face): a 640x480 video with a moving face (OpenCV lena.jpg crop) and a waving "hand"
#     patch on the face's left is fed to autonomy_human; PASS if the Kalman tracker locks onto the
#     face (ROI centre < 25 px from ground truth) and the left flow score exceeds the right one.
# Single parts:  ... osrr/autonomylab__autonomy_hri:demo /demo/run_demo.sh fusion|face
# Interactive:   docker run --rm -it -e NVIDIA_VISIBLE_DEVICES=void osrr/autonomylab__autonomy_hri:demo bash

FROM ros:indigo-perception

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates python-numpy \
        ros-indigo-tf ros-indigo-angles ros-indigo-dynamic-reconfigure \
        ros-indigo-nav-msgs ros-indigo-visualization-msgs ros-indigo-message-filters \
    && rm -rf /var/lib/apt/lists/*

# external ROS packages at pinned commits (fetched by the Docker daemon, no TLS from trusty needed)
ADD https://github.com/AutonomyLab/miarn_ros/archive/65684796460fc98c2b22d189049521ce9154e3e7.tar.gz /tmp/miarn_ros.tar.gz
ADD https://github.com/furushchev/hark_msgs/archive/aab7c739fc72254d6f03ac312bad7a1d7f5aa52b.tar.gz /tmp/hark_msgs.tar.gz
# sample face image for the autonomy_human demo (OpenCV 3.2.0 sample data)
ADD https://raw.githubusercontent.com/opencv/opencv/3.2.0/samples/data/lena.jpg /demo/data/lena.jpg
RUN mkdir -p /catkin_ws/src/miarn_ros /catkin_ws/src/hark_msgs \
 && tar xzf /tmp/miarn_ros.tar.gz -C /catkin_ws/src/miarn_ros --strip-components=1 \
 && tar xzf /tmp/hark_msgs.tar.gz -C /catkin_ws/src/hark_msgs --strip-components=1 \
 && rm /tmp/*.tar.gz && chmod 644 /demo/data/lena.jpg

COPY autonomy_human          /catkin_ws/src/autonomy_hri/autonomy_human
COPY autonomy_leg_detection  /catkin_ws/src/autonomy_hri/autonomy_leg_detection
COPY likelihood_grid         /catkin_ws/src/autonomy_hri/likelihood_grid

WORKDIR /catkin_ws
# likelihood_grid's targets lack add_dependencies on the generated hark_msgs/autonomy_human
# headers, so generate the messages first, then build everything
RUN source /opt/ros/indigo/setup.bash \
 && catkin_make -DCMAKE_BUILD_TYPE=Release hark_msgs_generate_messages_cpp autonomy_human_generate_messages_cpp \
 && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

COPY docker/demo/ /demo/
RUN chmod +x /demo/*.sh /demo/*.py

CMD ["/demo/run_demo.sh"]
