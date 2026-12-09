# autonomy_hri (Pourmehr et al., "Robust sensor fusion for finding HRI partners
# in a crowd", ICRA 2017) -- ROS Indigo catkin workspace + headless synthetic demo.
#
# Build:   docker build -t osrr/autonomylab__autonomy_hri:demo .
#
# Run the headless demo (synthetic leg/torso/sound detections -> the authors'
# leg/vision/sound/human grid nodes; scores Experiment A/B-like scenarios and
# robustness to missing / false detections; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=423 osrr/autonomylab__autonomy_hri:demo
#
# Other entry points:
#          docker run --rm -it osrr/autonomylab__autonomy_hri:demo bash
#          # inside: roslaunch /catkin_ws/src/autonomy_hri/docker/demo.launch   (fusion nodes only)
#          # the authors' interactive test publisher: rosrun likelihood_grid test_node
#
# ROS 1 master port = 11300 + ROS_DOMAIN_ID (default 11723) so parallel runs do not clash.
#
# likelihood_grid's CMakeLists lacks add_dependencies on the generated message
# headers, so the message targets are built first (otherwise a parallel build
# fails with "hark_msgs/HarkSource.h: No such file or directory").
# Notes: autonomy_leg_detection is skipped (CATKIN_IGNORE): the upstream package
# has no source file (src/leg_detection.cpp missing) and depends on the
# unpublished miarn_ros. hark_msgs comes from HRI-JP's hark-ros-stacks-indigo deb
# (msg files only) with the authors' hark_patches fix applied (docker/hark_msgs).

FROM ros:indigo-perception

SHELL ["/bin/bash", "-c"]

# hark_msgs .msg/.srv files from the HARK apt archive (trusty, 2.3.0, ~200 kB).
ADD http://archive.hark.jp/harkrepos/dists/trusty/non-free/binary-amd64/hark-ros-stacks-indigo_2.3.0_amd64.deb /tmp/hark.deb

COPY . /catkin_ws/src/autonomy_hri

RUN mkdir -p /tmp/hark && dpkg-deb -x /tmp/hark.deb /tmp/hark \
    && mkdir -p /catkin_ws/src/hark_msgs \
    && cp /catkin_ws/src/autonomy_hri/docker/hark_msgs/CMakeLists.txt /catkin_ws/src/autonomy_hri/docker/hark_msgs/package.xml /catkin_ws/src/hark_msgs/ \
    && cp -r /tmp/hark/opt/ros/indigo/stacks/share/hark_msgs/msg /tmp/hark/opt/ros/indigo/stacks/share/hark_msgs/srv /catkin_ws/src/hark_msgs/ \
    && rm -rf /tmp/hark /tmp/hark.deb \
    && touch /catkin_ws/src/autonomy_hri/autonomy_leg_detection/CATKIN_IGNORE \
             /catkin_ws/src/autonomy_hri/docker/CATKIN_IGNORE

RUN source /opt/ros/indigo/setup.bash && cd /catkin_ws \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release hark_msgs_generate_messages_cpp autonomy_human_generate_messages_cpp likelihood_grid_gencfg \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release

ENV ROS_DOMAIN_ID=423
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/catkin_ws/src/autonomy_hri/docker/run_demo.sh"]
