# Minimal catkin wrapper for HARK's hark_msgs (replication).
# The msg/srv files are extracted at image build time from HRI-JP's
# hark-ros-stacks-indigo 2.3.0 .deb (archive.hark.jp). That deb ships hark_msgs
# without a hark_msgsConfig.cmake (catkin_package() commented out), which is
# what the authors' likelihood_grid/hark_patches/*.diff fixes; this file applies
# the same fix (catkin_package + message_generation/std_msgs deps).
cmake_minimum_required(VERSION 2.8.3)
project(hark_msgs)
find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)
file(GLOB MSGS RELATIVE ${PROJECT_SOURCE_DIR}/msg ${PROJECT_SOURCE_DIR}/msg/*.msg)
file(GLOB SRVS RELATIVE ${PROJECT_SOURCE_DIR}/srv ${PROJECT_SOURCE_DIR}/srv/*.srv)
add_message_files(FILES ${MSGS})
add_service_files(FILES ${SRVS})
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
