# CLAUDE.md

## What this is

AutonomyLab (Simon Fraser University) HRI repository: ROS 1 catkin packages for finding and engaging a human
partner with several sensing cues. Single upstream commit `3c1a495` (2017-06-26, "used astyle to beatify the
source code"), developed on ROS Indigo / OpenCV 2.4.

- `autonomy_human/` - OpenCV Haar-cascade face detector + 6-state Kalman face tracker with a "face score",
  Farneback optical flow in two regions beside the tracked face (hand-wave cue, optional median-flow ego-motion
  cancellation), optional probabilistic skin segmentation. Code of Monajjemi et al., "HRI in the Sky", IROS 2013
  (cited in `autonomy_human/README.md`). Messages `human.msg`, `raw_detections.msg`.
- `autonomy_leg_detection/` - 2D-laser leg detector (`leg_detection` node) on top of the external
  `AutonomyLab/miarn_ros` library (segmentation, arc fitting, leg/person tracker) plus a leg-pair pattern search.
  Publishes `legs` (`geometry_msgs/PoseArray`, laser frame).
- `likelihood_grid/` - polar/cartesian likelihood grids (40x40 cells, 0.5 m) per cue, each a Bayesian occupancy
  filter with a motion model from odometry: `leg_grid_node` (legs + KF tracking), `vision_grid_node` (torso ROIs
  from a 640 px / 65 deg camera; range from ROI height), `sound_grid_node` (HARK `HarkSource` azimuths, front/back
  mirrored), and `human_grid_node`, which fuses the three `*/probability` grids with weights (leg 2, sound 4,
  torso 3), publishes `human/grid`, `human/maximum_probability`, and prints the fused state
  (`* ALL :) *`, `* LEG + TORSO *`, ...). `likelihood_grid_node` is the older all-in-one variant; `test_node`
  publishes dynamic_reconfigure-driven fake cues. `hark_patches/` patches the HARK Indigo `hark_msgs` stack.
- `autonomy_hri/` - metapackage (run-depends on misspelled/nonexistent `likelihhood_grid`,
  `cartesian_likelihhood_field`).
- `RobotSounds/` - robot sound effects (not used by code).

## Build (upstream)

catkin workspace with ROS Indigo, `hark_msgs` (HARK) and `miarn_ros` in the same workspace. The
`likelihood_grid` targets lack `add_dependencies` on generated message headers (parallel builds race).
OpenCV-2.4-only API (`*(cv::Mat_<float>(2,2) << ...)`) prevents building on OpenCV 3 (Melodic).

## Run (upstream)

`likelihood_grid/launch/likelihood.launch` (with `demo.launch`, `pc-demo.launch`, `robot_demo.launch`) needs a
Husky robot, LMS111 laser, Kinect/Axis camera + `person_detection` package (not public here), HARK microphone
array; `autonomy_human/launch/demo_usbcam.launch` needs a USB camera and GUI (`image_view`).

## Docker (replication)

- `Dockerfile` (root): `ros:indigo-perception`; fetches `miarn_ros@6568479`, `furushchev/hark_msgs@aab7c73`
  (catkin HARK message definitions) and OpenCV's `lena.jpg`; builds `autonomy_human`,
  `autonomy_leg_detection`, `likelihood_grid` with catkin_make (messages first).
- `docker/demo/run_demo.sh [all|fusion|face]` (default CMD), prints `[demo] RESULT: PASS|FAIL`:
  - `fusion_demo.launch`: `scene_publisher.py` synthesises a laser scan (room + legs of a target at (3,1) and a
    silent distractor at (2,-2.5)), a torso ROI and a HARK source for the target, zero odometry;
    leg_detection -> leg/sound/vision grid nodes -> human_grid_node; `fusion_checker.py` checks both people's legs
    are detected and the fused maximum is on the target.
  - `face_demo.launch`: `face_video_publisher.py` (moving lena face, then a waving skin patch on the left) ->
    autonomy_human (demo_usbcam parameters); `face_checker.py` checks tracking error and left/right flow scores.
- `docker/demo/package.xml` only makes `/demo` a ROS package (`autonomy_hri_demo`) for roslaunch.

```bash
docker build --progress=plain -t osrr/autonomylab__autonomy_hri:demo .
docker run --rm --name osrr_autonomy_hri -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=96 osrr/autonomylab__autonomy_hri:demo
```
ROS 1: each container runs its own master on port 11311+ROS_DOMAIN_ID.
