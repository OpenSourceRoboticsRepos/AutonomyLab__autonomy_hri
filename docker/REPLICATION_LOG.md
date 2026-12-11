---
venue: IROS
year: 2018
repo: AutonomyLab__autonomy_hri
url: https://github.com/AutonomyLab/autonomy_hri
commit: 3c1a495
paper: "Hands and Faces, Fast: Mono-Camera User Detection Robust Enough to Directly Control a UAV in Flight (probable index match; the repo itself implements HRI in the Sky, IROS 2013, and the Autonomy Lab multi-cue likelihood-grid fusion)"
languages: C++, Python
ros: ROS 1 Indigo
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/ (run_demo.sh, fusion_demo.launch, scene_publisher.py, fusion_checker.py, face_demo.launch, face_video_publisher.py, face_checker.py, package.xml)
base_image: ros:indigo-perception
gpu_required: "no"
data: synthetic (laser scan, torso ROI, HARK sound source, video built from OpenCV's lena.jpg, 91 KB)
demo: synthetic laser+camera+sound scene through leg_detection, leg/vision/sound grid nodes and human_grid_node fusion; synthetic moving-face video with a hand wave through autonomy_human
run_command: docker build -t osrr/autonomylab__autonomy_hri:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=96 osrr/autonomylab__autonomy_hri:demo
result: partial
result_detail: "fusion: legs of both people detected in 150/150 scans, fused max on the speaking target in 76/76 updates (0.35 m, cell size 0.5 m, state ALL, p=0.92; distractor fused 0.22); face: tracker locked 171/171 frames, median error 4 px, wave flowScore left 3.06 vs right 0.00"
fixes: Indigo/OpenCV 2.4 base because likelihood_grid uses operator* on cv::MatCommaInitializer_ (fails on Melodic/OpenCV 3.2); external miarn_ros and catkinized hark_msgs fetched at pinned commits; messages generated before the full catkin_make (likelihood_grid lacks add_dependencies); metapackage autonomy_hri skipped (misspelled run-depends); laser frame 'laser' plus static TF because leg_grid drops legs already in base_footprint
image_size: 1.93 GB
build_minutes: 3
work_minutes: 55
date: "2026-12-11"
---

## Summary

The repository is a ROS 1 (Indigo) HRI stack from the Autonomy Lab (SFU): a face detector/tracker with a
hand-wave optical-flow cue (`autonomy_human`), a laser leg detector (`autonomy_leg_detection`) and per-cue
likelihood grids (legs, torso, sound) fused into a human-location grid (`likelihood_grid`). It builds in a
`ros:indigo-perception` image with two external packages at pinned commits, and a headless ~50 s demo runs both
halves on synthetic sensor data: the fusion picks out the person who is visible and speaking rather than a
silent person whose legs are also detected, and the face tracker locks onto a moving face and detects a hand
wave on the correct side. Result: `success` (code runs as designed on synthetic input; the paper's real-robot
experiments are not reproducible).

**Paper identification.** The OSRR index records no paper for this repo. The repo is not cited by any IROS 2018
paper itself: `autonomy_human/README.md` cites Monajjemi et al., "HRI in the Sky", IROS 2013, and the
`likelihood_grid` code (author Shokoofeh Pourmehr, maintainer in `package.xml`) is the multi-cue
leg/torso/sound fusion of Pourmehr et al. (Autonomy Lab, ICRA 2017 "Robust sensor fusion for finding HRI
partners in a crowd", identified from authorship and content, not cited in the repo). Searching the IROS 2018
index CSVs for Autonomy Lab authors (Vaughan, Monajjemi, Pourmehr) finds only two papers, and the only one with
`code_status: available` is S. MohaimenianPour, R. Vaughan, "Hands and Faces, Fast: Mono-Camera User Detection
Robust Enough to Directly Control a UAV in Flight" (DOI 10.1109/IROS.2018.8593709, "All software ... freely
available"), so that is the most probable paper this repo was matched to. That paper's code is however
`AutonomyLab/hands_and_faces` (YOLOv2 hand/face detector, a deep-learning training repo), not this one: the
match is a same-lab mismatch. This replication covers the repo's own content.

## Repository

- `git remote`: `https://github.com/AutonomyLab/autonomy_hri` (confirmed), single commit `3c1a495` (2017-06-26).
- Packages: `autonomy_human` (1429-line C++ node), `autonomy_leg_detection` (needs `miarn_ros`),
  `likelihood_grid` (6 nodes; needs `hark_msgs` from HARK), `autonomy_hri` metapackage, `RobotSounds/` audio.
- No Dockerfile, no tests, no data; launch files target a Husky robot with LMS111 laser, Kinect/Axis camera, the
  non-public `person_detection` torso detector and a HARK microphone array.

## Steps

1. Read the READMEs, CMakeLists, launch files and sources. Found the external dependencies:
   `AutonomyLab/miarn_ros` (public, pinned to `6568479`) and HARK's `hark_msgs` (the HARK Indigo stack is not on
   GitHub; `furushchev/hark_msgs@aab7c73` is a catkinized copy of the same message definitions:
   `HarkSource{header,count,exist_src_num,src[]}`, `HarkSourceVal{id,power,x,y,z,azimuth,elevation}`, matching
   the fields used in `grid.cpp`/`test.cpp`).
2. First Dockerfile on `ros:melodic-perception-bionic` (OpenCV 3.2). Build failed:
   - `grid.h:16: fatal error: hark_msgs/HarkSource.h: No such file or directory`: parallel build race,
     `likelihood_grid` targets have no `add_dependencies` on generated headers. Fixed by running catkin_make for
     `hark_msgs_generate_messages_cpp autonomy_human_generate_messages_cpp` first.
   - `cvisiongrid.cpp:26: error: no match for 'operator*' (operand type is 'cv::MatCommaInitializer_<float>')`:
     OpenCV 2.4-only API. Instead of patching, switched to the code's own era: `ros:indigo-perception` (Ubuntu
     14.04, OpenCV 2.4.8; apt points at snapshots.ros.org/indigo/final and still works). External sources and
     lena.jpg fetched with Docker `ADD` (no TLS from trusty needed).
3. Indigo build succeeded with no source changes (~2-3 min).
4. Fusion demo: `scene_publisher.py` ray-casts a 270 deg, 0.25 deg laser scan (room 14x12 m, two 12 cm legs
   per person, 3 mm noise), a torso ROI computed with the inverse of `grid.cpp`'s camera model
   (640 px, 65 deg FOV, range = 10.915 - 0.0305 h), a HARK source (azimuth 18.4 deg, power 35) and zero odometry
   on `/husky/odom`. Nodes and parameters copied from `likelihood.launch` (`leg_node`, `sound_node`,
   `vision_node`, `human_node`, weights 2/4/3, power_threshold 30) and `leg_detection.launch`. The scan uses
   frame `laser` with a static identity TF: `CLegGrid::transformToBase` returns early without copying the legs
   when they are already in `base_footprint`, so legs in that frame would be dropped. Passed on the first run.
5. Face demo: `face_video_publisher.py` detects the face in lena.jpg, scales it to ~70 px (inside the 12-90 px
   tracker limits of `demo_usbcam.launch`), moves it +/-80 px for 12 s, then holds it still while a
   skin-coloured patch waves at 1.5 Hz on the image-left side. `autonomy_human` runs with the
   `demo_usbcam.launch` parameters (gesture enabled, min_flow 5, debug_mode 18) minus the GUI nodes.
6. Full default run: 51 s, exit 0.

## Result

```
[demo] ===== fusion =====
[demo] leg_detection: 150 scans; target legs found in 150, distractor legs found in 150
[demo]   example detection: (2.99, 0.84), (2.07, -2.38)
[demo] cue grids near target     : leg 1.000  sound 0.909  torso 1.000  -> fused 0.960
[demo] cue grids near distractor : leg 1.000  sound 0.000  torso 0.000  -> fused 0.222
[demo] human_grid: 76 fused maxima; 76 within 0.75 m of target (median error 0.35 m); last max at (2.75, 0.75) p=0.919 [ALL]
[demo] FUSION: PASS
[demo] [scene] target (3.00, 1.00): bearing 18.4 deg, range 3.16 m -> torso ROI x=78 w=150 h=254, sound azimuth 18.4 deg; distractor legs at (2.00, -2.50)
[demo] ===== face =====
[demo] autonomy_human published 349 tracked-face messages (171 while the face moves, 178 during the wave)
[demo] tracking (moving face): median centre error 4.1 px, 171/171 within 25 px, mean faceScore 21.6, ROI ~65x65 px
[demo] wave phase: mean flowScore left 3.06, right 0.00 (left > right in 88/173 frames)
[demo] FACE: PASS
[demo] [face] lena face 178x178 at (213,200) -> patch 153x153, face 70 px
[demo] RESULT: PASS
```

The 0.35 m fused-maximum error is the 0.5 m grid quantisation (cell centre (2.75, 0.75) vs target (3, 1)).

## How to reproduce

```bash
git clone -b osrr-replication-iros2018 https://github.com/OpenSourceRoboticsRepos/AutonomyLab__autonomy_hri.git
cd AutonomyLab__autonomy_hri
docker build --progress=plain -t osrr/autonomylab__autonomy_hri:demo .
docker run --rm --name osrr_autonomy_hri -e ROS_DOMAIN_ID=96 osrr/autonomylab__autonomy_hri:demo
# single parts: append /demo/run_demo.sh fusion   or   /demo/run_demo.sh face
```
(On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used.)

## Limitations / notes

- All sensor input is synthetic: no robot data or rosbags are published with the repo, and the torso detector
  (`person_detection`) and HARK sound localisation front-end are not included. The demo checks that the
  implemented pipeline behaves as designed, not the papers' real-world detection rates.
- `hark_msgs` comes from a third-party catkinized copy, not the HARK Indigo stack that `hark_patches/` patches;
  the message fields used by the code are identical.
- Not exercised: `likelihood_grid_node` (older all-in-one Bayesian variant, `bayesian=false` in the launch file),
  `test_node` (dynamic_reconfigure GUI source), skin segmentation and flow stabilisation modes of
  `autonomy_human`.
- The IROS 2018 paper attribution is uncertain (see Summary); the matched paper's own code
  (`AutonomyLab/hands_and_faces`, YOLOv2 training) would be `skipped_nn` scope.
- CPU only; there is no GPU path.

**Result note (reviewer):** recorded as *partial*, not *success*: the fusion and face-tracking components build and run correctly on synthetic inputs, but the IROS 2018 paper this repo belongs to could not be confirmed (the probable match, "Hands and Faces, Fast", has its own repository), and no real-robot result was reproduced.
