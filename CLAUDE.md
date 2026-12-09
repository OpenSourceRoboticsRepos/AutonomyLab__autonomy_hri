# CLAUDE.md

## What this is

ROS 1 (Indigo, catkin) code for Pourmehr, Thomas, Bruce, Wawerla, Vaughan, "Robust sensor fusion
for finding HRI partners in a crowd", ICRA 2017 (SFU Autonomy Lab). A Husky robot fuses three
person cues -- laser leg detections (L), camera torso detections (T) and HARK microphone-array
sound directions (S) -- into robot-centric probabilistic evidence grids, takes their weighted
average (weights S=4, T=3, L=2) and drives to the peak. There is no top-level README.

## Layout

- `likelihood_grid/` -- the method. Nodes (all `src/*_node.cpp`, shared `grid.cpp` = `CGrid`):
  - `leg_grid_node` (`cleggrid.cpp`): sub `legs` (PoseArray, in a laser frame transformed by TF) + `husky/odom`;
    KF tracks -> `leg/probability`, `leg/grid`. Gotcha: legs with `frame_id: base_footprint` (as `test_node`
    publishes them) abort the node (`transformToBase` returns without copying, then `ROS_ASSERT` fires;
    the package forces `CMAKE_BUILD_TYPE Debug`, so asserts are always on).
  - `vision_grid_node` (`cvisiongrid.cpp`): sub `torso` (`autonomy_human/raw_detections`, ROIs in a 640 px image;
    angle from ROI centre, range from ROI height) synced with `husky/odom` -> `torso/probability`.
  - `sound_grid_node` (`csoundgrid.cpp`): sub `sound` (`hark_msgs/HarkSource`, azimuth + power > threshold),
    adds a front/back mirror source, latches the last sound 5 s -> `sound/probability`.
  - `human_grid_node` (`chumangrid.cpp`): weighted average of the three probability grids (40x40 cells,
    0.5 m) -> `human/grid`, `human/maximum_probability` (PointStamped, z = fused prob), state machine
    printing `* LEG + TORSO *`, `* ALL :) *` etc. Weights from params or `/weights` (Float32MultiArray L,S,T).
  - `likelihood_grid_node` (older single-node Bayesian variant, `bayesian:=false` in the launch file), `test_node`
    (dynamic_reconfigure publisher of fake legs/torso/sound, `cfg/Test.cfg`).
  - `launch/likelihood.launch` is the real entry point; it also includes `autonomy_leg_detection` and
    `person_detection` launch files (not available, see below). `pc-demo.launch` replays a private bag.
  - `hark_patches/*.diff`: the authors' patch to HARK's `hark_msgs` (enable `catkin_package`).
- `autonomy_human/` -- face tracker (OpenCV Haar + KF; from the IROS'13 "HRI in the sky" work) and the
  `human` / `raw_detections` messages used by the grids.
- `autonomy_leg_detection/` -- only `CMakeLists.txt`/`package.xml`: **no source** (`src/leg_detection.cpp`
  missing) and depends on the unpublished `miarn_ros`. Not buildable.
- `autonomy_hri/` -- metapackage (run_depends contain typos: `likelihhood_grid`, `cartesian_likelihhood_field`).
- `RobotSounds/` -- sound files played by the behaviour (not a package).

External, not in the repo: `hark_msgs` (HARK, HRI-JP), `person_detection` (HOG torso detector),
`miarn_ros`, `oth_behavior` (approach behaviour), the recorded bags.

## Build (native)

Ubuntu 14.04 + ROS Indigo. Put the repo and a `hark_msgs` package in a catkin workspace, add
`CATKIN_IGNORE` to `autonomy_leg_detection`, then build the message targets first (likelihood_grid lacks
`add_dependencies` on generated headers):

    catkin_make hark_msgs_generate_messages_cpp autonomy_human_generate_messages_cpp likelihood_grid_gencfg
    catkin_make

## Docker (replication)

Files added for the replication (upstream files untouched):

- `Dockerfile` -- `FROM ros:indigo-perception`; downloads `hark-ros-stacks-indigo_2.3.0_amd64.deb` from
  archive.hark.jp and repackages its `hark_msgs` msg/srv files with `docker/hark_msgs/` (CMakeLists/package.xml
  implementing the authors' hark patch); ignores `autonomy_leg_detection`; two-stage `catkin_make -j3`.
- `docker/entrypoint.sh` -- sources the workspace, `ROS_MASTER_URI` port = 11300 + `ROS_DOMAIN_ID` (default 423).
- `docker/demo.launch` -- the four grid nodes with the parameters/remaps of `likelihood.launch`, plus a
  static TF `base_footprint -> laser` (legs are published in `laser`).
- `docker/scenario.py` -- synthetic detector driver + scorer (Experiment A static robot; Experiment B with
  the robot rotating in place towards the fused peak / sweeping when below threshold; plus
  missing-/false-detection robustness runs, with single-cue baselines). Env knobs: `EXP_A_TRIALS`,
  `EXP_B_REPEATS`, `EXP_B_DISTANCES`, `ROBUST_TRIALS`, `TRIAL_SECONDS`, `GAP_SECONDS`, `SEED`.
- `docker/run_demo.sh` -- default command: roscore + launch + scenario; prints `[demo] RESULT: PASS|FAIL`.

    docker build -t osrr/autonomylab__autonomy_hri:demo .
    docker run --rm --cpus=3 -e ROS_DOMAIN_ID=423 osrr/autonomylab__autonomy_hri:demo     # ~18 min
    docker run --rm -e EXP_A_TRIALS=4 -e EXP_B_REPEATS=1 -e ROBUST_TRIALS=1 osrr/autonomylab__autonomy_hri:demo  # quick

CPU only; no GPU needed.
