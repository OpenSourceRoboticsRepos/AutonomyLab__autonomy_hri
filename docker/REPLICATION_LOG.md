---
venue: ICRA
year: 2017
repo: AutonomyLab__autonomy_hri
url: https://github.com/AutonomyLab/autonomy_hri
commit: 3c1a495
paper: Robust sensor fusion for finding HRI partners in a crowd
languages: C++, Python
ros: ROS 1 Indigo
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/demo.launch, docker/scenario.py, docker/hark_msgs/CMakeLists.txt, docker/hark_msgs/package.xml
base_image: ros:indigo-perception
gpu_required: "no"
data: "synthetic (simulated leg/torso/sound detections); hark_msgs msg files from hark-ros-stacks-indigo 2.3.0 deb (200 kB)"
demo: "authors' leg/vision/sound/human grid nodes fed with simulated detections: paper Exp. A (8 people, 7 m semicircle), Exp. B (2 people, separation sweep, robot turning in place), plus missing/false-detection stress runs and single-cue baselines"
run_command: docker build -t osrr/autonomylab__autonomy_hri:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=423 osrr/autonomylab__autonomy_hri:demo
result: partial
result_detail: "fusion nodes build+run on Indigo; synthetic Exp. A 22/24 = 91.7% (paper 21/24 = 87.5%), Exp. B 100% for 1-12 m separation, 1/3 at 0.5 m (paper 0% at 1 m, 60% at 1.5 m, 100% at 2-11 m, 60% at 12 m); missing/false-detection stress 5/6 and 5/6 vs best single cue 3/6; real-robot exps C/D, detectors and bags not available"
fixes: hark_msgs rebuilt from HARK deb msg files with the authors' hark_patches fix (catkin_package); autonomy_leg_detection CATKIN_IGNOREd (no source, needs unpublished miarn_ros); message targets built before the rest (missing add_dependencies); legs published in a laser frame with static TF (base_footprint legs abort leg_grid_node via ROS_ASSERT); external detectors/HARK/bags replaced by a synthetic driver
image_size: 2.11 GB
build_minutes: 0.5
work_minutes: 75
date: "2026-12-09"
---

## Summary

The repository (no README) is a ROS Indigo catkin set: `likelihood_grid` (the paper's method: per-modality
evidence grids for legs, torso and sound, fused by weighted average in `human_grid_node`),
`autonomy_human` (face tracker + the `raw_detections` message), an empty `autonomy_leg_detection`, a
metapackage and robot sound files. With three Docker-side fixes it builds on `ros:indigo-perception`
in ~20 s: `hark_msgs` is recreated from the HARK 2.3.0 deb's msg files with the authors' own patch,
`autonomy_leg_detection` (no source, unpublished `miarn_ros` dependency) is skipped, and the message
targets are built first. The sensors, external detectors (`person_detection`, HARK, leg detector) and
the authors' bags are not available, so a synthetic driver publishes detections in the exact message
formats and scores the fused peak (`human/maximum_probability`) against the paper's experiments.
A run-time bug was found on the way: leg detections in `base_footprint` frame (as the authors' own
`test_node` publishes them) abort `leg_grid_node` on a `ROS_ASSERT`; publishing legs in a laser frame
with a static TF (as on the robot) avoids it.

Final run (18 min, `[demo] RESULT: PASS`): Experiment A (8 people on a 7 m semicircle, each distractor
showing a different subset of leg/torso/sound) 22/24 = 91.7 % correct vs 21/24 = 87.5 % in the paper,
with a median fused-peak error of 0.30 m (grid cell 0.5 m); torso-only / sound-only / legs-only
baselines manage 12, 6 and 1 of 24. Experiment B (two people at 7 m, robot rotating towards the
fused peak) succeeds 3/3 at every separation from 1 m to 12 m and 1/3 at 0.5 m; the paper reports
failures below 1.5 m and 60 % at 12 m (the latter due to approaching, which is not simulated).
Stress tests not quantified in the paper: with dropped detections 5/6, with false leg/torso/sound
detections 5/6, both better than any single cue (at most 3/6).

Result `partial`: the fusion code reproduces the qualitative and the simulable quantitative claims,
but only on synthetic detections whose noise models are my assumptions; the real-world experiments
(C: tag with five people, D: user study with 34 participants) and the detectors themselves cannot be
run.

## Repository

- HEAD `3c1a495` (2017-06-26, "used astyle to beautify the source code"). No top-level README, no
  license file at top level; `autonomy_human/README.md` documents only the face tracker (from the
  IROS'13 "HRI in the sky" paper).
- `likelihood_grid/`: `leg_grid_node`, `vision_grid_node`, `sound_grid_node`, `human_grid_node`
  (+ the older single-node `likelihood_grid_node` and a dynamic_reconfigure `test_node`).
  `launch/likelihood.launch` is the real entry point; it includes `autonomy_leg_detection` and
  `person_detection` launch files that do not exist in the repo. `pc-demo.launch` plays
  `/home/autolab/bags/oth_testing_july10/tag_with_robot.bag` (not public). `hark_patches/*.diff`
  patches HARK's `hark_msgs` (enable `catkin_package`, add message deps).
- `autonomy_leg_detection/`: only `CMakeLists.txt` + `package.xml`; `src/leg_detection.cpp` is
  missing and it depends on `miarn_ros` (not public).
- `autonomy_hri/` metapackage run-depends on `likelihhood_grid` and `cartesian_likelihhood_field`
  (typos / non-existent packages).
- Paper PDF obtained from the lab's site (autonomy.cs.sfu.ca/doc/pourmehr_icra17.pdf).

## Steps

1. Read all packages, launch files, the grid code (`grid.cpp`, `c*grid.cpp`) and the paper. Sensor
   inputs per node: `legs` (PoseArray, transformed to `base_footprint` via TF), `torso`
   (`autonomy_human/raw_detections`: ROI centre -> bearing with a 65 deg camera model, ROI height ->
   range `10.915 - 0.0305 h`), `sound` (`hark_msgs/HarkSource`: azimuth, power > 30, front/back mirror
   source, last sound latched 5 s), all synced with `husky/odom`. `human_grid_node` averages the
   three probability grids with weights L2/S4/T3 (from `likelihood.launch`) and publishes the peak;
   below threshold `(max weight + 0.01)/sum` the state resets ("NOT ENOUGH FEATURE").
2. `hark_msgs`: the HARK apt archive (archive.hark.jp) still serves trusty debs.
   `hark-ros-stacks-indigo_2.3.0` installs `hark_msgs` under `/opt/ros/indigo/stacks` *without* a
   `hark_msgsConfig.cmake` (its `catkin_package()` is commented out), which is exactly the 2018 error
   "Could not find the required component 'hark_msgs'". The Dockerfile ADDs the deb, extracts the 20
   msg + 1 srv files and builds them with `docker/hark_msgs/{CMakeLists.txt,package.xml}`, which apply
   the authors' `hark_patches` changes.
3. Dockerfile on `ros:indigo-perception` (all other deps are in the image; no apt needed).
   First build: `fatal error: hark_msgs/HarkSource.h: No such file or directory` in `likelihood_grid`
   with `-j3`: its CMakeLists lacks `add_dependencies(... ${catkin_EXPORTED_TARGETS})`. Fix: a first
   `catkin_make` of `hark_msgs_generate_messages_cpp autonomy_human_generate_messages_cpp
   likelihood_grid_gencfg`, then the full build. `autonomy_leg_detection` gets a `CATKIN_IGNORE`
   in the image. The metapackage's bogus run_depends do not break `catkin_make`. All 6
   `likelihood_grid` executables and `autonomy_human` build (g++ 4.8, Release; `likelihood_grid`
   forces `CMAKE_BUILD_TYPE Debug` itself).
4. `docker/demo.launch` = the fusion part of `likelihood.launch` (same remaps/params);
   `docker/scenario.py` = synthetic detectors + scoring; `docker/run_demo.sh` starts roscore on
   port 11723, the launch and the scenario.
   Synthetic models: legs = person position + N(0, 5 cm), 270 deg / 10 m laser; torso = ROI generated
   by inverting the code's camera model, range noise N(0, 0.3 m), bearing N(0, 1 deg), visible only
   inside the paper's 57 deg camera FOV; sound = HARK source at the person's bearing + N(0, 5 deg),
   power 35, 180 deg array, "occasional" calls (0.8 s every 2.5 s, random phase). Scoring follows the
   paper: a trial succeeds if the fused peak is closest to the interactor for more samples than to any
   other person in a 10 s window (peaks at the human grid's reset point count as "no person").
   Single-cue baselines take the argmax of `leg|torso|sound/probability`.
5. First full run (18 min): Exp. A 20/24, but legs-only baseline always 0 and
   `[FATAL] ASSERTION FAILED ... cleggrid.cpp line 144 cond = leg_msg->poses.size() ==
   base_footprint_legs_.poses.size()`. Cause: `CLegGrid::transformToBase()` returns `true` without
   copying when `frame_id == "base_footprint"`, so the assert fires and `leg_grid_node` aborts at the
   first non-empty leg message (`rosnode list` still lists it). The authors' `test_node` publishes
   legs in `base_footprint`, so their own test tool would crash it too; on the Husky the legs came in
   `front_laser`. Fix in Docker only: legs in frame `laser` + `tf2_ros static_transform_publisher
   base_footprint laser`; `run_demo.sh` now fails the run if any node logs FATAL. (This first run, with
   no leg evidence at all, is kept as `demo_full_static_run1.log` in the scratch dir.)
6. Exp. B with a static robot: for d >= 8 m both people are outside the camera FOV and nothing exceeds
   the fusion threshold (0/3). In the paper the robot sweeps when below threshold and servoes to the
   peak, and Exp. B lets it approach. Added a rotation-only version of the paper's attention control
   to the simulator (sweep 0.3 rad/s below threshold, else turn towards the peak, max 0.5 rad/s;
   detections are re-projected into the rotating robot frame and `husky/odom` carries the yaw rate);
   Exp. B success = favoured AND facing the interactor at the end (paper: "facing the correct person
   when it stopped"). Exp. A stays static as in the paper.
7. Second full run: Exp. A 23/24, Exp. B 100 % for 1.5-12 m, R1 5/6, R2 3/6. My initial PASS gate also
   required >= 80 % on the R1/R2 stress tests, which have no counterpart number in the paper; the gate
   was changed to the paper's numbers only (A >= 87.5 %, B = 100 % for 2-11 m) and R1/R2 are reported
   as information. Final run with the final image (below).

## Result

Final run, final image (host load before 1.01 0.80 2.27, after 0.18 0.23 0.87 on 16 cores; container
`--cpus=3`; wall time 18 min 6 s, dominated by 67 x (10 s window + 6 s reset gap)):

```
[demo] nodes: /human_grid_node /laser_tf /leg_grid_node /rosout /sound_grid_node /vision_grid_node
[A] trial  1 interactor=P2 feats=P0:- P1:LT P2:LTS P3:S P4:LS P5:TS P6:T P7:L -> favoured=P2 OK ...
...
[A] trial  7 interactor=P4 feats=P0:L P1:LS P2:TS P3:LT P4:LTS P5:- P6:S P7:T -> favoured=P3 FAIL err=0.41m counts=0,0,0,38,12,0,0,0
[A] trial 24 interactor=P5 feats=P0:LT P1:TS P2:LS P3:S P4:T P5:LTS P6:L P7:- -> favoured=P2 FAIL err=0.20m counts=0,0,48,0,0,1,0,0
[A] SUMMARY fused 22/24 (91.7 %), median peak-to-interactor error 0.30 m; single-cue baselines: legs 1, torso 12, sound 6 /24
[B d=0.5m] trial  1 interactor=P0 feats=P0:LTS P1:LT -> favoured=P1 FAIL err=0.27m counts=21,29 heading=-5deg facing=P1
[B d=12.0m] trial  2 interactor=P0 feats=P0:LTS P1:LT -> favoured=P0 OK   err=0.91m counts=45,0 heading=-37deg facing=P0
[demo] ===== summary (paper value in brackets) =====
[demo] Exp A  8-person semicircle @7 m: 22/24 = 91.7 %   [paper 21/24 = 87.5 %]
[demo] Exp B  success vs separation d: 0.5m 33%, 1.0m 100%, 1.5m 100%, 2.0m 100%, 3.0m 100%, 4.0m 100%, 6.0m 100%, 8.0m 100%, 10.0m 100%, 12.0m 100%   [paper 1 m 0 %, 1.5 m 60 %, 2-11 m 100 %, 12 m 60 %]
[demo] R1 missing detections: 5/6   R2 false detections: 5/6
[demo]   A              fused 22/24  legs-only  1  torso-only 12  sound-only  6  median err 0.30 m
[demo]   R1 missing     fused  5/ 6  legs-only  2  torso-only  3  sound-only  1  median err 0.31 m
[demo]   R2 false       fused  5/ 6  legs-only  0  torso-only  3  sound-only  0  median err 0.20 m
[demo] RESULT: PASS
[demo] nodes still alive at the end: /human_grid_node /laser_tf /leg_grid_node /rosout /sound_grid_node /vision_grid_node
[demo] grid node ERROR lines in log: 0
```

(After this run the only change was a cosmetic `%%` in the PASS-criterion print; a quick smoke run of the
rebuilt image passed.)

Run-to-run variation (same seed, but message timing is not deterministic): the second full run gave
A 23/24, B 1/3 at 0.5 m and at 1.0 m and 100 % from 1.5 m, R1 5/6, R2 3/6; the first run (leg node
crashed, no leg evidence) gave A 20/24 and static-robot B 0/3 for d >= 8 m.

| Paper claim | Here (synthetic) | Verdict |
|---|---|---|
| Exp. A: interactor picked in 21/24 trials (87.5 %) among 8 people at 7 m | 22/24 (91.7 %); 23/24 and 20/24 (no legs) in other runs; failures = an adjacent L+T or L+S distractor | consistent |
| Fusion beats single cues; ordering TLS > TS > LS > TL from weights S4/T3/L2 | fused 22/24 vs torso 12, sound 6, legs 1 | consistent |
| Exp. B: cannot separate people < 1.5 m apart (sound bearing uncertainty) | 1/3 at 0.5 m; 1.0 m 3/3 in this run, 1/3 in run 2 | roughly consistent (boundary ~0.5-1 m with my 5 deg sound noise) |
| Exp. B: 100 % for 2-11 m, 60 % at 12 m | 100 % at 2-12 m | consistent up to 11 m; 12 m drop came from approaching/sensor range, not simulated |
| Exp. B approach times (16-34 s) | not simulated (no translation) | not checkable |
| Robust to missing / false detections (qualitative) | 5/6 and 5/6 (run 2: 5/6, 3/6), always >= the best single cue | qualitatively consistent |
| Exp. C (tag, 18/20 interactions), Exp. D (user study, 85 %), HRI'15 demo | need the robot, sensors and people | not checkable |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/AutonomyLab__autonomy_hri.git
cd AutonomyLab__autonomy_hri
docker build -t osrr/autonomylab__autonomy_hri:demo .      # downloads the HARK deb (~200 kB)
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=423 osrr/autonomylab__autonomy_hri:demo   # ~18 min
# quick smoke run (~2 min):
docker run --rm -e EXP_A_TRIALS=4 -e EXP_B_REPEATS=1 -e EXP_B_DISTANCES=1,8 -e ROBUST_TRIALS=1 \
    osrr/autonomylab__autonomy_hri:demo
# interactive: fusion nodes only, feed your own detections / bag
docker run --rm -it osrr/autonomylab__autonomy_hri:demo bash
#   roscore -p 11723 & roslaunch /catkin_ws/src/autonomy_hri/docker/demo.launch
```

## Limitations / notes

- All inputs are synthetic; the detection noise, call pattern, false-positive rates and the
  rotation-only controller are my assumptions, so the agreement with Exp. A/B shows that the fusion
  code behaves as described, not that the full system reaches those numbers. The paper's Exp. A
  failures came from real ambient noise coinciding with a distractor, which the synthetic A run does not
  include (R2 does, and drops to ~50 %).
- Not runnable: the leg detector (source missing, `miarn_ros`), the HOG torso detector
  (`person_detection`, external), HARK itself (MUSIC on the Kinect array), `oth_behavior` (approach
  behaviour), the Husky/Kinect/LMS111 drivers and the recorded bags. `autonomy_human` (face tracker)
  builds but is not used by the fusion launch and was not exercised (needs a camera stream).
- Upstream defects found: missing `add_dependencies` (parallel build race), `leg_grid_node` aborts on
  legs in `base_footprint` (affects the authors' `test_node`), vision grid range capped at 7.0 m
  while the paper places people at 7 m and says torsos are detected up to 8 m, code camera model uses
  65 deg FOV vs 57 deg in the paper, sound latch is 5 s in code vs 2 s in the paper, the metapackage
  run_depends name non-existent packages.
- Timings in the log are wall-clock trial windows (10 s + 6 s reset gap per trial), not performance
  measurements; the nodes use < 1 core.

## Comparison with Try to Start It! (2018)

In Cervera's RA-L 2019 study (ref. [18]) autonomy_hri was listed with ROS / C++ and no OS or
dependency information (Table I), as one of two repositories with "absolutely no information at all",
in the "partial documentation" group of Fig. 5, and in Table V (ongoing work) with the build problem
"Could not find the required component 'hark_msgs'".

- Still occurring: there is still no README or install/run documentation; `hark_msgs` is still an
  undocumented external dependency, and the HARK package still ships it without a CMake config, so a
  plain build fails exactly as in 2018. Nothing in the repo changed since June 2017.
- Fixed (on our side, not upstream): the `hark_msgs` error is solvable because the HARK apt archive
  still serves the 2016 trusty debs and the repo's own `hark_patches` diff documents the needed change;
  with it and two more Docker-side workarounds the fusion packages build on `ros:indigo-perception`
  (the same base image the 2018 study used for Incremental_DuDe_ROS) and run.
- New: one package (`autonomy_leg_detection`) has no source at all and depends on an unpublished
  library; a parallel-build race; a run-time abort of `leg_grid_node` with base_footprint-framed legs;
  the experiment bags and the torso detector are not public, so evaluation requires synthetic input.
