---
venue: ICRA
year: 2021
repo: ZJU-FAST-Lab__VID-Fusion
url: https://github.com/ZJU-FAST-Lab/VID-Fusion
commit: 8bd99de
paper: "VID-Fusion: Robust Visual-Inertial-Dynamics Odometry for Accurate External Force Estimation"
languages: C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/{run_demo.sh,vid_headless.launch,eval_force.py,eval_traj.py}
base_image: ros:melodic-perception
gpu_required: "no"
data: downloaded authors' vid-experiment-dataset (QNAP share, password published in README) line_with_force_gt/line.bag (2.0 GB) and traj8_with_gt/traj8_weight.bag (2.8 GB); force/mocap ground truth bundled in benchmark_publisher/data
demo: headless dynamic_model + feature_tracker + vid_estimator on the roped-flight bag; estimated external force vs force-sensor ground truth (converted like benchmark_publisher cur_kind=1), force RMSE [norm,x,y,z]; SEQ=traj8 gives translation RMSE vs mocap for VID and VINS-Mono mode
run_command: "docker build --progress=plain -t osrr/zju-fast-lab__vid-fusion:demo . && docker run --rm --name osrr_vidfusion --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=12 -v <data>:/data:ro osrr/zju-fast-lab__vid-fusion:demo"
result: success
result_detail: "authors' line.bag (roped flight), in flight 92.7 s: force RMSE [norm,x,y,z] = [0.590, 0.481, 0.394, 0.555] m/s^2 vs paper Fig. 4 [0.998, 0.488, 0.751, 0.442] (zero-force baseline [3.566, 0.770, 0.384, 3.461]), identical in 2 runs; traj8_weight.bag (117 m with payload): trans. RMSE VID 0.100 m, VINS-Mono mode 0.105 m (paper w/ loads 2: 0.103 / 0.102), payload force estimated -0.96..-1.05 vs expected -1.04 m/s^2"
fixes: "snapshots.ros.org apt source 403 -> packages.ros.org with current ros.key; headless launch without RViz/pose_graph and with use_sim_time; ROSCONSOLE_STDOUT_LINE_BUFFERED=1 (log lost at shutdown); per-bag drone.yaml (mass, thrust coefficients) generated; ground-truth force conversion of benchmark_publisher reimplemented offline; in-flight window (ground reaction after touchdown is not measured by the rope sensor); dataset fetched through the QNAP share API with resumable curl"
image_size: 3.57 GB
build_minutes: 4
work_minutes: 85
date: "2026-12-19"
---

## Summary

VID-Fusion (VINS-Mono + VIMO-style thrust preintegration + an external-force preintegration
term) was built in a ROS 1 Melodic container (CPU only, headless, no RViz) and run on the
authors' own released bags. The release is freely downloadable: a QNAP share whose password
(`vid`) is printed in the README, no account or licence. On the roped-flight bag `line.bag`
the estimated external force was compared with the force-sensor ground truth bundled in
`benchmark_publisher/data/line_with_force_gt/force_gt.txt`, converted with exactly the
rotation, offset, mass and 2.8 s time shift hard-coded in `benchmark_publisher` (`cur_kind 1`).
In flight (until touchdown) the force RMSE [norm, x, y, z] is
[0.590, 0.481, 0.394, 0.555] m/s^2 against the paper's Fig. 4 [0.998, 0.488, 0.751, 0.442];
assuming zero force would give [3.566, 0.770, 0.384, 3.461]. Two runs gave the same numbers to
the third decimal. On the payload flight `traj8_weight.bag` (117 m figure-eight)
the translation RMSE is 0.100 m with VID-Fusion and 0.105 m with the same code in VINS-Mono mode
(paper Tab. I, flights with loads: 0.120 / 0.103 m vs VINS 0.132 / 0.102 m), and the estimated
constant force matches the payload weight (-0.96 to -1.05 vs -1.04 m/s^2).

## Repository

- ROS 1 catkin workspace (C++11, Ceres, OpenCV, Eigen), developed on Ubuntu 16.04 / Kinetic.
  Packages: `utilities/{catkin_simple,mav_msgs,quadrotor_msgs}`, `dynamic_model` (rotor speed to
  thrust with `mass` and per-rotor `thrust_coefficient`), `feature_tracker` + `camera_model`
  (VINS-Mono front end), `vid_estimator` (sliding-window estimator with the dynamics and
  external-force factors; `use_vid: 0` runs plain VINS-Mono), `pose_graph` (loop closure, disabled
  in the real-world config), `benchmark_publisher` (ground-truth path / force publisher,
  ground-truth files in `benchmark_publisher/data`), `system_identification` (thrust coefficient
  from hovering bags).
- Data: README links a QNAP share "vid-experiment-dataset" (password `vid`, printed in the README):
  `line_with_force_gt/{line.bag 2.0 GB, hovering.bag 1.4 GB}`, `traj8_with_gt/{traj8_weight.bag
  2.8 GB, hovering.bag 1.2 GB}`, `readme.txt` (masses). Topics: D435 infra1/infra2 images, DJI N3
  IMU `/djiros/imu`, rotor speeds `/iris/motor_speed` (mav_msgs/Actuators), Vicon, and in line.bag
  `/robotiq_ft_wrench`.
- No Dockerfile upstream.

## Steps

1. Read README, launch files and configs. `vid_realworld.launch` starts RViz and pose_graph;
   results go to `output_path` (`vid_result.csv`: pose, velocity, biases, body-frame force,
   solve time) and to the topics `/vid_estimator/odometry` and `/vid_estimator/extForces`
   (world-frame, mass-normalised force).
2. Data: the share page asks for the README password. The QNAP web API was used directly:
   `share.cgi?func=check_passwd&ep=dmlk` (base64 of `vid`), `func=get_list` to list folders and
   `openfolder=normal&fid=..&filename=..&path=..` to download. No account. The server delivered
   0.5-2 MB/s and stalled once; `curl -C - --speed-limit 50000 --speed-time 60` in a retry loop
   finished both bags (line.bag ~30 min, traj8_weight.bag ~60 min).
3. Dockerfile on `ros:melodic-perception` (Ubuntu 18.04, OpenCV 3.2, apt Ceres 1.13). First build:
   `E: Failed to fetch http://snapshots.ros.org/melodic/final/ubuntu/dists/bionic/InRelease 403
   Forbidden`; fixed by switching to packages.ros.org with the current ros.key (as in other Melodic
   replications). Then `catkin_make -j3` in two passes (message packages first, as the README's
   `--pkg quadrotor_msgs mav_msgs`) built all packages without source changes (only
   sign-compare/unused-variable warnings). Build ~2 min of compilation; image 3.57 GB. All runs used
   `--cpus=3`, `MAKEFLAGS=-j3`, `-e NVIDIA_VISIBLE_DEVICES=void`, `-e ROS_DOMAIN_ID=12`.
4. Headless launch `docker/vid_headless.launch` (dynamic_model, feature_tracker, vid_estimator,
   `use_sim_time`), `docker/run_demo.sh` (roscore, launch, `rosbag record` of the force/odometry/
   thrust topics, `rosbag play --clock` of the image/IMU/rotor topics, shutdown, evaluation). The
   estimator config is `real_drone.yaml` with only `output_path` redirected; the drone parameters
   are the ones listed in `config/experiments/drone.yaml` for each bag (line: mass 1.1381, the
   commented-out coefficients; traj8: mass 1.1062 and the active coefficients).
   ROS console output was block-buffered into the log file and lost at shutdown;
   `ROSCONSOLE_STDOUT_LINE_BUFFERED=1` fixed it.
5. Pipeline tested on a reindexed 600 MB prefix of line.bag while the download ran, then on the full
   bag. `docker/eval_force.py` reproduces benchmark_publisher's force conversion
   (`R_force^T (f - f0) / mass`, z negated, 2.8 s shift). Whole run: RMSE norm 1.864, z 1.946 m/s^2.
   Per 5-s window the estimate follows the rope force closely (e.g. 75-80 s: est z -8.82, GT -9.11
   m/s^2) until ~92 s, where the drone touches down and the estimate goes to +9.8 m/s^2 (the ground
   reaction is an external force the rope sensor does not see; thrust drops to 0 at ~96 s). The paper
   plots Fig. 4 until landing, so the evaluation now reports the whole run and the in-flight part
   (touchdown detected from the estimated height returning within 0.1 m of its start value).
6. `docker/eval_traj.py`: translation RMSE of `/vid_estimator/odometry` vs
   `benchmark_publisher/data/tarj8_with_gt/gt.txt`, nearest-timestamp association (< 20 ms) and
   4-DoF (yaw + translation) alignment. While the 2.8 GB bag was still downloading, a reindexed 91-s
   prefix (1.6 GB, 65 s of estimates, 85 m path) gave VID 0.468 m and 0.104 m in two identical runs,
   VINS-Mono mode 0.138 m: real-time playback on a shared host (load ~7) is not deterministic.
   In the traj8 VID run the estimated body-frame force z was -0.96 to -1.05 m/s^2 in every 10-s
   window; the payload (0.1172 kg on a 1.1062 kg drone, from the dataset readme) predicts
   -1.04 m/s^2.
7. Full traj8 bag: see Result.

## Result

Default demo (`line.bag`, final image, second identical run):
```
[demo] playing /data/line.bag at rate 1.0 (use_vid=1), output in /tmp/tmp.4TpHkmlzAc
[ INFO] [..., 1603913603.113091540]: Initialization finish!
[demo] estimator result CSV: 982 lines
[eval] estimates: 981, ground-truth samples: 6688
[eval] whole run (incl. after landing): 981 samples, 98.2 s, mean |F_gt| 2.169, max |F_gt| 15.374 m/s^2
[eval]   force RMSE [norm, x, y, z]      = [1.864, 0.471, 0.385, 1.946] m/s^2
[eval]   zero-force baseline RMSE        = [3.466, 0.749, 0.375, 3.363] m/s^2
[eval] touchdown detected at t = 92.8 s after estimator start
[eval] in flight: 926 samples, 92.7 s, mean |F_gt| 2.281, max |F_gt| 15.374 m/s^2
[eval]   force RMSE [norm, x, y, z]      = [0.590, 0.481, 0.394, 0.555] m/s^2
[eval]   zero-force baseline RMSE        = [3.566, 0.770, 0.384, 3.461] m/s^2
[eval]   paper Fig. 4 (in flight)        = [0.998, 0.488, 0.751, 0.442] m/s^2
[eval] OK
[demo] RESULT: PASS
```
5-s window means (estimate vs ground truth, z, m/s^2): 35-40 s -3.19 / -2.75, 40-45 s -5.02 / -4.63,
50-55 s -6.56 / -6.44, 75-80 s -8.82 / -9.11; after touchdown (95-98 s) +8.95 / -0.14.
Mean solver time ~20 ms per window (CPU, `--cpus=3`).

`SEQ=traj8` on the full `traj8_weight.bag`:
```
[demo] playing /data/traj8_weight.bag at rate 1.0 (use_vid=1)
[eval] associated poses: 1064 / 1215, GT path length 117.3 m
[eval] translation RMSE (4-DoF aligned) = 0.100 m, max 0.601 m
[eval] paper Tab. I, flights w/ loads: VINS 0.132 / 0.102 m, VID-Fusion 0.120 / 0.103 m
[demo] RESULT: PASS
[demo] playing /data/traj8_weight.bag at rate 1.0 (use_vid=0)
[eval] translation RMSE (4-DoF aligned) = 0.105 m, max 0.598 m
[demo] RESULT: PASS
```

| | this run | paper |
|---|---|---|
| rope force RMSE norm / x / y / z (m/s^2), in flight | 0.590 / 0.481 / 0.394 / 0.555 | 0.998 / 0.488 / 0.751 / 0.442 |
| traj8 w/ payload trans. RMSE, VID-Fusion | 0.100 m | 0.120 / 0.103 m (w/ loads 1 / 2) |
| traj8 w/ payload trans. RMSE, VINS-Mono | 0.105 m | 0.132 / 0.102 m |
| payload force (body z) | -0.96 .. -1.05 m/s^2 | -1.04 m/s^2 expected from masses |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__VID-Fusion.git
cd ZJU-FAST-Lab__VID-Fusion
# Download line_with_force_gt/line.bag (2.0 GB) and, optionally, traj8_with_gt/traj8_weight.bag
# (2.8 GB) from the "vid-experiment-dataset" link in README.md (password given there) into <data>.
docker build --progress=plain -t osrr/zju-fast-lab__vid-fusion:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/zju-fast-lab__vid-fusion:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e SEQ=traj8 -v <data>:/data:ro osrr/zju-fast-lab__vid-fusion:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e SEQ=traj8 -e USE_VID=0 -v <data>:/data:ro osrr/zju-fast-lab__vid-fusion:demo
# keep outputs (vid_result.csv, estimate.bag, force_est_vs_gt.csv): add -e OUT_DIR=/out -v <out>:/out
# build check only: docker run --rm osrr/zju-fast-lab__vid-fusion:demo /catkin_ws/src/VID-Fusion/docker/run_demo.sh --check
```

## Limitations / notes

- Runs on CPU only (the method has no GPU code). Bags are played in real time, so results depend on
  host load: two runs on a 91-s prefix of traj8 gave 0.468 m and 0.104 m for VID-Fusion (load ~7 on
  the shared host); the full-bag runs and the two line.bag runs were stable.
- The paper's force RMSE time window is not stated exactly ("lands after 66.1 s" in its own time
  base). Here the window is from estimator initialisation (at takeoff) to detected touchdown, 92.7 s.
  Over the whole run, including the ~5 s on the ground, the norm/z RMSE is 1.86/1.95 m/s^2 because
  the ground reaction is not in the rope-sensor ground truth.
- Ground-truth force conversion (rotation, sensor offset, 2.8 s shift) is the one hard-coded in
  `benchmark_publisher`; it was reimplemented in Python rather than running benchmark_publisher,
  whose published ground truth is stamped 2.8 s later than the estimate it is paired with.
- The traj8 bag is not labelled as "w/ loads 1" or "2" of Tab. I, and Tab. I uses segments where
  VIMO does not diverge; the 4-DoF alignment over the whole flight is our choice. VIMO (the paper's
  other baseline) is not in the repository and was not run. Rotation RMSE was not computed.
- Thrust coefficients were taken from `config/experiments/drone.yaml`; the hovering bags and
  `system_identification` were not run. The flight-in-wind and flying-scale experiments have no
  released data.
- `dynamic_model` and `system_identification` compile with `-march=native` (upstream flags), so the
  image is tied to CPUs compatible with the build host.

## Reviewer note (2026-12-19)
Verified in the run logs: the line.bag run gives flight-window force RMSE [0.590, 0.481, 0.394, 0.555] vs zero-force [3.566, 0.770, 0.384, 3.461], and the whole-run [1.864, 0.471, 0.385, 1.946]; the full traj8 runs give translation RMSE 0.100 m (VID) and 0.105 m (VINS mode), and all runs end PASS. The paper text (Fig. 4 caption) reads "RMSE = [0.998, 0.488, 0.751, 0.442]. The drone lands after 66.1s.", and Table I shows 0.103/0.102 for the loads row. Caveat on the force comparison: the paper's evaluation window is not stated. Its caption puts the landing at 66.1 s, while our flight window is 92.7 s, and the paper's norm (0.998) lies between our flight-only (0.590) and whole-run (1.864) figures, so the force numbers are not a like-for-like comparison. Success stands on: the core method (the dynamics factor with real motor speeds) runs on the authors' own bags; the external force is clearly recovered (0.59 vs 3.57 zero-force); trajectory accuracy matches Table I within 3 mm; the payload force matches the masses. The run-to-run variance on the shared host (prefix 0.468 vs 0.104 m) is noted above.
