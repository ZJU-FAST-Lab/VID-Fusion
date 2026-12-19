#!/bin/bash
# Headless VID-Fusion demo on the authors' bags from the "vid-experiment-dataset" share.
#   SEQ      line  = line_with_force_gt/line.bag (roped flight, force RMSE vs force sensor; default)
#            traj8 = traj8_with_gt/traj8_weight.bag (flight with payload, translation RMSE vs mocap)
#   BAG      bag to play                  (default /data/line.bag or /data/traj8_weight.bag)
#   RATE     rosbag play rate             (default 1.0)
#   OUT_DIR  where results are written    (default: a new temporary directory)
#   USE_VID  1 = VID-Fusion, 0 = VINS-Mono (same code, dynamics factor off)
#   --check  only verify that the workspace is built (no bag needed)
set -u
WS=/catkin_ws
SRC=$WS/src/VID-Fusion
# shellcheck disable=SC1091
source $WS/devel/setup.bash

if [ "${1:-}" = "--check" ]; then
    ok=1
    for exe in dynamic_model/dynamic_model feature_tracker/feature_tracker \
               vid_estimator/vid_estimator pose_graph/pose_graph \
               benchmark_publisher/benchmark_publisher system_identification/system_identification; do
        if [ -x "$WS/devel/lib/$exe" ]; then echo "[demo] built: $exe"; else echo "[demo] MISSING: $exe"; ok=0; fi
    done
    if [ $ok = 1 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
fi

SEQ=${SEQ:-line}
if [ "$SEQ" = traj8 ]; then
    BAG=${BAG:-/data/traj8_weight.bag}
    MASS=1.1062; THRUST="[1.85153e-08, 2.01043e-08, 1.96869e-08, 2.22119e-08]"
else
    BAG=${BAG:-/data/line.bag}
    MASS=1.1381; THRUST="[1.59792e-08, 2.09762e-08, 1.78088e-08, 2.40334e-08]"
fi
RATE=${RATE:-1.0}
USE_VID=${USE_VID:-1}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT_DIR"
if [ ! -f "$BAG" ]; then
    echo "[demo] bag not found: $BAG (mount the folder with line.bag at /data)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi

# Estimator config: upstream real_drone.yaml with the output path redirected.
sed -e "s|^output_path:.*|output_path: \"$OUT_DIR/\"|" \
    -e "s|^use_vid:.*|use_vid: $USE_VID|" \
    "$SRC/config/experiments/real_drone.yaml" > "$OUT_DIR/real_drone.yaml"
# Drone parameters per bag, as listed in config/experiments/drone.yaml.
printf 'mass: %s\nthrust_coefficient: %s\n' "$MASS" "$THRUST" > "$OUT_DIR/drone.yaml"

export ROS_LOG_DIR="$OUT_DIR/ros_log" ROSCONSOLE_STDOUT_LINE_BUFFERED=1
roscore -p 11311 > "$OUT_DIR/roscore.log" 2>&1 &
ROSCORE_PID=$!
for _ in $(seq 1 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done

roslaunch "$SRC/docker/vid_headless.launch" \
    config_path:="$OUT_DIR/real_drone.yaml" drone_config_path:="$OUT_DIR/drone.yaml" \
    > "$OUT_DIR/estimator.log" 2>&1 &
LAUNCH_PID=$!
sleep 5
rosbag record -O "$OUT_DIR/estimate.bag" /vid_estimator/extForces /vid_estimator/odometry \
    /dynamic_model/thrust > "$OUT_DIR/record.log" 2>&1 &
RECORD_PID=$!
sleep 2

echo "[demo] playing $BAG at rate $RATE (use_vid=$USE_VID), output in $OUT_DIR"
rosbag play --clock -q -r "$RATE" "$BAG" \
    --topics /camera/infra1/image_rect_raw /djiros/imu /iris/motor_speed
sleep 5

kill -INT $RECORD_PID; wait $RECORD_PID 2>/dev/null
kill -INT $LAUNCH_PID; wait $LAUNCH_PID 2>/dev/null
kill -INT $ROSCORE_PID; wait $ROSCORE_PID 2>/dev/null

grep -aE "Initialization finish|failure detection|ERROR" "$OUT_DIR/estimator.log" | head -5
echo "[demo] estimator result CSV: $(wc -l < "$OUT_DIR/"*_result.csv) lines"

if [ "$SEQ" = traj8 ]; then
    python "$SRC/docker/eval_traj.py" --est_bag "$OUT_DIR/estimate.bag" \
        --gt "$SRC/benchmark_publisher/data/tarj8_with_gt/gt.txt"
else
    python "$SRC/docker/eval_force.py" --est_bag "$OUT_DIR/estimate.bag" \
        --gt "$SRC/benchmark_publisher/data/line_with_force_gt/force_gt.txt" \
        --mass "$MASS" --csv "$OUT_DIR/force_est_vs_gt.csv"
fi
status=$?
if [ $status = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
