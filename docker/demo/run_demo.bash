#!/bin/bash
# Run TRIALS trials of three DVM-SLAM agents on EuRoC MH_01-03 and evaluate them.
set -o pipefail
source /opt/ros/humble/setup.bash
source /opt/dvm_slam/install/setup.bash

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root=/opt/dvm_slam
data="${DATA_DIR:-/data}"
out="${OUT_DIR:-$(mktemp -d)}"
trials="${TRIALS:-1}"
rate="${RATE:-0.2}"
bags=("$data/MH_01_easy.bag" "$data/MH_02_easy.bag" "$data/MH_03_medium.bag")

for bag in "${bags[@]}"; do
  if [ ! -r "$bag" ]; then
    echo "[demo] missing $bag (see the header of docker/Dockerfile.demo)"
    echo "[demo] RESULT: FAIL"
    exit 1
  fi
done

topics=(/sim3_transform /successfully_merged)
for a in 1 2 3; do
  topics+=("/robot$a/camera_pose" "/robot$a/ground_truth_pose" "/robot$a/new_key_frames"
           "/robot$a/new_key_frame_bows" "/robot$a/map_to_attempt_merge"
           "/robot$a/is_lost_from_base_map" "/robot$a/change_coordinate_frame")
done

cd "$root" || exit 1
results=()
for t in $(seq 1 "$trials"); do
  dir="$out/trial_$t"
  mkdir -p "$dir"
  rm -rf "$dir/bag"
  echo "[demo] trial $t of $trials, playback rate $rate, $(date -u +%H:%M:%S)"
  pids=()
  for a in 1 2 3; do
    "$root/install/slam_system/lib/slam_system/ros_mono" --ros-args -p agentId:=$a \
      -p config:="$root/src/slam_system/configs/euroc.yaml" \
      -p vocFile:="$root/src/slam_system/orb_slam3/Vocabulary/ORBvoc.txt" \
      -p imageTopic:="/robot$a/camera/image_color" \
      -p compressedImage:=false -p useViewer:=false > "$dir/agent$a.log" 2>&1 &
    pids+=($!)
  done
  ros2 bag record -o "$dir/bag" "${topics[@]}" > "$dir/record.log" 2>&1 &
  recorder=$!

  python3 "$here/play_euroc.py" "${bags[@]}" --rate "$rate" \
    --max-seconds "${MAX_SECONDS:-0}" 2>&1 | tee "$dir/player.log"

  for i in 0 1 2; do
    if kill -0 "${pids[$i]}" 2>/dev/null; then
      echo "[demo] agent $((i + 1)) alive at the end"
    else
      wait "${pids[$i]}"
      echo "[demo] agent $((i + 1)) DIED during the trial, exit code $?"
    fi
  done
  kill -INT "$recorder"; wait "$recorder"
  kill -KILL "${pids[@]}" 2>/dev/null; wait "${pids[@]}" 2>/dev/null

  python3 "$here/evaluate.py" "$dir/bag" --json "$dir/result.json" 2>"$dir/evaluate.err" \
    || tail -5 "$dir/evaluate.err"
  results+=("$dir/result.json")
done
python3 "$here/summarize.py" "${results[@]}"
