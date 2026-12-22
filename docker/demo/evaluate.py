"""Evaluate one recorded trial as in src/evaluation/evaluation.ipynb (authors' fork of evo).

Estimates count only while an agent is localised in the frame of agent 1 (map merged). One
Sim(3) aligns the trajectories of all agents together. The criterion was fixed before the
first run: combined RMS ATE at most 0.073 m (paper: median 0.059 m, spread 0.014 m) and, for
every agent, at least 90 % of the ground-truth samples matched.
"""
import argparse
import json
import sys
import zlib
from pathlib import Path

import numpy as np
from evo.core import sync
from evo.core.trajectory import align_multiple
from evo.tools import file_interface
from rosbags.rosbag2 import Reader
from rosbags.typesys import get_types_from_msg, register_types

AGENTS = (1, 2, 3)
TIME_OFFSET = 0.17  # seconds, camera to Leica clock, from the notebook
MAX_DIFF = 0.05
LIMIT_ATE = 0.073
LIMIT_MATCHED = 0.90


def rmse(errors):
    return float(np.sqrt(np.mean(np.square(errors))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("--messages", default="src/interfaces/msg")
    parser.add_argument("--json", required=True)
    args = parser.parse_args()

    for path in sorted(Path(args.messages).glob("*.msg")):
        register_types(get_types_from_msg(path.read_text(), f"interfaces/msg/{path.stem}"))

    result = {"agents": {}, "pass": False}
    estimates, truths = {}, {}
    with Reader(args.bag) as reader:
        for agent in AGENTS:
            estimate = file_interface.read_bag_trajectory(
                reader, f"/robot{agent}/camera_pose",
                transform_to_root_tf_frame_id="/world", use_final_tf_state=True)
            truth = file_interface.read_bag_trajectory(reader, f"/robot{agent}/ground_truth_pose")
            estimate.timestamps += TIME_OFFSET
            merged = estimate.coord_frames == "robot1/origin"
            info = {"poses": int(estimate.num_poses), "poses_in_shared_frame": int(merged.sum()),
                    "truth_samples": int(truth.num_poses)}
            if merged.any():
                info["merged_after_s"] = float(
                    estimate.timestamps[merged][0] - estimate.timestamps[0])
            result["agents"][agent] = info
            if merged.sum() > 2:
                estimate.filter(lambda element: element["coord_frame"] == "robot1/origin")
                estimates[agent], truths[agent] = estimate, truth

        traffic = {}
        for connection, _, raw in reader.messages():
            if connection.topic.endswith(
                    ("new_key_frames", "new_key_frame_bows", "map_to_attempt_merge")):
                traffic[connection.topic] = (
                    traffic.get(connection.topic, 0) + sys.getsizeof(zlib.compress(raw)))
        result["compressed_kB"] = {k: round(v / 1000, 1) for k, v in sorted(traffic.items())}

    for agent in estimates:
        total = truths[agent].num_poses
        truths[agent], estimates[agent] = sync.associate_trajectories(
            truths[agent], estimates[agent], MAX_DIFF)
        result["agents"][agent]["matched"] = truths[agent].num_poses / total

    if estimates:
        align_multiple(list(estimates.values()), list(truths.values()), correct_scale=True)
        errors = {a: np.linalg.norm(estimates[a].positions_xyz - truths[a].positions_xyz, axis=1)
                  for a in estimates}
        for agent, error in errors.items():
            result["agents"][agent].update(
                rmse_m=rmse(error), max_m=float(error.max()),
                length_m=float(truths[agent].path_length))
        result["ate_m"] = rmse(np.concatenate(list(errors.values())))

    matched = [result["agents"][a].get("matched", 0.0) for a in AGENTS]
    result["pass"] = min(matched) >= LIMIT_MATCHED and result.get("ate_m", np.inf) <= LIMIT_ATE

    for agent in AGENTS:
        print(f"[eval] agent {agent}: {json.dumps(result['agents'][agent])}")
    print(f"[eval] compressed kB: {json.dumps(result['compressed_kB'])}")
    print(f"[eval] combined RMS ATE {result.get('ate_m', float('nan')):.4f} m, "
          f"least matched {min(matched):.1%}, within the limits: {result['pass']}", flush=True)
    Path(args.json).write_text(json.dumps(result, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
