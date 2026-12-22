---
venue: ICRA
year: 2025
repo: jyjblrd__DVM-SLAM
url: https://github.com/jyjblrd/DVM-SLAM
commit: 1a15f49
paper: "DVM-SLAM: Decentralized Visual Monocular Simultaneous Localization and Mapping for Multi-Agent Systems"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: "Dockerfile broken (unpinned Pangolin: CMake needs the Python module wheel)"
replication_files: docker/Dockerfile.demo, docker/demo/ (run_demo.bash, play_euroc.py, evaluate.py, summarize.py, fetch_euroc.py)
base_image: ros:humble
gpu_required: "no"
data: "EuRoC MH_01_easy, MH_02_easy, MH_03_medium (6.8 GB of bags; Leica position as ground truth)"
demo: three DVM-SLAM agents run EuRoC MH_01-03 at the same time, merge their maps over ROS 2 and are evaluated together as in the authors' notebook
run_command: "docker build -f docker/Dockerfile.demo -t dvm-slam:demo . && docker run --rm --shm-size=1g -v <data>:/data:ro dvm-slam:demo"
result: partial
result_detail: "EuRoC MH_01-03, 5 trials: agent 3 segfaults during the map merge in 2 of 5, so the pre-set criterion (all agents matched >= 90 % in every trial) FAILS; the 3 complete trials give a combined RMS ATE of 0.0556, 0.0710, 0.0721 m (paper: median 0.059 m of 5, spread 0.014 m); TUM-VI and robot experiments not run"
fixes: "own Dockerfile with Pangolin pinned to v0.9.1; -march=native removed inside the image (mixed flags abort at the first map exchange on x86 with AVX); headless player, recorder and evaluator written; authors' evo fork pinned with rosbags 0.9.22 and numpy 1.26.4; EuRoC fetched from the ETH Research Collection"
image_size: 2.9 GB
build_minutes: 10
work_minutes: 130
date: "2026-12-22"
---

## Summary

DVM-SLAM runs one modified ORB-SLAM3 per agent and shares bags of words, maps and keyframes between
agents over ROS 2. Three agents were run on EuRoC MH_01, MH_02 and MH_03 together, as in Table II of
the paper, five times. In three trials all agents merged into one map and the combined error was
0.0556, 0.0710 and 0.0721 m (paper: 0.059 m, median of five). In the other two, agent 3 died with a
segmentation fault while merging. The criterion written before the first run asks for all agents in
every trial, so the result line is FAIL and the result is partial.

## Repository

ROS 2 workspace. `src/slam_system` is the method, `src/interfaces` its messages; also a robot
controller, a Webots simulation and the evaluation notebooks. The authors' recordings are not
released. The README only links to the project page. CPU only.

## Steps

1. **Target.** Table II, first row: RMS ATE 0.059 m on EuRoC Machine Hall 01-03, median of 5 trials;
   the text gives a 1.4 cm spread. Read from the text and from the page image.
2. **Criterion, written before the first run:** median combined RMS ATE of 5 trials <= 0.073 m
   (0.059 + 0.014) **and** at least 90 % of the ground-truth samples of every agent matched in the
   shared frame `robot1/origin` in every trial. It was not changed.
3. **Protocol, from `src/evaluation/evaluation.ipynb`:** live `camera_pose` output, only poses in
   `robot1/origin`, time stamps + 0.17 s, association within 0.05 s, one Sim(3) for the three agents
   together, errors pooled. `evaluate.py` calls the authors' evo fork (`jyjblrd/multi-agent-evo`,
   71022c2). Playback speed 0.2, the value of `speed` in the notebook's data-rate cells; the paper
   does not state a speed.
4. **Upstream Dockerfile**, tried with `-j 3` in place of `-j 4` and otherwise unchanged. It stops in
   Pangolin, which is cloned without a version: `Python module bdist_wheel required for correct wheel
   filename generation`. `docker/Dockerfile.demo` pins Pangolin v0.9.1 and builds this checkout with
   at most 3 jobs.
5. **Abort at the first map exchange.** In the first plumbing test agents 1 and 2 aborted with
   `double free or corruption (out)`. `orb_slam3/CMakeLists.txt` adds `-march=native`, but the four
   files of the ROS wrapper are compiled without it (`compile_commands.json`). A small program showed
   the disagreement on this x86 host: `EIGEN_MAX_ALIGN_BYTES` 16 against 64, and the merge result
   passed between the two parts (`map<uint, pair<vector<uuid>, Sim3d>>`) stored at offset 16 against
   32. The image removes the flag with `sed`; the tracked file is untouched. The abort did not return.
6. **Data.** The old ETH server is gone. `fetch_euroc.py` reads single bags out of
   `machine_hall.zip` in the ETH Research Collection. It was tested for MH_02. For MH_01 and MH_03,
   bags converted earlier from the ASL folders of the dataset were used, with its `leica0/data.csv`
   next to them.
7. **Plumbing tests** with 8 to 20 s of data, then the **five full trials** in one container,
   `--cpus=3`, no GPU.
8. **Diagnosis of the segmentation fault**, after the trials and outside the criterion. Six short runs
   under gdb (10 s of data) did not crash. A short run without gdb did, and so did 2 of 6 short runs
   (8 s of data) with a preloaded backtrace handler. Both backtraces are the same:
   `LoopClosing::Run` > `NewDetectCommonRegions` > `DetectCommonRegionsFromBoW` >
   `ORBmatcher::SearchByBoW`, that is, while agent 3 compares its map with a peer's. In the
   disassembly, the instruction that faults is the read of `vpMapPoints2[idx2]`.

## Result

| Trial | Agent 1 [m] | Agent 2 [m] | Agent 3 [m] | Combined [m] | Least matched | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 0.150 | 0.172 | - | 0.1598 (2 agents) | 0 % | agent 3 segfault after 88 frames |
| 2 | 0.054 | 0.050 | 0.064 | 0.0556 | 97.7 % | complete |
| 3 | 0.055 | 0.057 | - | 0.0562 (2 agents) | 0 % | agent 3 segfault after 72 frames |
| 4 | 0.058 | 0.055 | 0.102 | 0.0710 | 97.7 % | complete |
| 5 | 0.059 | 0.061 | 0.100 | 0.0721 | 97.8 % | complete |
| Paper, Fig. 5 (one trial) | 0.064 | 0.053 | 0.070 | 0.062 | 98 % (notebook) | |
| Paper, Table II | | | | 0.059 | | median of 5 |

The median over all five values is 0.0710 m, but two of them cover only two agents. The median of the
three complete trials is also 0.0710 m, 1.2 cm above the paper and inside the 0.073 m limit. Agent 3
(MH_03) accounts for most of the difference in trials 4 and 5.

Compressed traffic, complete trials (2, 4, 5) against Fig. 6(b), in kB:

| | Ours | Paper |
| --- | --- | --- |
| Keyframes, three agents | 176,618 / 176,054 / 178,558 | 199,043 |
| Bags of words, three agents | 2,314 / 2,320 / 2,336 | 2,304 |

Evaluator check: the matched ground-truth lengths are 80.5, 72.8-72.9 and 125.9-126.3 m; the
notebook prints 80.4, 72.9 and 125.9 m.

```
[demo] combined RMS ATE per trial [m]: 0.1598, 0.0556, 0.0562, 0.0710, 0.0721
[demo] least matched share per trial: 0.000, 0.977, 0.000, 0.977, 0.978
[demo] median ATE 0.0710 m (paper 0.059, limit 0.073); every agent matched >= 90% in every trial: False
[demo] RESULT: FAIL
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jyjblrd__DVM-SLAM.git
cd jyjblrd__DVM-SLAM
docker build -f docker/Dockerfile.demo -t dvm-slam:demo .
python3 docker/demo/fetch_euroc.py <data>      # 6.8 GB of bags, needs the requests package
docker run --rm --shm-size=1g -v <data>:/data:ro dvm-slam:demo      # one trial, 16 min
# five trials, recordings and logs kept in <out> (writable by uid 1000)
docker run --rm --shm-size=1g -e TRIALS=5 -e OUT_DIR=/out \
  -v <data>:/data:ro -v <out>:/out dvm-slam:demo
```

A single trial prints PASS or FAIL with the same limits; expect some to fail because of the crash.
The trials above were run with the container limited to 3 CPUs.

## Limitations / notes

- Not run: the TUM-VI row of Table II (three bags of 3 GB each), the CCM-SLAM and VINS-Mono
  baselines, and the robot experiments of Sec. IV-C, which need the hardware.
- The paper does not mention crashes. Why `SearchByBoW` crashes was not found. Does it read a map
  point or keyframe already deleted by another thread? Not confirmed. Does it depend on the CPU
  limit or on timing? It never appeared under gdb (6 runs), which would fit, but that is not proof.
- The upstream build uses `-march=native` and ours does not. A build with the flag on every file was
  not tried, so its effect on accuracy and on the segmentation fault is unknown.
- The three agents shared 3 CPUs, on a machine with other work. All frames were processed by the
  agents that survived. In the three complete trials the player was at some moment 12.5, 10.4 and
  15.6 s late (wall time); in the other two, less than 1 s. Run times are only indicative.
- Service traffic (alignment data and part of the full maps) is not recorded, because Humble has no
  service introspection, so total bandwidth is not compared.

## Reviewer note (2026-12-22)

- Checked against the console log of the five trials and the saved diagnosis: the five combined errors, the matched shares, the two crashes of agent 3 (exit code 139) and the final `FAIL` agree with the text; `-march=native` is set only in `orb_slam3/CMakeLists.txt`.
- The result stays `partial`: agent 3 crashed in 2 of 5 trials, and only the EuRoC row of Table II was run. The three complete trials are close to the paper (0.0556, 0.0710, 0.0721 m against a median of 0.059 m).
- Our build differs from upstream's in the compiler flags, so the crash is reported as seen in our image, not as a proven defect of the released build.
