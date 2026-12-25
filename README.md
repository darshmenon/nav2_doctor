# nav2_doctor

[![CI](https://github.com/darshmenon/nav2_doctor/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/darshmenon/nav2_doctor/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Lyrical-blue)](https://docs.ros.org/)
[![License](https://img.shields.io/badge/license-Apache%202.0-green)](LICENSE)

**Use it when** your robot is not moving with Nav2 (the ROS 2 navigation software) and you don't know where to look.

**What it does:** run it next to the running robot or sim. It checks transforms (TF, the live positions of the map, robot and sensors), sensor data, whether the Nav2 programs are active, and the velocity commands (`cmd_vel`). It sends no commands and changes nothing: it listens to topics and asks Nav2 for its state and a few settings. The only thing it can publish is an optional status report (`--diagnostics`).

**What you get back:** a list of findings, each with a code, pointing at the likely cause. A real report, 3.5 s after the sim bridge was frozen:

```
ERROR [TF_EDGE_STALE] transform odom->base_link stopped 3.5s ago while other TF is alive
ERROR [ODOM_STALE] odometry silent for 3.5s
ERROR [SCAN_STALE] laser scan silent for 3.5s
ERROR [COSTMAP_STALE] local costmap not updating (3.8s) - usually a TF or scan problem upstream
```

**First command,** with your robot or sim running (more in [Install](#install)):

```bash
source /opt/ros/humble/setup.bash               # use your distro
/usr/bin/python3 -m venv --system-site-packages ~/doctor-venv && source ~/doctor-venv/bin/activate   # the Python your ROS uses
pip install nav2_doctor
nav2_doctor --once 10 --hints                   # watch for 10 s, then one report with next steps
```

Exit code 1 means it found an error.

![nav2_doctor catching a frozen TF tree and a Nav2 lifecycle that never came up](docs/demo.gif)

*Rendered from real output captured on a Gazebo maze sim: healthy, then the bridge is paused and the doctor names the dead TF edges, odom and scan, and the Nav2 nodes that never activated. Source: `docs/demo_raw.txt`, `docs/make_demo_gif.py`.*

Born in [rosnav](https://github.com/darshmenon/rosnav), a ROS 2 Nav2 stack with SLAM, frontier exploration and multi-robot fleets; rosnav ships this as `scripts/nav2_doctor.py` and tested it on its live Gazebo maze sim.

Part of [ros2-doctor-tools](https://github.com/darshmenon/ros2-doctor-tools), an index of my ROS 2 diagnosis, fault injection and evaluation tools.

## Guides

Longer write-ups on [RoboCloud Hub](https://robocloud-dashboard.vercel.app):

- [Diagnosing a stalled Nav2 robot](https://robocloud-dashboard.vercel.app/learn/blog/nav2-doctor-diagnose-stalled-robot-signals)
- [Try Nav2 planners in the browser lab](https://robocloud-dashboard.vercel.app/urdf/nav)

## Install

nav2_doctor needs a ROS 2 environment (Humble, Jazzy or Lyrical; on Lyrical it is checked by CI only): `rclpy` comes from the ROS install, not from PyPI. Source ROS first (`source /opt/ros/<distro>/setup.bash`), then either install it with pip into that same environment or build it in a colcon workspace. Without ROS the command prints a short message and exits with code 2.

```bash
# ROS 2 sourced; if you use a venv, create it with --system-site-packages
pip install nav2_doctor      # latest main instead: pip install git+https://github.com/darshmenon/nav2_doctor
nav2_doctor --help
```

A pip install puts the `nav2_doctor` command on your PATH; run it directly. The `ros2 run` form needs the colcon build.

Or with colcon:

```bash
cd ~/ros2_ws/src && git clone https://github.com/darshmenon/nav2_doctor.git
cd .. && colcon build --packages-select nav2_doctor && source install/setup.bash
```

## Quick start

```bash
ros2 run nav2_doctor nav2_doctor                 # live, a report every 2 s
ros2 run nav2_doctor nav2_doctor --ns robot1     # a namespaced robot
ros2 run nav2_doctor nav2_doctor --once 5        # watch 5 s, print one report, exit 1 if any ERROR (for CI)
ros2 run nav2_doctor nav2_doctor --ready            # pre-flight: hints + READY / NOT READY verdict, exit 1 if not ready
ros2 run nav2_doctor nav2_doctor --bag my_bag/      # replay a rosbag2 recording, ends with a timeline of what went wrong and when
```

`--bag DIR` runs a recording through the same checks at full speed, using the bag's own timestamps, and ends with a
timeline (each code, when it first and last appeared). Record `/tf /tf_static /odom /scan /cmd_vel /map
/local_costmap/costmap /navigate_to_pose/_action/status /behavior_tree_log /clock /rosout` (and `/amcl_pose`) to get
the full set of checks. `--learn 1 --bag healthy_bag/` learns a baseline from a healthy recording. `--once`, `--ready`
and `--diagnostics` are for live robots and cannot be combined with `--bag`.

`--bag-plot timeline.png` also draws the timeline as a picture (one row per code, red for errors, amber for warnings; needs matplotlib). This one is from a synthetic 30 s bag where `/tf` stops at 8 s:

![timeline of findings from a bag replay](docs/bag_timeline.png)

The same replay as an animation, one report per frame (made by `docs/make_bag_gif.py`):

![animated bag replay](docs/bag_replay.gif)

## What it checks

| Code | Level | Means |
|---|---|---|
| `TF_NONE` / `TF_FREEZE` | error | no `/tf` at all, or `/tf` silent for more than 2 s |
| `TF_EDGE_STALE` | error | one transform stopped while other TF is alive (a dead publisher) |
| `CLOCK_STALLED` | error | `/clock` was publishing and has gone silent (simulator paused or its bridge stopped) |
| `NO_MAP_ODOM` | warn | no `map->odom`, so SLAM or AMCL isn't localising |
| `ODOM_STALE` / `SCAN_STALE` | error | odometry or laser scan went silent (`*_NONE` warns when never seen) |
| `COSTMAP_STALE` | error | the local costmap stopped updating |
| `NODE_INACTIVE` | error | a Nav2 server is not `active` after the startup grace (60 s, `--startup-grace`) |
| `NODE_STARTING` / `NODE_MISSING` | warn | still inside the grace period, or the lifecycle service is not there |
| `NODE_UNRESPONSIVE` | error | a Nav2 server has not answered `get_state` for 6 s (hung, paused or overloaded); a warning during the startup grace |
| `GOAL_FLAPPING` | warn | 4 or more goals cancelled or aborted within 30 s (an oscillating goal source) |
| `AMCL_UNCERTAIN` | warn | `/amcl_pose` covariance above 0.5 m^2, so the robot is poorly localised |
| `NO_PROGRESS` | warn | a goal is active but odometry shows the robot hasn't moved (15 s, 0.1 m by default) |
| `RATE_DROP` / `RATE_SPIKE` | warn | with `--baseline`: a stream runs below half or above double the rate learned by `--learn` |
| `HW_DIAG` | warn / error | another node or driver reports WARN, STALE or ERROR on `/diagnostics` (hardware status); the finding names the entry |
| `MAP_WALLS_LOST` | warn | the `/map` lost 30% or more of its wall cells in one update (jump, restart or bad match) |
| `MIN_RATE` / `MIN_RATE_SILENT` | warn / error | with `--min-rate`: a topic runs more than 5% under its floor, or sends nothing (a warning during the startup grace) |
| `FILTER_BAD_LIMIT` / `FILTER_MOSTLY_SLOW` | warn | a speed mask has cells Nav2 reads as no limit, or half of it is below 25% speed (often an inverted mask) |
| `SPEED_LIMIT_UNHEARD` | warn | a speed limit is published on a topic `controller_server` does not subscribe to, so speed zones have no effect |
| `FILTER_BELOW_MIN_SPEED` | warn | a speed mask can limit DWB's max speed under its minimum speed, so motions (or all samples) are rejected |
| `CMD_ZERO` / `NO_CMD_VEL` | error | a goal is active but `cmd_vel` is zero or absent |
| `NO_CMD_SUBSCRIBER` | error | `cmd_vel` is being published but nothing subscribes to it |
| `CMD_NO_MOTION` | error | `cmd_vel` has been non-zero for 5 s but odometry shows no movement |
| `SCAN_FRAME_NO_TF` | error | the laser's frame has no transform path to the robot base |
| `SCAN_TF_AHEAD` | warn | scan time stamps are more than 0.5 s ahead of the newest odometry transform |
| `CLOCK_SKEW` | warn | transform time stamps differ from the clock (sim time when `/clock` is live) by more than 1 s |
| `IDLE_NO_GOALS` | warn | the stack has been up for a while (45 s or the startup grace, whichever is longer), no goal was seen and the robot was never commanded |
| `RECOVERY_LOOP` | warn | 3 or more recovery behaviours (spin, back up, wait, clear costmap) within 60 s |
| `MAP_STALL` | warn | the robot was commanded to move but the free area of `/map` did not grow over about a minute |
| `INFLATION_SMALL` | warn | the local costmap's inflation radius is smaller than the robot radius |
| `FILTER_NO_MASK` / `FILTER_NO_INFO` | warn | a costmap filter (keepout, speed zone) is configured but its mask, or its filter info, is not published |
| `FILTER_INFO_SHARED` / `FILTER_MASK_IS_MAP` | warn | two filters announce their masks on one filter info topic and overwrite each other, or a filter mask grid is identical to the `/map` grid (mask server given the wrong yaml) |
| `LOG_NO_PROGRESS` / `LOG_PLAN_FAILED` / `LOG_TF_LOOKUP` / `LOG_SENSOR_OUT_OF_BOUNDS` / `LOG_LOOP_SLOW` | warn | a Nav2 node logged that it failed to make progress, could not make a path, could not look up a transform, has a sensor outside the costmap, or missed its control rate |
| `NO_NAV2_VISIBLE` | warn | no Nav2 nodes or topics are visible (wrong domain or namespace) |

Checked servers: `controller_server`, `planner_server`, `bt_navigator`, `behavior_server`, `smoother_server`, `waypoint_follower`. Verified on Humble against a live Gazebo sim (a frozen bridge is caught within about 3 s and clears on recovery) and in CI on Humble and Jazzy against a fake Nav2 graph.

## Simulation

![nav2_doctor on a simulated Nav2 run](docs/nav_sim.gif)

A matplotlib replay of a robot driving a planned path while two faults are injected: a paused bridge (TF, odom and scan stop, 12 to 24 s) and a stalled controller (`cmd_vel` is zero, 40 to 56 s). The trail is coloured by the doctor's verdict at each moment, and the timeline shows which finding fires when. The robot, obstacles and faults are simulated; the verdicts come from the real `Doctor` class (here with `--progress-time 8` so the run stays short). Regenerate with `python3 docs/nav_sim.py` (needs matplotlib and pillow).

### What the doctor sees

![Nav2 graph: edges turn red as the doctor flags them](docs/nav_graph.gif)

The same run as a graph: ovals are nodes, boxes are topics, and an edge turns red when a finding covers it (`/scan`, `/tf` and `/odom` for a frozen bridge, `/cmd_vel` for a zero command). The layout is hand-placed for clarity, not read from a live `ros2 node list`.

## Per-robot baselines

Fixed thresholds do not fit every robot: a 5 Hz lidar is healthy on one machine and broken on another. Record what normal looks like once, then get warned when a stream drifts from it:

```bash
nav2_doctor --expect scan:10 --expect odom:20             # no learning: state the normal rate, flag drops/spikes
nav2_doctor --learn 60 --baseline-file my_robot.json      # on a healthy robot: writes the normal rate of each stream
nav2_doctor --baseline --baseline-file my_robot.json      # later: RATE_DROP / RATE_SPIKE when a stream is below half or above double normal
```

For a hard floor on any topic, use `--min-rate` instead:

```bash
nav2_doctor --min-rate /scan:10 --min-rate /camera/image_raw:15
```

It subscribes to the named topic whatever its type, and reports only after one full window (6 s, or five periods for slow topics), so give `--once` more than that. The count is what this Python node receives, so large or very fast topics can read low: in a test, a 0.9 MB image published best-effort at 15 Hz read 11.6 to 14.2 Hz and was flagged. Set the floor with that margin, or check such topics with `ros2 topic hz`.

The rate is the median messages per second (so bursts and a few stalls do not skew it); there is no model and no training data, and each finding states the learned number it is compared with. A silent stream is still reported by the stale checks, not here. Re-learn after you change a driver or a bridge setting on purpose.

## Fault-injection scoreboard

Measured with [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject): one headless single-robot maze sim, nine injected pauses (`parameter_bridge` for `SCAN_STALE`, `controller_server` for `NO_CMD_VEL`, `slam_toolbox` for `TF_EDGE_STALE`, three each), a finding must appear within 10 s.

| run | doctor | detected |
|---|---|---|
| 1 | before any fix (6 s controller pause, longer than Nav2's 4 s bond timeout, so not comparable) | 6/9 |
| 2 | after the `CMD_ZERO` vs `NO_CMD_VEL` fix | 6/9 (all three `NO_CMD_VEL` missed) |
| 4 | after also watching `/cmd_vel_nav` | 9/9 |

The run 2 misses were measured: a 3 s `controller_server` pause leaves `/cmd_vel` silent for only 1.25 to 1.75 s (the velocity smoother keeps repeating), under the 2.0 s threshold, while `/cmd_vel_nav` is silent for 2.5 to 2.75 s. Caveat: the `/cmd_vel_nav` fix was tuned on data from this same scenario, so 9/9 is not a fresh benchmark. 
**Held-out run (2026-11-23, cafe world, other pause lengths, two new targets, nothing tuned on it): 7/9.** `slam_toolbox` and `parameter_bridge` 4/4, `velocity_smoother` and `ekf_filter_node` 3/3, the 2.5 s `controller_server` pauses 0/2. The 200 s no-fault control before it gave no errors or warnings in 199 reports (a small sample).

Since then the controller check expects `/cmd_vel_nav` only while the behaviour tree says `FollowPath` is running, because recovery behaviours publish straight to `/cmd_vel` (the earlier check would have called that a hung controller), and uses a 1.0 s threshold then (2.0 s if no BT log is seen). That change is unit-tested; since it was motivated by the 7/9 misses it needs a fresh scenario before any new score is quoted.

## Why

When Nav2 sits still, finding the cause means juggling `ros2 topic hz`, `tf2_echo`, `ros2 lifecycle get` and the logs. nav2_doctor runs those checks together. Pair it with [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject) to break a stack on purpose and see what the doctor reports.

## Limits

- **Real bugs are harder than injected faults.** v0.8.0 was tried against 5 publicly reported Nav2 problems, re-created on a Humble Gazebo sim. 3 reproduced; on those it scored 0 hits, 1 partial and 2 misses: it missed a keepout mask server loading the wrong map ([#4892](https://github.com/ros-navigation/navigation2/issues/4892)) and two costmap filters sharing one info topic ([#3801](https://github.com/ros-navigation/navigation2/issues/3801)), and for costmap parameters that were silently not applied ([#4011](https://github.com/ros-navigation/navigation2/issues/4011)) it flagged the affected costmap, not the cause. The other 2 did not reproduce and are not scored. All 5 no-fault control runs raised at least one warning and none raised an error. Hand-picked cases, one run each.
- A report without errors does not prove the stack is fine.
- Thresholds are tunable with `--stale`, `--flap-count`, `--flap-window`, `--progress-time`, `--progress-dist`, `--progress-yaw` (turning in place counts as movement).
- The costmap check needs `/local_costmap/costmap`; the goal checks need `navigate_to_pose`.
- One robot per run; use `--ns` once per robot.
- Bag replay cannot run the checks that need a live graph: node lifecycle state, costmap parameters, who subscribes to `cmd_vel`, costmap filter publishers and speed-limit subscribers. Those stay silent. Tested on small synthetic bags, not yet on a recording from a real robot.
- Tested on: 2026-12-20, `--bag` replay of a saved rosnav Gazebo corridor run (140 s, simulated robot, `/scan` `/odom` `/tf`, no `/tf_static` recorded). It reported `SCAN_FRAME_NO_TF` throughout, which matches the missing static transforms in that bag, and `IDLE_NO_GOALS` from 62 s. Not a real-robot recording.
- Reports to the terminal (text or `--json`); `--diagnostics` also publishes a `DiagnosticArray` on `/diagnostics` (`/<ns>/diagnostics` with `--ns`).

## Roadmap

- a map-distortion check (`map->odom` yaw ramp)
- multi-robot auto-discovery
- tie `/rosout` log lines to the finding they explain (today they are separate `LOG_*` warnings)
- a live Jazzy test

Build: `colcon build --packages-select nav2_doctor`. Tests: `python3 -m pytest test` (unit tests need no ROS; the integration tests run the real CLI against a fake Nav2 graph when ROS 2 is sourced).

## Works well with

| Repo | How |
|---|---|
| [rosnav](https://github.com/darshmenon/rosnav) | stack to run it beside |
| [nav_robot](https://github.com/darshmenon/nav_robot) | small test robot |
| [nav2_fault_inject](https://github.com/darshmenon/nav2_fault_inject) | cause faults to detect |
| [ros2-doctor-bench](https://github.com/darshmenon/ros2-doctor-bench) | scores it |
| [ros2_doctor_mcp](https://github.com/darshmenon/ros2_doctor_mcp) | run from an AI assistant |
| [nav_robot_cpp](https://github.com/darshmenon/nav_robot_cpp) | uses or checks this repo |
| [mobile_manip_doctor](https://github.com/darshmenon/mobile_manip_doctor) | uses or checks this repo |
| [multi-robot-fleet-ros2](https://github.com/darshmenon/multi-robot-fleet-ros2) | uses or checks this repo |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
