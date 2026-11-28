# Offline replay of a rosbag2 recording (design, not implemented)

Goal: `nav2_doctor --bag <dir>` prints which findings a recorded run would have raised, and when.

## Approach

`Doctor` is already ROS-free and takes the time as an argument, so replay needs no live graph, no `ros2 bag play` and no
sleeping.

1. Move the topic-to-`Doctor` callbacks out of `main()` into one table, `{topic: (type, handler(doctor, msg, now))}`,
   used by both the live node and replay. This is the only refactor, and the existing tests should pass unchanged.
2. Read with `rosbag2_py.SequentialReader`, deserialise only the topics in the table, and pass each record's bag time
   (in seconds) as `now`.
3. Call `diagnose(t)` every `--period` of bag time, including through silent gaps, so that stale findings appear.
4. Output a timeline: one row per finding with first seen, last seen and number of reports. `--json` keeps today's
   per-report format with bag time in `time`.

## What a bag cannot show

| Live check | In replay |
|---|---|
| `NODE_*` (lifecycle `get_state`) | not available: skip, and say so in the header. Recorded `/<node>/transition_event` topics could partly replace it later |
| `NO_CMD_SUBSCRIBER`, `NO_NAV2_VISIBLE`, `SPEED_LIMIT_UNHEARD`, speed-filter publisher checks | graph queries: skip |
| `INFLATION_SMALL` and other parameter checks | skip unless the values are given on the command line |

The header must list the skipped checks and the missing topics. A topic that was never recorded must read as "not in the
bag", never as `*_NONE` or healthy.

## Time

- Rates and staleness use the bag's receive time. A recorder under load drops or delays messages, which looks like a
  stalled publisher; the report should say the findings describe the recording.
- `CLOCK_SKEW` and header-age checks compare stamps with "now". With a simulation bag, use `/clock` from the bag when
  present; if stamps are far from bag time and there is no `/clock`, skip those checks.
- The startup grace counts from the first record. `--startup-grace 0` for a bag cut from the middle of a run.

## Recording

```bash
ros2 bag record --include-hidden-topics /tf /tf_static /odom /scan /map /local_costmap/costmap /cmd_vel /cmd_vel_nav \
  /amcl_pose /rosout /clock /behavior_tree_log /navigate_to_pose/_action/status
```

Hidden topics are needed for the action status. `/tf_static` must be captured with its latched QoS.

## Tests

- Unit: write a tiny bag in the test (scan stops halfway) and assert `SCAN_STALE` starts at the right bag time.
- Consistency: record the fake Nav2 graph while the live doctor watches, replay, and compare the sets of findings.
- Missing-topic bag: no false `*_NONE`.

Open questions: reading `.mcap` needs the storage plugin installed; namespaced bags reuse `--ns`.

Rough effort: 1 to 2 days.
