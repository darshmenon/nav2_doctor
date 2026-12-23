#!/usr/bin/env python3
"""Offline recall for the pauses nav2_fault_inject leaves on a Nav2 graph.

No ROS, no simulator, no robot. Each row feeds the real Doctor the topic symptoms of one pause
and checks the code that pause should produce. This is not a Gazebo measurement; the live maze
numbers stay in the README.

    nav2_doctor --scorecard
"""
from nav2_doctor.doctor import NAV2_NODES, Doctor

NOW = 100.0


def _stack(now=NOW):
    """A goal in progress, every stream fresh, every Nav2 server answering active."""
    d = Doctor()
    d.started = 0.0
    d.tf('map', 'odom', now)
    d.tf('odom', 'base_link', now)
    d.pose(2.0, 0.0, now, 0.0)
    d.seen('scan', now)
    d.seen('local_costmap', now)
    d.cmd(0.3, 0.0, now)
    d.cmd_nav(now)
    d.bt_status('FollowPath', 'RUNNING', now - 5.0)
    d.set_goal_active(True, now - 2.0)
    for n in NAV2_NODES:
        d.lifecycle_reply(n, 'active')
    return d


def _pause_bridge():
    """Sim bridge paused: scan, odom and map->odom stop; the robot's own TF keeps publishing."""
    d = _stack(NOW - 3.5)
    d.tf('odom', 'base_link', NOW)
    d.cmd(0.3, 0.0, NOW)
    d.cmd_nav(NOW)
    d.seen('local_costmap', NOW)
    return d


def _pause_slam():
    """SLAM paused: map->odom stops, wheel odom and the scan keep going.

    The edge time is written directly. Feeding an old stamp through tf() would also move the
    /tf receipt time backwards and look like the whole tree froze.
    """
    d = _stack()
    d.tf_edges[('map', 'odom')] = NOW - 3.5
    return d


def _pause_costmap():
    d = _stack()
    d.last['local_costmap'] = NOW - 3.5
    return d


def _pause_controller():
    """controller_server paused: its output stops, the smoother still repeats cmd_vel, get_state hangs."""
    d = _stack()
    d.cmd_nav(NOW - 2.6)
    d.lifecycle_asked('controller_server', NOW - 8.0)
    return d


def _pause_server(name):
    d = _stack()
    d.lifecycle_asked(name, NOW - 8.0)
    return d


# (fault, what a pause of that node does, code the doctor must print)
CASES = (
    ('quiet', 'no fault: every stream fresh and every server active', 'HEALTHY', _stack),
    ('parameter_bridge', 'scan, odom and map->odom stop together', 'SCAN_STALE', _pause_bridge),
    ('slam_toolbox', 'map->odom stops while odom->base_link stays alive', 'TF_EDGE_STALE', _pause_slam),
    ('local_costmap', 'the local costmap stops updating', 'COSTMAP_STALE', _pause_costmap),
    ('controller_server', 'controller output stops; the smoother still repeats cmd_vel', 'NO_CMD_VEL', _pause_controller),
    ('planner_server', 'get_state stops answering', 'NODE_UNRESPONSIVE', lambda: _pause_server('planner_server')),
    ('bt_navigator', 'get_state stops answering', 'NODE_UNRESPONSIVE', lambda: _pause_server('bt_navigator')),
    ('behavior_server', 'get_state stops answering', 'NODE_UNRESPONSIVE', lambda: _pause_server('behavior_server')),
    ('smoother_server', 'get_state stops answering', 'NODE_UNRESPONSIVE', lambda: _pause_server('smoother_server')),
    ('waypoint_follower', 'get_state stops answering', 'NODE_UNRESPONSIVE', lambda: _pause_server('waypoint_follower')),
)


def run():
    """Return one dict per case: fault, expect, hit, extra error codes."""
    rows = []
    for fault, _what, expect, build in CASES:
        found = build().diagnose(NOW)
        codes = {f.code for f in found}
        errors = sorted(f.code for f in found if f.level == 'ERROR')
        if expect == 'HEALTHY':
            hit = codes == {'HEALTHY'}
            extra = errors
        else:
            hit = expect in codes
            extra = [c for c in errors if c != expect]
        rows.append(dict(fault=fault, expect=expect, hit=hit, extra=extra))
    return rows


def report(rows):
    """Print the table. Return 0 when every fault is named and the quiet row stays healthy."""
    print('nav2_doctor scorecard: topic symptoms of a nav2_fault_inject pause, no robot')
    print(f'{"fault":<22} {"expected":<18} result')
    named = 0
    for r in rows:
        mark = 'named' if r['hit'] else 'MISSED'
        if r['fault'] != 'quiet' and r['hit']:
            named += 1
        suffix = ''
        if r['fault'] == 'quiet' and not r['hit']:
            suffix = '  false alarm: ' + ', '.join(r['extra'])
        elif r['extra'] and r['fault'] != 'quiet':
            suffix = '  also ' + ', '.join(r['extra'])
        print(f'{r["fault"]:<22} {r["expect"]:<18} {mark}{suffix}')
    faults = len(rows) - 1
    print(f'{named}/{faults} faults named')
    return 0 if named == faults and rows[0]['hit'] else 1


def main(argv=None):
    return report(run())


if __name__ == '__main__':
    raise SystemExit(main())
