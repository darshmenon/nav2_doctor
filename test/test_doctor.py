import os, sys
import pytest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from nav2_doctor.doctor import Doctor


def codes(d, now):
    return {f.code for f in d.diagnose(now)}


def healthy(now=0.0):
    d = Doctor()
    d.tf('map', 'odom', now); d.tf('odom', 'base_link', now)
    d.seen('odom', now); d.seen('scan', now)
    for n in ('controller_server', 'planner_server'):
        d.lifecycle[n] = 'active'
    return d


def test_healthy():
    assert codes(healthy(), 1.0) == {'HEALTHY'}


def test_no_tf():
    assert 'TF_NONE' in codes(Doctor(), 1.0)


def test_tf_freeze():
    assert 'TF_FREEZE' in codes(healthy(), 10.0)


def test_single_edge_stale():
    d = healthy()
    d.tf('odom', 'base_link', 9.5)   # odom->base alive, map->odom died
    assert 'TF_EDGE_STALE' in codes(d, 10.0)


def test_inactive_node():
    d = healthy(100.0); d.lifecycle['controller_server'] = 'inactive'
    d.seen('odom', 100.0); d.started = 0.0
    assert 'NODE_INACTIVE' in codes(d, 100.5)


def test_inactive_during_startup_is_warn():
    d = healthy(); d.lifecycle['controller_server'] = 'unconfigured'
    c = codes(d, 1.0)
    assert 'NODE_STARTING' in c and 'NODE_INACTIVE' not in c


def test_flapping():
    d = healthy()
    for t in (0.1, 0.2, 0.3, 0.4):
        d.goal(t)
    assert 'GOAL_FLAPPING' in codes(d, 1.0)


def test_cmd_zero_with_active_goal():
    d = healthy(); d.goal_active = True; d.cmd(0, 0, 0.9)
    assert 'CMD_ZERO' in codes(d, 1.0)


def test_moving_ok():
    d = healthy(); d.goal_active = True; d.cmd(0.2, 0, 0.9)
    assert 'CMD_ZERO' not in codes(d, 1.0)


def test_versions_match():
    import re
    from nav2_doctor.doctor import __version__
    root = os.path.join(os.path.dirname(__file__), '..')
    pkg = re.search(r'<version>(.*?)</version>', open(os.path.join(root, 'package.xml')).read()).group(1)
    setup = re.search(r"version='(.*?)'", open(os.path.join(root, 'setup.py')).read()).group(1)
    assert __version__ == pkg == setup


# ---- edge cases -------------------------------------------------------
from nav2_doctor.doctor import fmt, STALE_S, FLAP_WINDOW_S


def test_leading_slash_frames_normalised():
    d = Doctor(); d.tf('/map', '/odom', 0.0); d.tf('/odom', '/base_link', 0.0)
    assert ('map', 'odom') in d.tf_edges and 'NO_MAP_ODOM' not in codes(d, 0.5)


def test_namespaced_frames_count_as_map_odom():
    d = Doctor(); d.tf('robot1/map', 'robot1/odom', 0.0)
    assert 'NO_MAP_ODOM' not in codes(d, 0.5)


def test_missing_map_odom_warns():
    d = Doctor(); d.tf('odom', 'base_link', 0.0)
    assert 'NO_MAP_ODOM' in codes(d, 0.5)


def test_static_map_odom_counts_and_is_never_stale():
    # explore_localization:=static publishes map->odom once on /tf_static
    d = Doctor(); d.tf_static('map', 'robot2/odom'); d.tf('robot2/odom', 'robot2/base_link', 0.0)
    assert 'NO_MAP_ODOM' not in codes(d, 0.5)
    d.tf('robot2/odom', 'robot2/base_link', 99.0)
    assert 'NO_MAP_ODOM' not in codes(d, 100.0) and 'TF_EDGE_STALE' not in codes(d, 100.0)


def test_stale_boundary():
    d = healthy()
    assert 'TF_FREEZE' not in codes(d, STALE_S - 0.01)
    assert 'TF_FREEZE' in codes(d, STALE_S + 0.5)


def test_flapping_window_expires():
    d = healthy()
    for t in (0.0, 0.1, 0.2, 0.3):
        d.goal(t)
    d.goal(FLAP_WINDOW_S + 5)           # old goals fall out of window
    assert 'GOAL_FLAPPING' not in codes(d, FLAP_WINDOW_S + 5.5)


def test_three_goals_not_flapping():
    d = healthy()
    for t in (0.1, 0.2, 0.3):
        d.goal(t)
    assert 'GOAL_FLAPPING' not in codes(d, 1.0)


def test_no_goal_zero_cmd_is_fine():
    d = healthy(); d.cmd(0, 0, 0.9)
    assert codes(d, 1.0) == {'HEALTHY'}


def test_goal_active_without_cmd_vel():
    d = healthy(); d.goal_active = True
    assert 'NO_CMD_VEL' in codes(d, 1.0)


def test_cmd_vel_stops_while_goal_active():
    d = healthy(); d.goal_active = True
    d.cmd(0.3, 0, 0.0); d.cmd(0, 0, 5.0)
    d.tf('map', 'odom', 5.0); d.tf('odom', 'base_link', 5.0); d.seen('odom', 5.0); d.seen('scan', 5.0)
    assert 'CMD_ZERO' in codes(d, 5.5)


def test_angular_only_counts_as_moving():
    d = healthy(); d.goal_active = True; d.cmd(0.0, 0.5, 0.9)
    assert 'CMD_ZERO' not in codes(d, 1.0)


def test_unreachable_node_warns_not_errors():
    d = healthy(); d.lifecycle['bt_navigator'] = None
    c = {f.code: f.level for f in d.diagnose(1.0)}
    assert c['NODE_MISSING'] == 'WARN' and 'HEALTHY' in c


def test_active_nodes_are_fine():
    d = healthy(); d.lifecycle['bt_navigator'] = 'active'
    assert codes(d, 1.0) == {'HEALTHY'}


def test_hung_lifecycle_server_is_not_healthy():
    d = healthy(100.0)
    d.lifecycle_reply('planner_server', 'active')
    d.lifecycle_asked('planner_server', 94.0)
    d.lifecycle_asked('planner_server', 97.0)          # a later poll must not restart the clock
    d.started = 0.0
    c = {f.code: f.level for f in d.diagnose(100.5)}
    assert c['NODE_UNRESPONSIVE'] == 'ERROR' and 'HEALTHY' not in c


def test_unresponsive_during_startup_is_warn():
    d = healthy(100.0)
    d.started = 90.0
    d.lifecycle_asked('planner_server', 90.0)
    c = {f.code: f.level for f in d.diagnose(100.5)}
    assert c['NODE_UNRESPONSIVE'] == 'WARN' and 'HEALTHY' in c


def test_slow_lifecycle_reply_is_fine():
    d = healthy(100.0)
    d.lifecycle_asked('planner_server', 98.0)
    assert 'NODE_UNRESPONSIVE' not in codes(d, 100.5)


def test_lifecycle_reply_clears_unresponsive():
    d = healthy(100.0)
    d.lifecycle_asked('planner_server', 90.0)
    d.lifecycle_reply('planner_server', 'active')
    assert 'NODE_UNRESPONSIVE' not in codes(d, 100.5)


def test_never_answered_node_is_unresponsive():
    d = healthy(100.0)
    d.lifecycle_asked('bt_navigator', 90.0)
    assert 'NODE_UNRESPONSIVE' in codes(d, 100.5)


def test_unresponsive_node_that_disappears_is_missing():
    d = healthy(100.0)
    d.lifecycle_asked('bt_navigator', 90.0)
    d.lifecycle_gone('bt_navigator')
    c = codes(d, 100.5)
    assert 'NODE_MISSING' in c and 'NODE_UNRESPONSIVE' not in c


def test_costmap_stale_only_when_previously_seen():
    d = healthy()
    assert 'COSTMAP_STALE' not in codes(d, 1.0)
    d.seen('local_costmap', 0.0); d.tf('map', 'odom', 5.0); d.tf('odom', 'base_link', 5.0)
    d.seen('odom', 5.0); d.seen('scan', 5.0)
    assert 'COSTMAP_STALE' in codes(d, 5.5)


def test_scan_and_odom_none_warn():
    d = Doctor(); d.tf('map', 'odom', 0.0)
    c = codes(d, 0.5)
    assert {'ODOM_NONE', 'SCAN_NONE'} <= c


def test_healthy_has_no_errors_or_warns():
    assert [f.level for f in healthy().diagnose(0.5)] == ['OK']


def test_fmt_renders_every_finding():
    d = Doctor()
    out = fmt(d.diagnose(1.0))
    assert 'TF_NONE' in out and out.count('\n') == len(d.diagnose(1.0)) - 1


def test_recovery_clears_errors():
    d = healthy()
    assert 'TF_FREEZE' in codes(d, 10.0)
    d.tf('map', 'odom', 10.0); d.tf('odom', 'base_link', 10.0); d.seen('odom', 10.0); d.seen('scan', 10.0)
    assert codes(d, 10.2) == {'HEALTHY'}


def test_custom_startup_grace():
    d = healthy(); d.startup_s = 0.0; d.started = 0.0
    d.lifecycle['controller_server'] = 'inactive'
    assert 'NODE_INACTIVE' in codes(d, 1.0)


# ---- NO_PROGRESS, tunable thresholds, JSON ------------------------------
def _goal_run(moving, progress_s=15.0):
    d = Doctor(progress_s=progress_s)
    d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        d.pose(i * 0.5 if moving else 1.0, 0.0, float(i))
    return d


def test_no_progress_when_goal_active_and_robot_still():
    assert 'NO_PROGRESS' in [x.code for x in _goal_run(False).diagnose(30.0)]


def test_progress_when_robot_moves():
    assert 'NO_PROGRESS' not in [x.code for x in _goal_run(True).diagnose(30.0)]


def test_no_progress_needs_time_and_active_goal():
    d = Doctor()
    d.set_goal_active(True, 0.0)
    d.pose(0, 0, 0.0); d.pose(0, 0, 5.0)
    assert 'NO_PROGRESS' not in [x.code for x in d.diagnose(5.0)]
    d2 = _goal_run(False)
    d2.set_goal_active(False, 30.0)
    assert 'NO_PROGRESS' not in [x.code for x in d2.diagnose(30.0)]


def test_custom_stale_threshold():
    d = Doctor(stale_s=10.0)
    d.tf('map', 'odom', 0.0); d.tf('odom', 'base_link', 0.0)
    d.pose(0, 0, 0.0); d.seen('scan', 0.0)
    assert 'ODOM_STALE' not in [x.code for x in d.diagnose(5.0)]
    assert 'ODOM_STALE' in [x.code for x in d.diagnose(11.0)]


def test_custom_flap_count():
    d = Doctor(flap_count=2)
    d.goal(0.0); d.goal(1.0)
    assert 'GOAL_FLAPPING' in [x.code for x in d.diagnose(1.0)]


def test_to_json_roundtrip():
    import json
    from nav2_doctor.doctor import to_json
    out = json.loads(to_json(Doctor().diagnose(1.0), 'r1', 123.0))
    assert out['ns'] == 'r1' and out['ok'] is False
    assert out['findings'][0]['code'] == 'TF_NONE'


def test_no_cmd_subscriber():
    d = healthy(); d.cmd(0.2, 0, 0.9); d.cmd_subscribers = 0
    assert 'NO_CMD_SUBSCRIBER' in codes(d, 1.0)
    d.cmd_subscribers = 1
    assert 'NO_CMD_SUBSCRIBER' not in codes(d, 1.0)


def test_cmd_no_motion():
    d = healthy()
    for i in range(0, 80):
        t = i * 0.1
        d.tf('map', 'odom', t); d.tf('odom', 'base_link', t); d.seen('scan', t)
        d.cmd(0.2, 0, t); d.pose(0.0, 0.0, t)
    assert 'CMD_NO_MOTION' in codes(d, 7.9)


def _stuck(range_m):
    d = healthy()
    for i in range(0, 80):
        t = i * 0.1
        d.tf('map', 'odom', t); d.tf('odom', 'base_link', t); d.seen('scan', t); d.scan_min([range_m, 5.0], t)
        d.cmd(0.2, 0, t); d.pose(0.0, 0.0, t)
    return [x for x in d.diagnose(7.9) if x.code == 'CMD_NO_MOTION']


def test_cmd_no_motion_blocked_by_obstacle():
    f = _stuck(0.4)
    assert f and 'blocked' in f[0].msg and '0.40m' in f[0].msg


def test_cmd_no_motion_no_obstacle_keeps_driver_text():
    f = _stuck(3.0)
    assert f and 'chassis/driver' in f[0].msg


def test_cmd_with_motion_ok():
    d = healthy()
    for i in range(0, 80):
        t = i * 0.1
        d.tf('map', 'odom', t); d.tf('odom', 'base_link', t); d.seen('scan', t)
        d.cmd(0.2, 0, t); d.pose(t * 0.2, 0.0, t)
    assert 'CMD_NO_MOTION' not in codes(d, 7.9)


def test_clock_skew():
    d = healthy(); d.tf('odom', 'base_link', 1.0, skew=5.0)
    assert 'CLOCK_SKEW' in codes(d, 1.0)
    d.tf('odom', 'base_link', 1.0, skew=0.01)
    assert 'CLOCK_SKEW' not in codes(d, 1.0)


def test_inflation_small():
    d = healthy(); d.params = {'inflation_radius': 0.1, 'robot_radius': 0.3}
    assert 'INFLATION_SMALL' in codes(d, 1.0)


def test_filter_without_mask_is_inert():
    d = healthy(); d.filter_info('/costmap_filter_info', '/keepout_mask', 0.0); d.filter_pubs['/keepout_mask'] = 0
    assert 'FILTER_NO_MASK' not in codes(d, 1.0)          # still inside the startup grace
    assert 'FILTER_NO_MASK' in codes(d, 100.0)


def test_filter_with_mask_publisher_is_fine():
    d = healthy(); d.filter_info('/costmap_filter_info', '/keepout_mask', 0.0); d.filter_pubs['/keepout_mask'] = 1
    assert 'FILTER_NO_MASK' not in codes(d, 100.0)
    d.filter_pubs['/keepout_mask'] = 0; d.filter_mask_seen.add('/keepout_mask')   # latched mask already received
    assert 'FILTER_NO_MASK' not in codes(d, 100.0)


def test_configured_filters_without_info():
    d = healthy(); d.seen('tf', 0.0); d.started = 0.0
    d.filters_configured = ['keepout_filter']; d.filter_info_pubs = 0
    assert 'FILTER_NO_INFO' not in codes(d, 1.0)
    d.tf('map', 'odom', 99.0); d.tf('odom', 'base_link', 99.0); d.seen('odom', 99.0); d.seen('scan', 99.0)
    assert 'FILTER_NO_INFO' in codes(d, 100.0)
    d.filter_info_pubs = None                              # unknown: say nothing
    assert 'FILTER_NO_INFO' not in codes(d, 100.0)


def test_nothing_visible_hint():
    d = Doctor(); d.lifecycle = {'controller_server': None}
    assert 'NO_NAV2_VISIBLE' in codes(d, 1.0)



def test_every_code_has_hint():
    import re
    from nav2_doctor.doctor import HINTS
    src = open(os.path.join(os.path.dirname(__file__), '..', 'nav2_doctor', 'doctor.py')).read()
    for code in set(re.findall(r"Finding\('(?:ERROR|WARN)', f?'([A-Z_]+)'", src)):
        assert code in HINTS, code


def test_fmt_hints_and_json():
    import json
    from nav2_doctor.doctor import fmt, to_json
    f = Doctor().diagnose(1.0)
    assert '->' in fmt(f, hints=True) and '->' not in fmt(f)
    assert json.loads(to_json(f, '', 0))['findings'][0]['hint']


def test_amcl_uncertain():
    d = healthy(); d.amcl(0.9, 0.1, 0.5)
    assert 'AMCL_UNCERTAIN' in codes(d, 1.0)


def test_amcl_confident():
    d = healthy(); d.amcl(0.05, 0.05, 0.5)
    assert 'AMCL_UNCERTAIN' not in codes(d, 1.0)


def test_recovery_loop():
    d = healthy()
    for t, n in ((1, 'Spin'), (5, 'BackUp'), (9, 'Wait'), (10, 'ComputePathToPose')):
        d.recovery(n, t)
    assert 'RECOVERY_LOOP' in codes(d, 10.5)


def test_recovery_loop_expires():
    d = healthy(200.0)
    for t in (1, 5, 9):
        d.recovery('Spin', t)
    d.recovery('Spin', 200.0)   # prunes old entries
    assert 'RECOVERY_LOOP' not in codes(d, 200.5)


def test_inscribed_radius():
    from nav2_doctor.doctor import inscribed_radius
    assert abs(inscribed_radius('[[0.3,0.2],[0.3,-0.2],[-0.3,-0.2],[-0.3,0.2]]') - 0.2) < 1e-9
    assert inscribed_radius('[]') is None and inscribed_radius('junk') is None


def test_readiness_verdict():
    from nav2_doctor.doctor import Finding, readiness_verdict
    assert 'NOT READY' in readiness_verdict([Finding('ERROR', 'TF_EDGE_STALE', 'x'), Finding('WARN', 'W', 'y')])
    assert 'TF_EDGE_STALE' in readiness_verdict([Finding('ERROR', 'TF_EDGE_STALE', 'x')])
    v = readiness_verdict([Finding('WARN', 'RECOVERY_LOOP', 'y')])
    assert 'READY' in v and 'NOT' not in v and 'RECOVERY_LOOP' in v
    assert 'READY' in readiness_verdict([Finding('OK', 'HEALTHY', 'ok')])


def _idle(d, upto, cmd=False, goal=False):
    for i in range(0, int(upto * 2)):
        t = i * 0.5
        d.tf('map', 'odom', t); d.tf('odom', 'base_link', t); d.seen('scan', t); d.pose(0.0, 0.0, t)
        if cmd:
            d.cmd(0.2, 0, t)
        if goal:
            d.set_goal_active(True, t)


def test_idle_no_goals_flagged():
    d = healthy()
    _idle(d, 70)
    assert 'IDLE_NO_GOALS' in codes(d, 70)


def test_idle_no_goals_not_before_grace():
    d = healthy()
    _idle(d, 20)
    assert 'IDLE_NO_GOALS' not in codes(d, 20)


def test_idle_no_goals_cleared_by_goal_or_motion():
    d = healthy(); _idle(d, 70, goal=True)
    assert 'IDLE_NO_GOALS' not in codes(d, 70)
    d = healthy(); _idle(d, 70, cmd=True)
    assert 'IDLE_NO_GOALS' not in codes(d, 70)


def _map_run(free_at, secs=70, cmd=True):
    d = healthy()
    for i in range(0, secs * 2):
        t = i * 0.5
        d.tf('map', 'odom', t); d.tf('odom', 'base_link', t); d.seen('scan', t); d.pose(0.0, 0.0, t)
        if cmd:
            d.cmd(0.0, 0.5, t)
        if i % 4 == 0:
            d.map_msg(free_at(t), t)
    return d


def test_map_stall_flagged_when_map_frozen_while_driving():
    d = _map_run(lambda t: 1319)
    assert 'MAP_STALL' in codes(d, 69.5)


def test_map_stall_not_flagged_when_map_grows():
    d = _map_run(lambda t: 1319 + int(t * 200))
    assert 'MAP_STALL' not in codes(d, 69.5)


def test_map_stall_not_flagged_when_robot_idle():
    d = _map_run(lambda t: 1319, cmd=False)
    assert 'MAP_STALL' not in codes(d, 69.5)


def test_scan_tf_ahead_flagged():
    d = healthy()
    d.tf('map', 'odom', 1.0); d.tf('odom', 'base_link', 1.0); d.seen('scan', 1.0)
    d.stamps(scan=20.0, tf=18.8)
    assert 'SCAN_TF_AHEAD' in codes(d, 1.0)


def test_scan_tf_small_lead_ok():
    d = healthy()
    d.tf('map', 'odom', 1.0); d.tf('odom', 'base_link', 1.0); d.seen('scan', 1.0)
    d.stamps(scan=20.008, tf=20.0)
    assert 'SCAN_TF_AHEAD' not in codes(d, 1.0)


def test_recovery_ignores_control_nodes():
    d = healthy()
    for i, n in enumerate(['NavigateRecovery', 'FollowPathRecovery', 'RecoveryActions', 'RecoveryFallback',
                           'ComputePathRecovery', 'ExploreNavigateRecovery']):
        d.recovery(n, 1.0 + i)
    d.tf('map', 'odom', 7.0); d.tf('odom', 'base_link', 7.0); d.seen('scan', 7.0)
    assert 'RECOVERY_LOOP' not in codes(d, 7.0)


def test_recovery_counts_real_behaviours():
    d = healthy()
    for i, n in enumerate(['Spin', 'BackUp', 'Wait', 'local_costmap/clear_entirely_local_costmap']):
        d.recovery(n, 1.0 + i)
    d.tf('map', 'odom', 6.0); d.tf('odom', 'base_link', 6.0); d.seen('scan', 6.0)
    assert 'RECOVERY_LOOP' in codes(d, 6.0)


def test_tf_belongs_to_namespace_prefix():
    from nav2_doctor.doctor import tf_belongs_to
    assert tf_belongs_to('robot1', 'map', 'robot1/odom')
    assert tf_belongs_to('/robot1', 'robot1/odom', 'robot1/base_link')
    assert not tf_belongs_to('robot1', 'map', 'robot2/odom')
    assert not tf_belongs_to('robot1', 'robot10/odom', 'robot10/base_link')


def _rotation_run(yaw_per_s, goal=True, cmd=False):
    d = Doctor()
    if goal:
        d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        if cmd:
            d.cmd(0.0, 0.5, float(i))
        d.pose(0.0, 0.0, float(i), yaw=yaw_per_s * i)
    return d


def test_rotating_in_place_is_not_no_progress():
    assert 'NO_PROGRESS' not in [x.code for x in _rotation_run(0.3).diagnose(30.0)]


def test_unknown_yaw_keeps_the_old_behaviour():
    d = Doctor()
    d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        d.pose(0.0, 0.0, float(i))          # no yaw given
    assert 'NO_PROGRESS' in [x.code for x in d.diagnose(30.0)]


def test_tiny_yaw_jitter_is_still_no_progress():
    d = Doctor()
    d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        d.pose(0.0, 0.0, float(i), yaw=0.01 * (i % 2))
    assert 'NO_PROGRESS' in [x.code for x in d.diagnose(30.0)]


def test_yaw_threshold_is_tunable():
    d = Doctor(progress_yaw=1.0)
    d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        d.pose(0.0, 0.0, float(i), yaw=0.01 * i)     # 0.3 rad over the window: below 1.0
    assert 'NO_PROGRESS' in [x.code for x in d.diagnose(30.0)]


def test_yaw_wraps_around_pi():
    import math
    d = Doctor()
    d.set_goal_active(True, 0.0)
    for i in range(0, 31):
        d.pose(0.0, 0.0, float(i), yaw=math.pi - 0.005 + 0.01 * (i % 2))   # crosses +-pi, tiny real change
    assert 'NO_PROGRESS' in [x.code for x in d.diagnose(30.0)]


def test_spinning_with_cmd_vel_is_not_cmd_no_motion():
    d = _rotation_run(0.3, goal=False, cmd=True)
    assert 'CMD_NO_MOTION' not in [x.code for x in d.diagnose(30.0)]
    still = Doctor()
    for i in range(0, 31):
        still.cmd(0.0, 0.5, float(i)); still.pose(0.0, 0.0, float(i), yaw=0.0)
    assert 'CMD_NO_MOTION' in [x.code for x in still.diagnose(30.0)]


def test_diagnostics_topic_and_yaw_helpers():
    from types import SimpleNamespace as NS
    from nav2_doctor.doctor import diagnostics_topic, yaw_of
    assert diagnostics_topic('') == '/diagnostics'
    assert diagnostics_topic('robot1') == '/robot1/diagnostics'
    assert diagnostics_topic('/robot1/') == '/robot1/diagnostics'
    import math
    q = NS(x=0.0, y=0.0, z=math.sin(0.4), w=math.cos(0.4))
    assert abs(yaw_of(q) - 0.8) < 1e-9


def test_reference_time_uses_sim_clock_only_while_it_is_live():
    from nav2_doctor.doctor import reference_time
    assert reference_time(1.8e9) == 1.8e9                         # no /clock: wall clock
    assert reference_time(1.8e9, sim_time=42.0, sim_age=0.5) == 42.0   # sim running: stamps are sim time
    assert reference_time(1.8e9, sim_time=42.0, sim_age=5.0) is None   # /clock went quiet: nothing to compare


def test_frozen_sim_clock_reports_stalled_not_skew():
    d = healthy()
    assert 'CLOCK_STALLED' not in codes(d, 1.0)       # no /clock at all (real robot)
    d.sim_clock(1.0)
    assert 'CLOCK_STALLED' not in codes(d, 1.5)
    found = codes(d, 30.0)
    assert 'CLOCK_STALLED' in found and 'CLOCK_SKEW' not in found
    d.sim_clock(30.0)
    assert 'CLOCK_STALLED' not in codes(d, 30.0)      # clears when the sim resumes


def test_sim_stamps_do_not_raise_clock_skew_but_wall_stamps_under_sim_do():
    from nav2_doctor.doctor import reference_time
    d = healthy()
    d.tf('odom', 'base_link', 1.0, skew=reference_time(1.8e9, 100.0, 0.1) - 99.9)   # sim stamp vs sim clock
    assert 'CLOCK_SKEW' not in codes(d, 1.0)
    d.tf('odom', 'base_link', 1.0, skew=reference_time(1.8e9, 100.0, 0.1) - 1.8e9)  # wall stamp under a sim clock
    assert 'CLOCK_SKEW' in codes(d, 1.0)


def test_classify_log_names_the_common_nav2_errors():
    from nav2_doctor.doctor import classify_log
    cases = {
        'Failed to make progress': 'LOG_NO_PROGRESS',
        'Sensor origin at (0.1, 0.2, 2.0) is out of map bounds. The costmap cannot raytrace for it.': 'LOG_SENSOR_OUT_OF_BOUNDS',
        'Invalid frame ID "odom" passed to canTransform': 'LOG_TF_LOOKUP',
        'Timed out waiting for transform from base_link to odom to become available': 'LOG_TF_LOOKUP',
        'Could not find a connection between map and base_link': 'LOG_TF_LOOKUP',
        'Extrapolation Error: Lookup would require extrapolation into the future': 'LOG_TF_LOOKUP',
        'Failed to create a plan from potential when a legal potential was found': 'LOG_PLAN_FAILED',
        'Control loop missed its desired rate of 20.0000Hz': 'LOG_LOOP_SLOW',
    }
    for text, code in cases.items():
        assert classify_log(text) == code, text
    assert classify_log('Received a goal, begin computing control effort') is None


def test_log_finding_counts_repeats_and_expires():
    d = healthy(2.9)
    d.log('Failed to make progress', 1.0)
    d.log('Failed to make progress', 2.0)
    d.log('unrelated info line', 2.0)
    found = {f.code: f for f in d.diagnose(3.0)}
    assert found['LOG_NO_PROGRESS'].level == 'WARN' and found['LOG_NO_PROGRESS'].msg.startswith('2x')
    assert 'HEALTHY' in found                                   # a warning alone is not a stall
    d2 = healthy(100.0)
    d2.logs = d.logs
    assert 'LOG_NO_PROGRESS' not in codes(d2, 100.0)            # older than the window: gone


def test_every_log_code_has_a_hint():
    from nav2_doctor.doctor import LOG_PATTERNS, HINTS
    assert all(code in HINTS for _, code in LOG_PATTERNS)


def test_cmd_vel_going_silent_while_goal_active_is_no_cmd_vel_not_cmd_zero():
    # found by the 9-fault scoreboard (2026-11-22): pausing controller_server mid-goal stops cmd_vel entirely, but the
    # doctor said CMD_ZERO ("cmd_vel is zero") because cmd_vel had been seen before. Silence is NO_CMD_VEL.
    d = healthy(); d.goal_active = True
    d.cmd(0.3, 0, 0.0)                                   # was driving, then nothing
    d.tf('map', 'odom', 5.0); d.tf('odom', 'base_link', 5.0); d.seen('odom', 5.0); d.seen('scan', 5.0)
    c = codes(d, 5.5)
    assert 'NO_CMD_VEL' in c and 'CMD_ZERO' not in c
    # a zero command that IS being published stays CMD_ZERO, and a recent non-zero one stays healthy
    d.cmd(0, 0, 5.4)
    assert 'CMD_ZERO' in codes(d, 5.5) and 'NO_CMD_VEL' not in codes(d, 5.5)
    d.cmd(0.3, 0, 5.45)
    assert 'CMD_ZERO' not in codes(d, 5.5) and 'NO_CMD_VEL' not in codes(d, 5.5)


def test_nan_amcl_covariance_is_uncertain_not_healthy():
    # NaN > threshold is False, so a diverged AMCL (NaN covariance) used to be reported as HEALTHY
    d = healthy(); d.amcl(float('nan'), float('nan'), 0.5)
    c = codes(d, 1.0)
    assert 'AMCL_UNCERTAIN' in c
    d = healthy(); d.amcl(0.01, 0.01, 0.5)
    assert 'AMCL_UNCERTAIN' not in codes(d, 1.0)


def test_silent_controller_output_is_caught_even_while_the_smoother_keeps_cmd_vel_alive():
    # scoreboard run 3 probe (2026-11-23): pausing controller_server 3 s silences /cmd_vel_nav for ~2.7 s, but
    # velocity_smoother keeps /cmd_vel going ~1.2 s longer, so /cmd_vel itself is silent < stale_s (2.0 s) and was missed.
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.cmd_nav(1.0)                                       # controller's last output
    d.cmd(0.3, 0, 2.2)                                   # smoother still repeating it
    d.tf('map', 'odom', 3.6); d.tf('odom', 'base_link', 3.6); d.seen('odom', 3.6); d.seen('scan', 3.6)
    assert 'NO_CMD_VEL' in codes(d, 3.6)                 # /cmd_vel age 1.4 s (< 2.0) but controller output age 2.6 s
    d.cmd_nav(3.5)                                       # controller resumed
    assert 'NO_CMD_VEL' not in codes(d, 3.6)


def test_controller_output_check_stays_quiet_without_cmd_vel_nav_or_right_after_a_new_goal():
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.cmd(0.3, 0, 3.4)                                   # stack that never publishes /cmd_vel_nav: no extra finding
    d.tf('map', 'odom', 3.5); d.tf('odom', 'base_link', 3.5); d.seen('odom', 3.5); d.seen('scan', 3.5)
    assert 'NO_CMD_VEL' not in codes(d, 3.5)
    d2 = healthy(); d2.cmd_nav(0.0); d2.cmd(0.3, 0, 3.4)
    d2.goal_active = True; d2.goal_since = 3.0           # a new goal 0.5 s ago: the controller has not started yet
    d2.tf('map', 'odom', 3.5); d2.tf('odom', 'base_link', 3.5); d2.seen('odom', 3.5); d2.seen('scan', 3.5)
    assert 'NO_CMD_VEL' not in codes(d2, 3.5)


def test_missing_ros_gives_a_readable_error_not_a_traceback(monkeypatch, capsys):
    # a pip install gets the doctor but not rclpy (that comes from the ROS install): say so instead of ModuleNotFoundError
    import sys
    import pytest
    from nav2_doctor import doctor
    monkeypatch.setitem(sys.modules, 'rclpy', None)       # makes `import rclpy` raise ImportError
    with pytest.raises(SystemExit) as e:
        doctor.main([])
    assert e.value.code == 2
    err = capsys.readouterr().err
    assert 'ROS 2' in err and 'setup.bash' in err


def _driving(d, now):
    d.tf('map', 'odom', now); d.tf('odom', 'base_link', now); d.seen('odom', now); d.seen('scan', now)
    d.cmd(0.3, 0, now - 0.05)


def test_recovery_behaviour_silencing_cmd_vel_nav_is_not_a_hung_controller():
    # spin / backup publish straight to /cmd_vel, so /cmd_vel_nav is quiet for seconds while all is well
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.bt_status('FollowPath', 'RUNNING', 1.0); d.cmd_nav(4.0)
    d.bt_status('FollowPath', 'FAILURE', 4.1); d.bt_status('Spin', 'RUNNING', 4.2)
    _driving(d, 9.0)
    assert 'NO_CMD_VEL' not in codes(d, 9.0)


def test_short_controller_stall_is_caught_while_follow_path_is_running():
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.bt_status('FollowPath', 'RUNNING', 1.0); d.cmd_nav(5.0)
    _driving(d, 6.2)
    assert 'NO_CMD_VEL' in codes(d, 6.2)                 # 1.2 s of silence: over the 1.0 s controller threshold
    d.cmd_nav(6.25); _driving(d, 6.5)
    assert 'NO_CMD_VEL' not in codes(d, 6.5)


def test_follow_path_restart_gets_a_grace_period():
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.cmd_nav(2.0); d.bt_status('FollowPath', 'RUNNING', 9.5)   # restarted 0.5 s ago, last output long ago
    _driving(d, 10.0)
    assert 'NO_CMD_VEL' not in codes(d, 10.0)


def test_without_bt_log_the_controller_check_keeps_the_conservative_threshold():
    d = healthy(); d.goal_active = True; d.goal_since = 0.0
    d.cmd_nav(5.0); _driving(d, 6.2)
    assert 'NO_CMD_VEL' not in codes(d, 6.2)
    _driving(d, 7.2)
    assert 'NO_CMD_VEL' in codes(d, 7.2)


def _speed_mask(data):
    d = healthy(); d.filter_info('/speed_info', '/speed_mask', 0.0, ftype=1, base=100.0, multiplier=-1.0)
    d.filter_mask('/speed_mask', data, '/speed_info')
    return codes(d, 1.0)


def test_inverted_speed_mask_is_flagged():
    assert 'FILTER_MOSTLY_SLOW' in _speed_mask([82] * 90 + [0] * 10)


def test_speed_limit_of_zero_is_flagged_as_no_limit():
    assert 'FILTER_BAD_LIMIT' in _speed_mask([100] * 5 + [0] * 95)


def test_sane_speed_mask_and_keepout_mask_are_quiet():
    found = _speed_mask([0] * 80 + [40] * 15 + [80] * 5 + [-1] * 3)
    assert 'FILTER_BAD_LIMIT' not in found and 'FILTER_MOSTLY_SLOW' not in found
    d = healthy(); d.filter_info('/k', '/km', 0.0, ftype=0)
    d.filter_mask('/km', [100] * 10, '/k')
    assert not d.filter_stats


DWB = {'max_speed_xy': 0.15, 'min_speed_xy': 0.08, 'max_vel_theta': 0.4, 'min_speed_theta': 0.3}


def _limit(value, dwb=DWB):
    d = healthy(); d.dwb = dwb
    d.filter_info('/speed_info', '/speed_mask', 0.0, ftype=1, base=100.0, multiplier=-1.0)
    d.filter_mask('/speed_mask', [0] * 90 + [value] * 10, '/speed_info')
    return [x for x in d.diagnose(1.0) if x.code == 'FILTER_BELOW_MIN_SPEED']


def test_speed_limit_under_dwb_minimums():
    assert 'rejects every sample' in _limit(95)[0].msg          # 5%
    assert 'loses motions' in _limit(40)[0].msg                 # 60%: turning only
    assert not _limit(20)                                       # 80%
    assert not _limit(95, dwb={})                               # not DWB: say nothing


def test_map_reset_and_regrowth_is_not_a_map_stall():
    from nav2_doctor.doctor import MAP_WIN_S
    d = healthy()
    end = int(MAP_WIN_S)
    for s in range(end + 1):
        d.cmd(0.2, 0.0, float(s))
        free = 26000 if s < 5 else 1000 + 100 * s      # reset at s=5, then regrowing
        d.map_msg(free, float(s))
    assert 'MAP_STALL' not in codes(d, float(end))


def test_scan_frame_without_tf_to_base():
    d = healthy()
    d.stamps(scan_frame='laser')
    assert 'SCAN_FRAME_NO_TF' in codes(d, 0.5)
    d.tf_static('base_link', 'laser')
    assert 'SCAN_FRAME_NO_TF' not in codes(d, 0.5)
    d2 = healthy()
    d2.tf_static('base_footprint', 'base_link'); d2.tf('base_link', 'lidar', 0.0)
    d2.stamps(scan_frame='/lidar')
    assert 'SCAN_FRAME_NO_TF' not in codes(d2, 0.5)


def test_speed_limit_topic_controller_does_not_subscribe_to():
    d = healthy()
    d.speed_limits(['/gs/speed_limit'], ['/speed_limit'], 0.0)
    assert 'SPEED_LIMIT_UNHEARD' not in codes(d, 0.0)      # startup grace
    d.speed_limits(['/gs/speed_limit'], ['/speed_limit'], d.startup_s)
    found = [f for f in d.diagnose(d.startup_s) if f.code == 'SPEED_LIMIT_UNHEARD']
    assert '/gs/speed_limit' in found[0].msg and '/speed_limit' in found[0].msg
    d.speed_limits(['/gs/speed_limit'], ['/gs/speed_limit'], d.startup_s)      # fixed
    assert 'SPEED_LIMIT_UNHEARD' not in codes(d, d.startup_s)


@pytest.mark.parametrize('published, heard', [
    ([], ['/speed_limit']),                                    # nothing publishes a limit
    (['/gs/speed_limit'], []),                                 # controller_server not visible / not configured
    (['/gs/speed_limit', '/speed_limit'], ['/speed_limit']),   # relayed onto the topic it listens to
])
def test_speed_limit_topic_check_stays_quiet(published, heard):
    d = healthy()
    d.speed_limits(published, heard, 0.0)
    assert 'SPEED_LIMIT_UNHEARD' not in codes(d, d.startup_s)


@pytest.mark.parametrize('ns', ['', '/robot1'])
def test_speed_limit_graph_reads_only_this_robot(ns):
    from types import SimpleNamespace as N
    from nav2_doctor.doctor import speed_limit_graph
    mine, root = f'{ns}/gs/speed_limit', ns or '/'
    pubs = {mine: [N(node_namespace=f'{ns}/global_costmap')], f'{ns}/speed_limit': []}
    subs = {mine: [N(node_name='rviz', node_namespace=root)],
            f'{ns}/speed_limit': [N(node_name='controller_server', node_namespace=root),
                                  N(node_name='controller_server', node_namespace='/other')]}
    node = N(get_topic_names_and_types=lambda: [(t, ['nav2_msgs/msg/SpeedLimit']) for t in pubs] + [('/scan', ['x'])],
             get_publishers_info_by_topic=pubs.__getitem__, get_subscriptions_info_by_topic=subs.__getitem__)
    assert speed_limit_graph(node, ns) == ([mine], [f'{ns}/speed_limit'])


def test_two_masks_on_one_info_topic_are_flagged():
    d = healthy()
    d.filter_info('/costmap_filter_info', '/keepout_mask', 0.0, ftype=0)
    d.filter_info('/costmap_filter_info', '/speed_mask', 0.1, ftype=1, base=100.0, multiplier=-1.0)
    assert 'FILTER_INFO_SHARED' in codes(d, 1.0)


def test_separate_info_topics_or_repeated_info_are_not_shared():
    d = healthy()
    d.filter_info('/keepout_info', '/keepout_mask', 0.0, ftype=0)
    d.filter_info('/speed_info', '/speed_mask', 0.0, ftype=1, base=100.0, multiplier=-1.0)
    d.filter_info('/speed_info', '/speed_mask', 5.0, ftype=1, base=100.0, multiplier=-1.0)
    assert 'FILTER_INFO_SHARED' not in codes(d, 6.0)


def test_mask_identical_to_map_is_flagged_and_a_real_mask_is_not():
    from nav2_doctor.doctor import grid_sig

    class G:
        class info:
            width, height, resolution = 4, 2, 0.05
        def __init__(self, data):
            self.data = data
    walls = G([0, 100, 100, 0, -1, 0, 100, 0])
    d = healthy()
    d.filter_info('/k', '/km', 0.0, ftype=0)
    d.map_msg(3, 0.0, grid_sig(walls))
    d.filter_mask('/km', walls.data, '/k', grid_sig(walls))
    assert 'FILTER_MASK_IS_MAP' in codes(d, 1.0)
    d.filter_mask('/km', [0] * 8, '/k', grid_sig(G([0] * 8)))
    assert 'FILTER_MASK_IS_MAP' not in codes(d, 1.0)
    d.filter_mask('/km', [0, 100, 0, 0, 0, 0, 0, 0], '/k', grid_sig(G([0, 100, 0, 0, 0, 0, 0, 0])))
    assert 'FILTER_MASK_IS_MAP' not in codes(d, 1.0)


def test_no_cmd_vel_waits_a_moment_after_a_goal_starts():
    # blocked_bag control: the goal was accepted 0.04 s before the report and the first cmd_vel came 0.06 s later
    d = Doctor()
    d.set_goal_active(True, 10.0)
    assert 'NO_CMD_VEL' not in [x.code for x in d.diagnose(10.04)]
    assert 'NO_CMD_VEL' in [x.code for x in d.diagnose(12.0)]



def test_hardware_diagnostics_become_findings():
    d = Doctor(startup_s=0.0)
    d.tf('map', 'odom', 99.9); d.tf('odom', 'base_link', 99.9); d.seen('odom', 99.9); d.seen('scan', 99.9)
    d.hw_status('lidar: temperature', 2, 'too hot', 99.0)
    d.hw_status('nav2_doctor/NO_PROGRESS', 2, 'ours', 99.0)     # own output is ignored
    d.hw_status('battery', 0, 'fine', 99.0)
    f = d.diagnose(99.9)
    assert [(x.level, x.code) for x in f] == [('ERROR', 'HW_DIAG')] and 'lidar' in f[0].msg
    assert not d._hw_diag_findings(200.0)        # old entries expire


def test_to_json_has_shared_doctor_schema_beside_old_keys():
    import json
    from nav2_doctor.doctor import to_json
    out = json.loads(to_json(Doctor().diagnose(1.0), 'r1', 123.0))
    assert out['schema_version'] == 1 and out['tool'] == 'nav2_doctor' and out['version']
    assert out['status'] == 'error' and out['exit_code'] == 1 and out['ok'] is False
    f = out['findings'][0]
    assert f['code'] == 'TF_NONE' and f['severity'] == 'error' and f['message'] == f['msg'] and f['evidence'] == {}
    assert f['level'] == 'ERROR' and 'hint' in f


def test_map_walls_lost_is_reported_then_expires():
    d = Doctor(startup_s=0.0)
    d.tf('map', 'odom', 99.9); d.tf('odom', 'base_link', 99.9); d.seen('odom', 99.9); d.seen('scan', 99.9)
    d.map_msg(5000, 90.0, None, 1000)
    d.map_msg(5200, 95.0, None, 900)          # 10% drop: normal
    assert 'MAP_WALLS_LOST' not in {x.code for x in d.diagnose(99.9)}
    d.map_msg(5200, 99.0, None, 400)          # 55% drop at once
    f = [x for x in d.diagnose(99.9) if x.code == 'MAP_WALLS_LOST']
    assert f and '900 -> 400' in f[0].msg
    assert 'MAP_WALLS_LOST' not in {x.code for x in d.diagnose(99.0 + 31)}


def test_small_early_maps_do_not_trigger_walls_lost():
    d = Doctor(startup_s=0.0)
    d.map_msg(100, 1.0, None, 100)
    d.map_msg(100, 2.0, None, 10)
    assert d.map_walls_lost is None
