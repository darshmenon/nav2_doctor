"""Run the real CLI against a synthetic ROS graph (no sim). Needs a sourced ROS 2 env."""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from action_msgs.msg import GoalStatus, GoalStatusArray  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from geometry_msgs.msg import Twist, TransformStamped  # noqa: E402
from lifecycle_msgs.srv import GetState  # noqa: E402
from nav_msgs.msg import Odometry, OccupancyGrid  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

try:    # nav2_msgs is not in ros-base (CI image); only the costmap filter tests need it
    from nav2_msgs.msg import CostmapFilterInfo
except ImportError:
    CostmapFilterInfo = None
needs_nav2_msgs = pytest.mark.skipif(CostmapFilterInfo is None, reason='nav2_msgs not installed')

ROOT = os.path.join(os.path.dirname(__file__), '..')
NODES = ['controller_server', 'planner_server', 'bt_navigator',
         'behavior_server', 'smoother_server', 'waypoint_follower']
_domain = [140]


class FakeNav2(Node):
    """cfg keys: ns, stop_odom_tf/stop_all_tf/stop_odom/stop_scan (seconds), inactive (node name),
    goal ('none'|'executing'|'flap'|'sequence'), cmd ('zero'|'move'|'spin'),
    diag_topics (list of topics to listen on for DiagnosticArray)"""

    def __init__(self, cfg):
        super().__init__('fake_nav2')
        self.cfg, self.t0 = cfg, time.monotonic()
        ns = ('/' + cfg['ns']) if cfg.get('ns') else ''
        self.tf_pub = self.create_publisher(TFMessage, f'{ns}/tf', 100)
        self.odom_pub = self.create_publisher(Odometry, f'{ns}/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, f'{ns}/scan', 10)
        self.cmd_pub = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        if cfg.get('subscriber', True):   # stands in for the base driver
            self.create_subscription(Twist, f'{ns}/cmd_vel', lambda m: None, 10)
        self.st_pub = self.create_publisher(GoalStatusArray, f'{ns}/navigate_to_pose/_action/status', 10)
        self.silent = Node('fake_hung')   # never spun: its service is discoverable but never answers
        for n in NODES:
            owner = self.silent if cfg.get('hung') == n else self
            owner.create_service(GetState, f'{ns}/{n}/get_state', lambda rq, rs, n=n: self._state(n, rs))
        if cfg.get('filter'):   # 'no_mask': filter info only; 'ok': info and the (latched) mask
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.info_pub = self.create_publisher(CostmapFilterInfo, f'{ns}/costmap_filter_info', latched)
            self.info_pub.publish(CostmapFilterInfo(filter_mask_topic=f'{ns}/keepout_mask'))
            if cfg['filter'] == 'shared':   # two info servers on one topic, each naming its own mask
                self.info_pub2 = self.create_publisher(CostmapFilterInfo, f'{ns}/costmap_filter_info', latched)
                self.info_pub2.publish(CostmapFilterInfo(type=1, filter_mask_topic=f'{ns}/speed_mask'))
            if cfg['filter'] == 'mask_is_map':   # the mask server was given the navigation map
                grid = OccupancyGrid()
                grid.info.width, grid.info.height, grid.info.resolution = 4, 2, 0.05
                grid.data = [0, 100, 100, 0, -1, 0, 100, 0]
                self.mask_pub = self.create_publisher(OccupancyGrid, f'{ns}/keepout_mask', latched)
                self.map_pub = self.create_publisher(OccupancyGrid, f'{ns}/map', latched)
                self.mask_pub.publish(grid); self.map_pub.publish(grid)
            if cfg['filter'] == 'ok':
                self.mask_pub = self.create_publisher(OccupancyGrid, f'{ns}/keepout_mask', latched)
                self.mask_pub.publish(OccupancyGrid())
        self.diag = {}
        for topic in cfg.get('diag_topics', []):
            self.diag[topic] = []
            self.create_subscription(DiagnosticArray, topic, lambda m, t=topic: self.diag[t].append(m), 10)
        self.n = 0
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.goals)

    def _state(self, n, rs):
        rs.current_state.label = 'inactive' if self.cfg.get('inactive') == n else 'active'
        return rs

    def alive(self, key):
        stop = self.cfg.get(key)
        return stop is None or time.monotonic() - self.t0 < stop

    def tf(self, p, c):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = p, c
        return t

    def tick(self):
        edges = []
        if self.alive('stop_all_tf'):
            edges.append(self.tf('map', 'odom'))
            if self.alive('stop_odom_tf'):
                edges.append(self.tf('odom', 'base_link'))
        if edges:
            self.tf_pub.publish(TFMessage(transforms=edges))
        if self.alive('stop_odom'):
            od = Odometry()
            if self.cfg.get('cmd') == 'move' and not self.cfg.get('frozen_odom'):
                od.pose.pose.position.x = 0.2 * (time.monotonic() - self.t0)   # follows the commanded 0.2 m/s
            if self.cfg.get('cmd') == 'spin':   # rotates in place at the commanded 0.5 rad/s, x/y stay put
                yaw = 0.5 * (time.monotonic() - self.t0)
                od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.odom_pub.publish(od)
        self.k = getattr(self, 'k', 0) + 1
        if self.alive('stop_scan') and self.k % self.cfg.get('scan_div', 1) == 0:
            self.scan_pub.publish(LaserScan())
        tw = Twist()
        if self.cfg.get('cmd') == 'move':
            tw.linear.x = 0.2
        if self.cfg.get('cmd') == 'spin':
            tw.angular.z = 0.5
        self.cmd_pub.publish(tw)

    def goals(self):
        mode = self.cfg.get('goal', 'none')
        if mode == 'none':
            return
        def mk(uid, status):
            s = GoalStatus()
            s.status = status
            s.goal_info.goal_id.uuid = [uid % 256] + [0] * 15
            return s
        self.n += 1
        if mode == 'executing':
            lst = [mk(1, GoalStatus.STATUS_EXECUTING)]
        else:   # 'flap': previous goal CANCELED; 'sequence': previous goal SUCCEEDED (normal exploring)
            end = GoalStatus.STATUS_CANCELED if mode == 'flap' else GoalStatus.STATUS_SUCCEEDED
            lst = [mk(self.n - 1, end), mk(self.n, GoalStatus.STATUS_EXECUTING)] if self.n > 1 else [mk(self.n, GoalStatus.STATUS_EXECUTING)]
        self.st_pub.publish(GoalStatusArray(status_list=lst))


def run(cfg, args=(), secs=8):
    _domain[0] += 1
    env = dict(os.environ, ROS_DOMAIN_ID=str(_domain[0]), PYTHONPATH=ROOT + os.pathsep + os.environ.get('PYTHONPATH', ''))
    os.environ['ROS_DOMAIN_ID'] = str(_domain[0])
    rclpy.init()
    node = FakeNav2(cfg)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        p = subprocess.run([sys.executable, '-m', 'nav2_doctor.doctor', '--once', str(secs),
                            '--startup-grace', '0', *args],
                           capture_output=True, text=True, env=env, cwd=ROOT, timeout=secs + 30)
    finally:
        ex.shutdown(); th.join(2); node.silent.destroy_node(); node.destroy_node(); rclpy.shutdown()
    out = re.sub(r'\x1b\[[0-9;]*m', '', p.stdout)
    run.diag = node.diag
    return set(re.findall(r'\[([A-Z_]+)\]', out)), p.returncode, out


def test_healthy():
    codes, rc, out = run({'cmd': 'move'})
    assert 'HEALTHY' in codes and rc == 0, out


def test_odom_tf_edge_dies():
    codes, rc, out = run({'stop_odom_tf': 4})
    assert 'TF_EDGE_STALE' in codes and rc == 1, out


def test_all_tf_dies():
    codes, rc, out = run({'stop_all_tf': 4})
    assert 'TF_FREEZE' in codes and rc == 1, out


def test_odom_dies():
    codes, rc, out = run({'stop_odom': 4})
    assert 'ODOM_STALE' in codes and rc == 1, out


def test_scan_dies():
    codes, rc, out = run({'stop_scan': 4})
    assert 'SCAN_STALE' in codes and rc == 1, out


def test_inactive_node():
    codes, rc, out = run({'inactive': 'controller_server'})
    assert 'NODE_INACTIVE' in codes and rc == 1, out


def test_hung_node():
    codes, rc, out = run({'cmd': 'move', 'hung': 'planner_server'}, secs=11)
    assert 'NODE_UNRESPONSIVE' in codes and 'planner_server' in out and rc == 1, out


def test_goal_flapping():
    codes, rc, out = run({'goal': 'flap', 'cmd': 'move'})
    assert 'GOAL_FLAPPING' in codes, out


def test_normal_exploring_is_not_flapping():
    codes, rc, out = run({'goal': 'sequence', 'cmd': 'move'})
    assert 'GOAL_FLAPPING' not in codes and 'HEALTHY' in codes and rc == 0, out


def test_cmd_zero_during_goal():
    codes, rc, out = run({'goal': 'executing', 'cmd': 'zero'})
    assert 'CMD_ZERO' in codes and rc == 1, out


def test_moving_during_goal_is_healthy():
    codes, rc, out = run({'goal': 'executing', 'cmd': 'move'})
    assert 'HEALTHY' in codes and 'CMD_ZERO' not in codes and rc == 0, out


def test_namespace():
    codes, rc, out = run({'ns': 'robot1', 'cmd': 'move'}, args=('--ns', 'robot1'))
    assert 'HEALTHY' in codes and rc == 0, out


def test_wrong_namespace_sees_nothing():
    codes, rc, out = run({'ns': 'robot1'}, args=('--ns', 'robot2'))
    assert 'TF_NONE' in codes and rc == 1, out


def test_continuous_mode_waits_for_warmup():
    _domain[0] += 1
    env = dict(os.environ, ROS_DOMAIN_ID=str(_domain[0]), PYTHONPATH=ROOT + os.pathsep + os.environ.get('PYTHONPATH', ''))
    t0 = time.monotonic()
    p = subprocess.Popen([sys.executable, '-m', 'nav2_doctor.doctor', '--json', '--period', '1'],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env, cwd=ROOT)
    killer = threading.Timer(30, p.kill)
    killer.start()
    try:
        first = p.stdout.readline()
        waited = time.monotonic() - t0
    finally:
        killer.cancel(); p.kill(); p.wait()
    assert 'TF_NONE' in first and waited >= 5.0, (waited, first)


def test_version_flag():
    p = subprocess.run([sys.executable, '-m', 'nav2_doctor.doctor', '--version'],
                       capture_output=True, text=True, cwd=ROOT)
    assert p.stdout.startswith('nav2_doctor ') and p.returncode == 0


def test_no_cmd_subscriber():
    codes, rc, out = run({'cmd': 'move', 'subscriber': False})
    assert 'NO_CMD_SUBSCRIBER' in codes and rc == 1, out


def test_cmd_without_motion():
    codes, rc, out = run({'cmd': 'move', 'frozen_odom': True}, secs=9)
    assert 'CMD_NO_MOTION' in codes and rc == 1, out


def test_rotating_in_place_is_progress():
    args = ('--progress-time', '4')
    codes, rc, out = run({'goal': 'executing', 'cmd': 'spin'}, args=args, secs=9)
    assert 'NO_PROGRESS' not in codes and 'CMD_NO_MOTION' not in codes, out
    codes, rc, out = run({'goal': 'executing', 'cmd': 'spin'}, args=args + ('--progress-yaw', '100'), secs=9)
    assert 'NO_PROGRESS' in codes, out   # with the yaw rule effectively off, the old behaviour comes back


def test_json_output_is_one_parseable_object_per_report():
    _, rc, out = run({'cmd': 'move'}, args=('--json',))
    lines = [ln for ln in out.splitlines() if ln.startswith('{')]
    assert lines, out
    rep = json.loads(lines[-1])
    assert rep['ns'] == '' and isinstance(rep['findings'], list), rep
    assert {'level', 'code', 'msg'} <= set(rep['findings'][0]), rep
    assert any(f['code'] == 'HEALTHY' for f in rep['findings']), rep
    assert rc == 0


def test_json_output_carries_errors_and_exit_code():
    _, rc, out = run({'stop_scan': 3}, args=('--json',), secs=8)
    rep = json.loads([ln for ln in out.splitlines() if ln.startswith('{')][-1])
    assert any(f['code'] == 'SCAN_STALE' and f['level'] == 'ERROR' for f in rep['findings']), rep
    assert rc == 1


def test_diagnostics_published_on_global_topic():
    run({'cmd': 'move', 'diag_topics': ['/diagnostics']}, args=('--diagnostics',))
    msgs = run.diag['/diagnostics']
    assert msgs, 'nothing published on /diagnostics'
    st = msgs[-1].status
    assert st and all(x.name.startswith('nav2_doctor/') for x in st)
    assert any(x.name == 'nav2_doctor/HEALTHY' and x.level == DiagnosticStatus.OK for x in st)


def test_diagnostics_use_the_namespace_with_ns():
    run({'ns': 'robot1', 'cmd': 'move', 'diag_topics': ['/robot1/diagnostics', '/diagnostics']},
        args=('--ns', 'robot1', '--diagnostics'))
    assert run.diag['/robot1/diagnostics'], 'nothing on /robot1/diagnostics'
    assert not run.diag['/diagnostics'], 'a namespaced doctor must not publish on the global /diagnostics'
    assert run.diag['/robot1/diagnostics'][-1].status[0].hardware_id == 'robot1'


def test_diagnostics_carry_error_levels():
    run({'stop_scan': 3, 'diag_topics': ['/diagnostics']}, args=('--diagnostics',), secs=8)
    st = run.diag['/diagnostics'][-1].status
    assert any(x.name == 'nav2_doctor/SCAN_STALE' and x.level == DiagnosticStatus.ERROR for x in st)


@needs_nav2_msgs
def test_filter_without_mask_publisher_is_flagged():
    codes, rc, out = run({'cmd': 'move', 'filter': 'no_mask'})
    assert 'FILTER_NO_MASK' in codes, out


@needs_nav2_msgs
def test_filter_with_mask_is_fine():
    codes, rc, out = run({'cmd': 'move', 'filter': 'ok'})
    assert 'FILTER_NO_MASK' not in codes and 'HEALTHY' in codes, out


@needs_nav2_msgs
def test_two_filters_on_one_info_topic_are_flagged():
    codes, rc, out = run({'cmd': 'move', 'filter': 'shared'})
    assert 'FILTER_INFO_SHARED' in codes, out


@needs_nav2_msgs
def test_filter_mask_equal_to_the_map_is_flagged():
    codes, rc, out = run({'cmd': 'move', 'filter': 'mask_is_map'})
    assert 'FILTER_MASK_IS_MAP' in codes, out


@needs_nav2_msgs
def test_single_filter_is_not_flagged_as_shared():
    codes, rc, out = run({'cmd': 'move', 'filter': 'ok'})
    assert 'FILTER_INFO_SHARED' not in codes and 'FILTER_MASK_IS_MAP' not in codes, out


def test_learn_then_baseline_flags_a_slowed_scan(tmp_path):
    f = str(tmp_path / 'base.json')
    _, rc, out = run({'cmd': 'move'}, args=('--learn', '8', '--baseline-file', f), secs=8)
    learned = json.load(open(f))['streams']
    assert rc == 0 and 'scan' in learned and 15 < learned['scan']['hz'] < 25, (learned, out)
    codes, _, out = run({'cmd': 'move'}, args=('--baseline', '--baseline-file', f), secs=8)
    assert not {'RATE_DROP', 'RATE_SPIKE'} & codes, out                 # same robot, same rate: quiet
    codes, _, out = run({'cmd': 'move', 'scan_div': 10}, args=('--baseline', '--baseline-file', f), secs=9)
    assert 'RATE_DROP' in codes and 'SCAN_STALE' not in codes, out       # scan at a tenth of normal


def test_expect_flags_wrong_rate_without_learning():
    codes, _, out = run({'cmd': 'move'}, args=('--expect', 'scan:20'), secs=8)
    assert not {'RATE_DROP', 'RATE_SPIKE'} & codes, out                  # the fake scan really runs ~20 Hz: quiet
    codes, _, out = run({'cmd': 'move'}, args=('--expect', 'scan:100'), secs=8)
    assert 'RATE_DROP' in codes and 'expecting rates: scan=100 Hz' in out, out   # robot is far below what was stated
    codes, rc, out = run({'cmd': 'move'}, args=('--expect', 'scan'), secs=2)
    assert rc == 2, out                                                  # argparse error (message goes to stderr)
