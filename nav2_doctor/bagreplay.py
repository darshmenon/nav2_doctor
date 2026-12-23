"""Replay a rosbag2 recording through the same checks as the live doctor (`nav2_doctor --bag DIR`).

Time is the bag's own receive time, so a ten-minute bag is diagnosed in a second or two.
Checks that need a running graph cannot be replayed and stay quiet: node lifecycle state, costmap
parameters, who subscribes to cmd_vel, costmap filter publishers, speed-limit subscribers.
"""
import json
import sys

from nav2_doctor import doctor as dr

# Topics the doctor listens to (relative to the namespace); everything else in the bag is skipped
# without being deserialised.
WATCHED = ('/tf', '/tf_static', '/odom', '/amcl_pose', '/scan', '/local_costmap/costmap', '/map', '/cmd_vel',
           '/cmd_vel_nav', '/navigate_to_pose/_action/status', '/behavior_tree_log')
GLOBAL = ('/clock', '/rosout')


class Replayer:
    """Turns recorded messages into Doctor events. `handle(topic, msg, t)` takes any object with the
    message's fields, so it is testable without a bag."""

    def __init__(self, doctor, ns=''):
        self.d = doctor
        self.ns = ('/' + ns.strip('/')) if ns else ''
        self.raw_ns = ns
        self.sim_t = None        # newest /clock value
        self.sim_seen = None     # bag time when it arrived
        self.seen_active, self.counted = set(), set()
        self.topics = {self.ns + s for s in WATCHED} | set(GLOBAL)
        if self.ns:
            self.topics |= {'/tf', '/tf_static'}

    def wants(self, topic):
        return topic in self.topics

    def _ref(self, t):
        age = t - self.sim_seen if self.sim_seen is not None else None
        return dr.reference_time(t, self.sim_t, age)

    def handle(self, topic, m, t):
        d, ns = self.d, self.ns
        if topic == '/clock':
            self.sim_t = m.clock.sec + m.clock.nanosec / 1e9
            self.sim_seen = t
            d.sim_clock(t)
        elif topic == '/rosout':
            base = m.name.split('.')[0].split('/')[-1]
            if m.level >= 30 and any(n in (m.name or '') or n == base for n in dr.LOG_NODES):
                d.log(m.msg, t)
        elif topic in (f'{ns}/tf', '/tf'):
            shared = bool(ns) and topic == '/tf'
            for tr in m.transforms:
                if shared and not dr.tf_belongs_to(self.raw_ns, tr.header.frame_id, tr.child_frame_id):
                    continue
                st = tr.header.stamp
                skew, ref = None, self._ref(t)
                if ref is not None and (st.sec or st.nanosec):
                    skew = ref - (st.sec + st.nanosec / 1e9)
                d.tf(tr.header.frame_id, tr.child_frame_id, t, skew)
                if tr.child_frame_id.lstrip('/').endswith('base_link') \
                        and tr.header.frame_id.lstrip('/').endswith('odom') and (st.sec or st.nanosec):
                    d.stamps(tf=st.sec + st.nanosec / 1e9)
        elif topic in (f'{ns}/tf_static', '/tf_static'):
            shared = bool(ns) and topic == '/tf_static'
            for tr in m.transforms:
                if shared and not dr.tf_belongs_to(self.raw_ns, tr.header.frame_id, tr.child_frame_id):
                    continue
                d.tf_static(tr.header.frame_id, tr.child_frame_id)
        elif topic == f'{ns}/odom':
            p = m.pose.pose
            d.pose(p.position.x, p.position.y, t, dr.yaw_of(p.orientation))
        elif topic == f'{ns}/amcl_pose':
            d.amcl(m.pose.covariance[0], m.pose.covariance[7], t)
        elif topic == f'{ns}/scan':
            d.seen('scan', t)
            d.scan_min(m.ranges, t)
            d.stamps(scan=m.header.stamp.sec + m.header.stamp.nanosec / 1e9, scan_frame=m.header.frame_id)
        elif topic == f'{ns}/local_costmap/costmap':
            d.seen('local_costmap', t)
        elif topic == f'{ns}/map':
            d.map_msg(sum(1 for v in m.data if v == 0), t, dr.grid_sig(m), sum(1 for v in m.data if v == 100))
        elif topic == f'{ns}/cmd_vel':
            d.cmd(m.linear.x, m.angular.z, t)
        elif topic == f'{ns}/cmd_vel_nav':
            d.cmd_nav(t)
        elif topic == f'{ns}/navigate_to_pose/_action/status':
            active = False
            for s in m.status_list:
                gid = bytes(s.goal_info.goal_id.uuid).hex()
                if s.status in (1, 2):
                    self.seen_active.add(gid)
                    active = True
                elif s.status in (5, 6) and gid in self.seen_active and gid not in self.counted:
                    self.counted.add(gid)
                    d.goal(t)
            d.set_goal_active(active, t)
        elif topic == f'{ns}/behavior_tree_log':
            for e in m.event_log:
                d.bt_status(e.node_name, e.current_status, t)
                if e.current_status == 'RUNNING' and e.previous_status != 'RUNNING':
                    d.recovery(e.node_name, t)


class Timeline:
    """Which codes showed up, when (seconds into the bag), and in how many reports."""

    def __init__(self):
        self.codes = {}    # code -> {'level', 'first', 'last', 'reports', 'msg'}
        self.reports = 0
        self.offsets = []  # seconds into the bag of every report
        self.hits = {}     # code -> offsets of the reports that contained it

    def add(self, found, offset):
        self.reports += 1
        self.offsets.append(offset)
        for f in found:
            if f.level == 'OK':
                continue
            e = self.codes.setdefault(f.code, {'level': f.level, 'first': offset, 'last': offset, 'reports': 0, 'msg': f.msg})
            self.hits.setdefault(f.code, []).append(offset)
            e['last'], e['msg'] = offset, f.msg
            e['reports'] += 1
            if f.level == 'ERROR':
                e['level'] = 'ERROR'

    def text(self):
        if not self.codes:
            return f'timeline: no warnings or errors in {self.reports} report(s)'
        rows = [f'timeline over {self.reports} report(s), seconds into the bag:']
        for code, e in sorted(self.codes.items(), key=lambda kv: kv[1]['first']):
            rows.append(f'  {e["level"]:5} {code:<22} first {e["first"]:7.1f}s  last {e["last"]:7.1f}s'
                        f'  in {e["reports"]} report(s)')
        return '\n'.join(rows)

    def plot(self, path, title='nav2_doctor bag replay'):
        """One row per code, a mark for every report that contained it (red = ERROR, amber = WARN)."""
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except ImportError as e:
            raise SystemExit('--bag-plot needs matplotlib (pip install matplotlib)') from e
        rows = sorted(self.codes, key=lambda c: self.codes[c]['first'])
        fig, ax = plt.subplots(figsize=(9, 0.5 * max(len(rows), 1) + 1.6))
        step = (self.offsets[1] - self.offsets[0]) if len(self.offsets) > 1 else 1.0
        for i, code in enumerate(rows):
            colour = '#d62728' if self.codes[code]['level'] == 'ERROR' else '#e0a100'
            ax.broken_barh([(x - step / 2, step) for x in self.hits[code]], (i - 0.35, 0.7), facecolors=colour)
        ax.set_yticks(range(len(rows)))
        ax.set_yticklabels(rows, fontsize=8)
        ax.invert_yaxis()
        ax.set_xlim(0, max(self.offsets) if self.offsets else 1)
        ax.set_xlabel('seconds into the bag')
        ax.set_title(title if rows else title + ': no warnings or errors', fontsize=10)
        ax.grid(axis='x', alpha=0.3)
        fig.tight_layout()
        fig.savefig(path, dpi=120)
        plt.close(fig)

    def as_dict(self):
        return {'reports': self.reports, 'codes': self.codes}


def open_bag(path):
    """-> (iterator of (topic, raw bytes, t_ns), {topic: type string}). Needs rosbag2_py."""
    try:
        import rosbag2_py
    except ImportError as e:
        raise SystemExit('--bag needs rosbag2_py (a ROS 2 install with rosbag2); run '
                         '`source /opt/ros/<distro>/setup.bash` first') from e
    storage = rosbag2_py.StorageOptions(uri=path, storage_id='')
    conv = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(storage, conv)
    except Exception as e:      # missing path, unreadable or unsupported storage
        raise SystemExit(f'cannot open bag {path!r}: {e}') from e
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    def gen():
        while reader.has_next():
            yield reader.read_next()
    return gen(), types


def run(d, path, ns='', period=2.0, as_json=False, hints=False, learn_to=None, out=sys.stdout, plot_to=None,
        warmup_s=5.0):
    """Replay `path` through Doctor `d`. Returns the exit code (1 if the last report has an ERROR)."""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    if period <= 0:
        raise SystemExit('--period must be positive')
    stream, types = open_bag(path)
    rp = Replayer(d, ns)
    floors = d.min_rates.floors if d.min_rates else {}
    classes = {}
    for topic, typ in types.items():
        if rp.wants(topic):
            try:
                classes[topic] = get_message(typ)
            except (AttributeError, ImportError, ModuleNotFoundError, ValueError):
                print(f'[nav2_doctor] skipping {topic}: message type {typ} is not installed', file=sys.stderr)
    tl = Timeline()
    t0 = next_report = last_t = None
    found = []
    skipped = 0

    def report(t):
        nonlocal found
        found = d.diagnose(t)
        tl.add(found, t - t0)
        if as_json:
            print(dr.to_json(found, ns, t), file=out, flush=True)
        else:
            print(f'\n--- nav2_doctor bag +{t - t0:.1f}s ns="{ns}" ---', file=out)
            print(dr.fmt(found, hints), file=out, flush=True)

    for topic, raw, t_ns in stream:
        t = t_ns / 1e9
        if t0 is None:
            t0 = last_t = t
            next_report = t + period
            if d.min_rates:
                d.min_rates.start(t)
        t = max(t, last_t)               # a bag is ordered by receive time; guard against a bad one
        last_t = t
        while t >= next_report:
            # a recording starts before the first /tf arrives (blocked_bag2/fault: +2.94 s); reporting TF_NONE/ODOM_NONE
            # then is a start-up artifact, so skip periodic reports until /tf is seen or warmup_s has passed
            if d._age('tf', next_report) is None and next_report - t0 < warmup_s:
                next_report += period
                continue
            report(next_report)
            next_report += period
        if topic in floors:
            d.min_rates.seen(topic, t)
        if topic in classes:
            try:
                rp.handle(topic, deserialize_message(raw, classes[topic]), t)
            except Exception as e:       # one undecodable message must not end the replay
                skipped += 1
                if skipped <= 3:
                    print(f'[nav2_doctor] skipped a message on {topic}: {e}', file=sys.stderr)
    if t0 is None:
        raise SystemExit(f'bag {path!r} has no messages')
    report(last_t)                       # final state at the end of the recording
    if learn_to:
        from nav2_doctor import baseline as bl
        learned = bl.learn(d.arrivals)
        bl.save(learned, learn_to)
        print(f'learned {len(learned)} streams -> {learn_to}: ' +
              ', '.join(f'{k} {v["hz"]:g} Hz' for k, v in sorted(learned.items())), file=out, flush=True)
    if plot_to:
        tl.plot(plot_to)
        print(f'wrote {plot_to}', file=sys.stderr)
    if as_json:
        print(json.dumps({'timeline': tl.as_dict()}), file=out, flush=True)
    else:
        print('\n' + tl.text(), file=out, flush=True)
        if skipped:
            print(f'({skipped} message(s) could not be decoded and were skipped)', file=out)
    return 1 if any(f.level == 'ERROR' for f in found) else 0
