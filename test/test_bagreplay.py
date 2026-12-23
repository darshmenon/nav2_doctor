"""Bag replay: a synthetic rosbag2 with a healthy robot and one where /tf stops."""
import io
import json
import shutil
import tempfile
from types import SimpleNamespace as NS

import pytest

from nav2_doctor import bagreplay
from nav2_doctor.doctor import Doctor

rosbag2_py = pytest.importorskip('rosbag2_py')


def _write_bag(path, tf_until, seconds=20, hz=10, tf_from=0.0):
    from rclpy.serialization import serialize_message
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    for name, typ in (('/tf', 'tf2_msgs/msg/TFMessage'), ('/odom', 'nav_msgs/msg/Odometry'),
                      ('/scan', 'sensor_msgs/msg/LaserScan')):
        try:
            meta = rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr')
        except TypeError:     # Jazzy and later take an id first
            meta = rosbag2_py.TopicMetadata(0, name, typ, 'cdr')
        w.create_topic(meta)
    base = 1_700_000_000
    for i in range(seconds * hz):
        t = i / hz
        ns = int((base + t) * 1e9)
        if tf_from <= t < tf_until:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
            tf.header.stamp.sec, tf.header.stamp.nanosec = base + int(t), int((t % 1) * 1e9)
            w.write('/tf', serialize_message(TFMessage(transforms=[tf])), ns)
        w.write('/odom', serialize_message(Odometry()), ns)
        w.write('/scan', serialize_message(LaserScan()), ns)


def _run(path, **kw):
    out = io.StringIO()
    code = bagreplay.run(Doctor(startup_s=0.0), path, out=out, **kw)
    return code, out.getvalue()


@pytest.fixture
def bagdir():
    d = tempfile.mkdtemp()
    yield d
    shutil.rmtree(d, ignore_errors=True)


def test_tf_stops_is_found_with_a_time(bagdir):
    p = f'{bagdir}/b'
    _write_bag(p, tf_until=8)
    code, text = _run(p)
    assert code == 1
    assert 'TF_FREEZE' in text and 'timeline' in text


def test_json_output_has_a_timeline(bagdir):
    p = f'{bagdir}/b'
    _write_bag(p, tf_until=8)
    code, text = _run(p, as_json=True)
    lines = [json.loads(x) for x in text.splitlines()]
    assert 'timeline' in lines[-1]
    first = lines[-1]['timeline']['codes']['TF_FREEZE']['first']
    assert 8 <= first <= 14        # silence has to exceed the stale threshold before it is reported


def test_missing_bag_is_a_clear_error():
    with pytest.raises(SystemExit) as e:
        bagreplay.open_bag('/nonexistent/bag')
    assert 'cannot open bag' in str(e.value)


def test_replayer_routes_cmd_and_odom_without_a_bag():
    d = Doctor(startup_s=0.0)
    r = bagreplay.Replayer(d, '')
    assert r.wants('/cmd_vel') and not r.wants('/chatter')
    r.handle('/cmd_vel', NS(linear=NS(x=0.3), angular=NS(z=0.0)), 1.0)
    assert d.cmd_since == 1.0


def test_replayer_respects_namespace():
    r = bagreplay.Replayer(Doctor(), 'robot1')
    assert r.wants('/robot1/scan') and not r.wants('/scan') and r.wants('/tf')


def test_healthy_bag_has_no_errors(bagdir):
    p = f'{bagdir}/b'
    _write_bag(p, tf_until=99)
    code, text = _run(p)
    assert code == 0, text


def test_timeline_plot_is_written(bagdir):
    pytest.importorskip('matplotlib')
    p = f'{bagdir}/b'
    _write_bag(p, tf_until=8)
    png = f'{bagdir}/t.png'
    _run(p, plot_to=png)
    with open(png, 'rb') as f:
        assert f.read(8) == b'\x89PNG\r\n\x1a\n'


def test_no_tf_yet_in_the_first_seconds_is_not_reported(bagdir):
    # /tf only starts 2.9 s into the recording: the +2 s report used to say TF_NONE (a start-up artifact)
    p = f'{bagdir}/late'
    _write_bag(p, tf_until=99, tf_from=2.9)
    code, text = _run(p)
    assert 'TF_NONE' not in text and code == 0


def test_a_bag_with_no_tf_at_all_still_reports_it(bagdir):
    p = f'{bagdir}/none'
    _write_bag(p, tf_until=0)
    code, text = _run(p)
    assert 'TF_NONE' in text and code == 1

