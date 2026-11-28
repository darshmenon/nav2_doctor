import os, sys
import pytest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from nav2_doctor import min_rate as mr
from nav2_doctor.doctor import Doctor


def feed(m, topic, hz, start, end):
    i = 0
    while start + i / hz <= end:
        m.seen(topic, start + i / hz)
        i += 1


def run(hz, floor, duration=20.0):
    m = mr.Monitor({'/t': floor})
    m.start(0.0)
    if hz:
        feed(m, '/t', hz, 0.013, duration)
    return m.check(duration)


def test_parse_names_namespaces_and_separators():
    assert mr.parse(['/scan:10', 'camera/image=15'], 'robot1') == {'/scan': 10.0, '/robot1/camera/image': 15.0}
    assert mr.parse(['scan:2.5']) == {'/scan': 2.5}


@pytest.mark.parametrize('bad', ['/scan', '/scan:fast', '/scan:0', '/scan:-1', '/scan:inf', '/scan:nan', ':5', '/:5', 'a b:5'])
def test_parse_rejects_junk(bad):
    with pytest.raises(ValueError):
        mr.parse([bad])


@pytest.mark.parametrize('hz,floor', [(10, 10), (30, 10), (100, 50), (1, 1), (0.2, 0.2), (9.7, 10)])
def test_at_or_above_the_floor_is_quiet(hz, floor):
    assert run(hz, floor, 60.0) == []


@pytest.mark.parametrize('hz,floor', [(9, 10), (5, 10), (0.5, 1), (0.1, 0.2)])
def test_below_the_floor_is_reported_with_its_rate(hz, floor):
    found = run(hz, floor, 60.0)
    assert len(found) == 1 and found[0][1] == pytest.approx(hz, rel=0.15)


def test_a_faster_topic_is_never_a_spike():
    assert run(500, 1) == []


def test_silent_topic():
    assert run(0, 10) == [('/t', None, 10)]


def test_nothing_reported_before_a_full_window():
    m = mr.Monitor({'/slow': 0.2, '/fast': 10.0})
    m.start(0.0)
    assert m.check(5.9) == []
    assert [t for t, _, _ in m.check(6.1)] == ['/fast']
    assert [t for t, _, _ in m.check(25.1)] == ['/fast', '/slow']


def test_stopping_and_recovering():
    m = mr.Monitor({'/t': 10.0})
    m.start(0.0)
    feed(m, '/t', 10, 0.0, 10.0)
    assert m.check(10.0) == []
    assert m.check(13.0)[0][1] < 9.5            # 3 s gap inside the window
    assert m.check(17.0)[0][1] is None
    feed(m, '/t', 10, 20.0, 27.0)
    assert m.check(27.0) == []


def test_late_start_counts_the_empty_head_of_the_window():
    m = mr.Monitor({'/t': 10.0})
    m.start(0.0)
    feed(m, '/t', 10, 8.0, 10.0)
    assert m.check(10.0)[0][1] < 5.0


def doctor(hz, now=100.0, startup=0.0):
    d = Doctor(startup_s=startup)
    d.min_rates = mr.Monitor({'/t': 10.0})
    d.min_rates.start(0.0)
    if hz:
        feed(d.min_rates, '/t', hz, now - 20, now)
    return {(f.level, f.code) for f in d.diagnose(now)}


def test_doctor_findings():
    assert ('WARN', 'MIN_RATE') in doctor(4)
    assert ('ERROR', 'MIN_RATE_SILENT') in doctor(0)
    assert ('WARN', 'MIN_RATE_SILENT') in doctor(0, startup=1000.0)
    assert not {c for _, c in doctor(10)} & {'MIN_RATE', 'MIN_RATE_SILENT'}


def test_missed_floor_is_never_also_healthy():
    d = Doctor(startup_s=0.0)
    d.tf('map', 'odom', 99.9); d.tf('odom', 'base_link', 99.9); d.seen('odom', 99.9); d.seen('scan', 99.9)
    assert {f.code for f in d.diagnose(99.9)} == {'HEALTHY'}
    d.min_rates = mr.Monitor({'/t': 10.0}); d.min_rates.start(0.0)
    assert {f.code for f in d.diagnose(99.9)} == {'MIN_RATE_SILENT'}
