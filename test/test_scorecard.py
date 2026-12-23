import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from nav2_doctor.scorecard import run


def test_every_injected_pause_is_named_and_quiet_stays_healthy():
    rows = run()
    assert rows[0]['fault'] == 'quiet' and rows[0]['hit']
    missed = [r['fault'] for r in rows if not r['hit']]
    assert missed == []
    assert sum(1 for r in rows if r['fault'] != 'quiet') == 9
