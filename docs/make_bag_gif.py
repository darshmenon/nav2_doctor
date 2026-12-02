"""Makes docs/bag_replay.gif: a bag replay (synthetic bag where /tf stops at 8 s) as the doctor sees it, report by report.

Run from the repo root: python3 docs/make_bag_gif.py   (needs ROS 2 sourced, rosbag2_py and matplotlib)
"""
import io
import os
import sys
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'test'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import test_bagreplay as tb                      # noqa: E402  (its helper writes the synthetic bag)
from nav2_doctor import bagreplay                # noqa: E402
from nav2_doctor.doctor import Doctor            # noqa: E402

PERIOD = 1.0
d = tempfile.mkdtemp()
tb._write_bag(f'{d}/b', tf_until=8, seconds=30)
reports = []                                     # (seconds into the bag, [(level, code)])
orig_add = bagreplay.Timeline.add


def add(self, found, offset):
    reports.append((offset, [(f.level, f.code) for f in found if f.level != 'OK']))
    return orig_add(self, found, offset)


bagreplay.Timeline.add = add
bagreplay.run(Doctor(startup_s=0.0), f'{d}/b', period=PERIOD, out=io.StringIO())

codes = sorted({c for _, fs in reports for _, c in fs}, key=lambda c: next(t for t, fs in reports if any(x == c for _, x in fs)))
colour = {'ERROR': '#d62728', 'WARN': '#e0a100'}
fig, ax = plt.subplots(figsize=(8, 2.6), dpi=80)


def draw(i):
    ax.clear()
    t_now = reports[i][0]
    for r, code in enumerate(codes):
        for t, fs in reports[:i + 1]:
            for lv, c in fs:
                if c == code:
                    ax.barh(r, PERIOD, left=t - PERIOD / 2, color=colour[lv], height=0.7)
    ax.axvline(t_now, color='k', lw=1)
    ax.set_yticks(range(len(codes)))
    ax.set_yticklabels(codes, fontsize=9)
    ax.set_ylim(len(codes) - 0.4, -0.6)
    ax.set_xlim(0, reports[-1][0])
    ax.set_xlabel('seconds into the bag')
    ax.set_title('nav2_doctor --bag: replay of a synthetic bag, /tf stops at 8 s  (t = %.0f s)' % t_now, fontsize=9)
    fig.tight_layout()


out = os.path.join(os.path.dirname(__file__), 'bag_replay.gif')
FuncAnimation(fig, draw, frames=len(reports), interval=250).save(out, writer=PillowWriter(fps=4))
print('wrote', out, len(reports), 'frames')
