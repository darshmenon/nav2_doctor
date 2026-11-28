"""Minimum rates you state per topic (--min-rate /scan:10). Pure logic, no ROS.

Unlike a baseline (--learn / --expect, flagged below half of normal), a minimum is a floor, and any topic may be named."""

WINDOW_S = 6.0       # shortest look-back
MIN_PERIODS = 5      # the window also spans at least this many expected message periods (slow topics)
TOLERANCE = 0.05     # a rate this fraction under the floor is timing jitter, not a miss


def parse(items, ns=''):
    """['/scan:10', 'camera/image=15'] -> {'/scan': 10.0, '<ns>/camera/image': 15.0}. A name without a leading slash is
    put under `ns`. Raises ValueError on a bad item."""
    ns = ('/' + ns.strip('/')) if ns.strip('/') else ''
    out = {}
    for item in items or ():
        name, sep, hz = item.replace('=', ':').rpartition(':')
        name = name.strip().rstrip('/')
        if not sep or not name.strip('/') or ' ' in name:
            raise ValueError(f'--min-rate wants TOPIC:HZ (e.g. /scan:10), got {item!r}')
        try:
            rate = float(hz)
        except ValueError:
            raise ValueError(f'--min-rate {item!r}: {hz!r} is not a number') from None
        if not 0 < rate < float('inf'):
            raise ValueError(f'--min-rate {item!r}: rate must be a number > 0')
        out[name if name.startswith('/') else f'{ns}/{name}'] = rate
    return out


def window_for(hz):
    return max(WINDOW_S, MIN_PERIODS / hz)


class Monitor:
    def __init__(self, floors):
        self.floors = dict(floors)                    # topic -> minimum Hz
        self.times = {t: [] for t in self.floors}     # topic -> recent receipt times
        self.since = None                             # when watching began

    def start(self, now):
        if self.since is None:
            self.since = now

    def seen(self, topic, now):
        t = self.times[topic]
        t.append(now)
        keep = now - 2 * window_for(self.floors[topic])
        while t and t[0] < keep:
            t.pop(0)

    def rate(self, topic, now):
        """Messages per second over the window. Gaps at either end count against the topic."""
        w = window_for(self.floors[topic])
        t = [x for x in self.times[topic] if now - x <= w]
        if len(t) < 2:
            return len(t) / w
        period = 1.0 / self.floors[topic]
        # silence longer than two expected periods is part of the span; shorter is just the wait for the next one
        end = now if now - t[-1] > 2 * period else t[-1]
        lead = t[0] - (now - w) > 2 * period          # nothing for the start of the window either
        begin = now - w if lead else t[0]
        return (len(t) - 1 + (1 if lead else 0)) / (end - begin) if end > begin else len(t) / w

    def check(self, now):
        """(topic, rate or None when silent, floor) for every topic under its floor, once watched for a full window."""
        self.start(now)
        found = []
        for topic, floor in sorted(self.floors.items()):
            w = window_for(floor)
            if now - self.since < w:
                continue
            if not any(now - x <= w for x in self.times[topic]):
                found.append((topic, None, floor))
                continue
            r = self.rate(topic, now)
            if r < floor * (1 - TOLERANCE):
                found.append((topic, r, floor))
        return found
