import math

from turtlebot3_formation.control import Trail, follow

P = dict(target_gap=0.6, tolerance=0.1, min_safe_gap=0.42, max_speed=0.24, gap_gain=0.8, lookahead=0.25)


def test_trail_follows_the_corner():
    trail = Trail((0, 0, 0), (1, 0, 0))
    for i in range(1, 11):
        trail.add((1, i / 10, 0))
    assert math.isclose(trail.length(), 2.0, abs_tol=0.05)
    trail.advance((0.3, 0.02, 0))
    assert math.isclose(trail.length(), 1.7, abs_tol=0.05)
    assert abs(trail.ahead(0.25)[1]) < 0.01


def test_speed_rule():
    def at(gap, speed, yaw=0.0):
        return follow((0, 0, yaw), Trail((0, 0, 0), (gap, 0, 0)), speed, P)
    assert at(0.6, 0.15)[0] == 0.15 or math.isclose(at(0.6, 0.15)[0], 0.15, abs_tol=1e-6)
    assert at(0.8, 0.15)[0] == P['max_speed']
    assert at(0.5, 0.15)[0] < 0.15
    assert at(0.65, 0.0) == (0.0, 0.0, 'holding')
    assert at(0.41, 0.15) == (0.0, 0.0, 'too close')
    v, w, state = at(0.9, 0.0, yaw=math.pi / 2)
    assert (v, state) == (0.0, 'turning') and w < 0


def test_simulated_line_with_corner_and_stop():
    """Point robots: the gap stays in a band through a corner, a stop and a restart."""
    front, me, dt = [0.6, 0.0, 0.0], [0.0, 0.0, 0.0], 0.05
    trail, gaps = Trail(me, front), []
    for k in range(1600):
        t = k * dt
        v = 0.0 if 25 < t < 35 else 0.15
        w = 0.6 if 10 < t < 10 + math.pi / 1.2 else 0.0
        for r, (a, b) in ((front, (v, w)), (me, follow(me, trail, v, P)[:2])):
            r[2] += b * dt
            r[0] += a * math.cos(r[2]) * dt
            r[1] += a * math.sin(r[2]) * dt
        trail.add(front)
        trail.advance(me)
        gaps.append(trail.length())
    assert 0.5 < min(gaps) and max(gaps) < 0.7
