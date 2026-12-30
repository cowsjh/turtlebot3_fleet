"""Geometry and speed rule of the follower, without ROS."""
import math


def compose(a, b):
    """Pose b (x, y, yaw) given in frame a, in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], math.tau)


def clamp(value, low, high):
    return max(low, min(high, value))


class Trail:
    """The way the robot in front has driven. The follower drives the same way instead of cutting corners."""

    STEP = 0.03  # m between points

    def __init__(self, me, front):
        self.points, self.front = [me[:2]], front[:2]
        self.add(front)

    def add(self, front):
        self.front = front[:2]
        while (d := math.dist(self.points[-1], self.front)) >= self.STEP:
            x, y = self.points[-1]
            self.points.append((x + (self.front[0] - x) * self.STEP / d, y + (self.front[1] - y) * self.STEP / d))

    def advance(self, me, reach=0.4):
        """Drop what is behind me. Looks only a little ahead, so a crossing trail is not mistaken for a shortcut."""
        near = self.points[:max(1, int(reach / self.STEP))]
        del self.points[:min(range(len(near)), key=lambda i: math.dist(near[i], me[:2]))]

    def length(self):
        """Path distance from me to the robot in front."""
        return self.STEP * (len(self.points) - 1) + math.dist(self.points[-1], self.front)

    def ahead(self, distance):
        i = round(distance / self.STEP)
        return self.points[i] if i < len(self.points) else self.front


def follow(me, trail, front_speed, p):
    """-> (v, w, state). p: the parameters of formation.yaml."""
    if math.dist(me[:2], trail.front) < p['min_safe_gap']:
        return 0.0, 0.0, 'too close'
    error = trail.length() - p['target_gap']
    if front_speed < 0.02 and abs(error) < p['tolerance']:
        return 0.0, 0.0, 'holding'
    v = clamp(max(0.0, front_speed) + p['gap_gain'] * error, 0.0, p['max_speed'])
    if v < 0.01:
        return 0.0, 0.0, 'waiting'
    x, y = trail.ahead(p['lookahead'])
    turn = math.remainder(math.atan2(y - me[1], x - me[0]) - me[2], math.tau)
    if abs(turn) > 0.8:  # turn on the spot first
        return 0.0, clamp(1.5 * turn, -1.0, 1.0), 'turning'
    return v * math.cos(turn), clamp(2 * v * math.sin(turn) / p['lookahead'], -1.2, 1.2), 'following'
