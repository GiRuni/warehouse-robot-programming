import math


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


class PointController:
    """Go-to-point law for a differential drive robot: rotate towards the
    target when the heading error is large, otherwise drive and steer."""

    def __init__(self):
        self.rotating = False

    def step(self, pose, target, p):
        x, y, yaw = pose
        dx = target[0] - x
        dy = target[1] - y
        dist = math.hypot(dx, dy)
        err = normalize_angle(math.atan2(dy, dx) - yaw)

        if self.rotating:
            if abs(err) < p['align_threshold'] / 2.0:
                self.rotating = False
        elif abs(err) > p['align_threshold']:
            self.rotating = True

        w = clamp(p['kp_angular'] * err, -p['max_angular'], p['max_angular'])
        if self.rotating:
            v = 0.0
        else:
            v = clamp(p['kp_linear'] * dist, p['min_linear'], p['max_linear'])
            v *= max(0.0, math.cos(err))
        return v, w, dist, err
