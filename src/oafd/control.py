"""Pure SI units in the control loop. RC conversion lives at the hardware boundary."""
import math
import numpy as np


def fresh(now, stamp, timeout):
    return stamp is not None and 0 <= now - stamp <= timeout


class PathPD:
    """The thesis controller at 20 Hz. The planner supplies geometry only.

    The original gain was 0.35 * (ToF in cm / map height). Coordinates here
    are already metric, so there are exactly 100 cm per input metre.
    """
    P = np.array([.92, .92, .92, .30])
    D = np.array([1.74, 1.74, 1.74, 1.20])
    LIMIT = np.array([30., 30., 30., 15.])

    def __init__(self):
        self.reset()

    def reset(self):
        self.previous = np.zeros(4)
        self.derivative = np.zeros(4)
        self.output = np.zeros(4)

    def command(self, position, rotation, points):
        """Return body FLU m/s and rad/s, keeping the original RC quantization."""
        if len(points) == 0:
            raise ValueError("Empty path")
        # Preserve master: last control point for <=11 points, otherwise
        # first. Yaw uses the lateral offset of the final point in the body.
        target = points[-1] if len(points) <= 11 else points[0]
        delta = rotation.T @ (target - position)
        lateral = (rotation.T @ (points[-1] - position))[1]
        error = np.array([*delta, lateral])
        if not np.isfinite(error).all():
            raise ValueError("Non-finite control error")
        self.derivative = self.D * (error - self.previous)
        self.previous = error
        signal = .35 * 100. * (self.P * error + self.derivative)
        self.output = np.rint(np.clip(signal, -self.LIMIT, self.LIMIT))
        return self.output[:3] / 100., math.radians(self.output[3])


def to_rc(flu, yaw_rate, gain=100.0, limit=30):
    """Tello SDK order is right, forward, up, clockwise. RC gain is empirical."""
    x, y, z = flu
    values = (-y * gain, x * gain, z * gain, -math.degrees(yaw_rate))
    if not all(map(math.isfinite, values)):
        return (0, 0, 0, 0)
    return tuple(int(round(max(-limit, min(limit, v)))) for v in values)


def legacy_rc(text, limit=30):
    parts = text.split()
    if len(parts) != 5 or parts[0] != "rc":
        raise ValueError("Only four-channel rc commands are accepted")
    return tuple(max(-limit, min(limit, int(x))) for x in parts[1:])


class Watchdog:
    """The driver uses a monotonic clock even if ROS time is paused."""
    def __init__(self, timeout):
        if not 0 < timeout <= 1.:
            raise ValueError("Command timeout must be in (0, 1] s")
        self.timeout = timeout
        self.reset()

    def reset(self):
        self.last = None
        self.rc = (0, 0, 0, 0)

    def update(self, now, rc):
        self.rc = rc
        self.last = now

    def sample(self, now):
        if not fresh(now, self.last, self.timeout):
            self.reset()
        return self.rc
