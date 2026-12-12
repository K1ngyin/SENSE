"""One bounded retreat along recently traversed, mapped space."""
from collections import deque
import math

from chassis_driver.autonomous_explore import DEFAULTS


def displacement(origin, pose):
    x, y, yaw = origin
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return -(c*dx + s*dy), c*dy - s*dx


class ReverseRecovery:
    def __init__(self, distance, speed):
        if not 0. <= distance <= 0.20:
            raise ValueError('reverse_distance must be in [0, 0.20] m')
        self.distance = distance
        self.target = distance
        self.zero_depth = False
        self.speed = min(speed, DEFAULTS['reverse_speed_mps'])
        self.trail = deque(maxlen=120)
        self.blocked = None
        self.origin = None
        self.active = False
        self.wait_until_ns = None
        self.fault = None
        self.retry = False

    def forward(self, now, local):
        self.retry = False
        self.trail.append((now, local))
        # Returning to the same blockage must not create a back-and-forth loop.
        if self.origin and math.dist(local[:2], self.origin[:2]) > 0.30:
            self.origin = None

    def recent_distance(self, now, local):
        # A curved approach may only support part of a straight retreat.
        usable = 0.
        for t, previous in reversed(self.trail):
            if now - t > 12.:
                break
            back, side = displacement(local, previous)
            if abs(side) > 0.08 or back > self.distance + 0.12:
                break
            usable = max(usable, min(back, self.distance))
            if usable >= self.distance:
                break
        return usable if usable >= min(self.distance, 0.06) else 0.

    def interrupt(self, ros_ns, depth_timeout):
        if not depth_timeout:
            self.blocked = None
        if self.active and not depth_timeout:
            self.retry = True
            self.active = False
            self.wait_until_ns = ros_ns

    def finish(self, ros_ns, reason, *, retry=False):
        self.retry = retry
        self.active = False
        self.wait_until_ns = ros_ns
        return reason

    def step(self, now, ros_ns, frame_ns, local, vx, blocked, grid, pose, *, all_zero=False):
        """Return a status while handling recovery, or None for normal planning."""
        self.fault = None
        blocked = blocked or all_zero
        if self.wait_until_ns is not None:
            if abs(vx) > 0.015:
                self.wait_until_ns = ros_ns
            if abs(vx) > 0.015 or frame_ns <= self.wait_until_ns:
                return 'recovering: waiting for new depth after reverse'
            self.wait_until_ns = None

        if not self.active:
            if (not blocked or not self.distance or abs(vx) > 0.015
                    or (self.origin is not None and not self.retry)):
                self.blocked = None
                return None
            # Dropouts still command zero. Count only fresh observations and
            # forget a blockage after a long gap or a clear frame.
            if (self.blocked is None or now - self.last_seen > 0.8
                    or self.blocked[2] != all_zero):
                self.blocked = now, frame_ns, all_zero
            self.last_seen = now
            since, first, _ = self.blocked
            if now - since < 0.4 or frame_ns <= first:
                return ('recovering: confirming all-zero depth' if all_zero
                        else 'recovering: confirming depth blockage')
            if self.retry:
                # Only resume the unfinished portion of the original, checked path.
                back, side = displacement(self.origin, local)
                if (back < -0.02 or back >= self.target or abs(side) > 0.04
                        or math.cos(local[2] - self.origin[2]) < math.cos(0.15)):
                    self.retry = False
                    return 'stopped: reverse path changed'
            else:
                self.target = self.recent_distance(now, local)
                self.zero_depth = all_zero
                if self.zero_depth:
                    self.target = min(self.target, 0.10)
                if not self.target:
                    return 'stopped: no recent reverse path'
                back = 0.
            if not grid.safe_reverse(pose, self.target - back + self.braking_room(vx),
                                     rear_only=self.zero_depth):
                return 'stopped: rear corridor blocked or unknown'
            self.active = True
            if not self.retry:
                self.origin = local
            self.retry = False
            self.started, self.start_back = now, back
            self.blocked = None
            self.trail.clear()
        else:
            ros_ns = max(ros_ns, frame_ns)
            back, side = displacement(self.origin, local)
            elapsed = now - self.started
            if (back < -0.02 or vx > 0.04 or abs(side) > 0.04
                    or math.cos(local[2] - self.origin[2]) < math.cos(0.15)):
                self.fault = 'stopped: reverse motion mismatch'
                return self.finish(ros_ns, self.fault)
            if elapsed > 2.0 and back - self.start_back < 0.015 and back < self.target:
                self.fault = 'stopped: no reverse progress'
                return self.finish(ros_ns, self.fault, retry=True)
            if back >= self.target:
                return self.finish(ros_ns, 'recovering: reverse distance reached')
            if elapsed >= DEFAULTS['reverse_timeout_s']:
                self.fault = 'stopped: reverse timeout'
                return self.finish(ros_ns, self.fault, retry=True)
            if not grid.safe_reverse(pose, self.target - back + self.braking_room(vx),
                                     rear_only=self.zero_depth):
                return self.finish(ros_ns, 'stopped: rear corridor blocked or unknown', retry=True)
        return ('recovering: reversing after all-zero depth' if self.zero_depth
                else 'recovering: reversing for new depth')

    def braking_room(self, vx):
        speed = max(self.speed, abs(vx))
        return (DEFAULTS['braking_margin_m'] + speed * DEFAULTS['reaction_time_s']
                + speed**2 / (2 * DEFAULTS['braking_deceleration_mps2']))
