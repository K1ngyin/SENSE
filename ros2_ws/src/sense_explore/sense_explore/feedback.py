"""Watch the existing chassis diagnostics and gate replanning after a stop."""
import math


class Feedback:
    def __init__(self, *, require_diagnostics=False):
        self.require_diagnostics = require_diagnostics
        self.received = None
        self.values = {}
        self.counts = None
        self.ready = False
        self.zero_sent = -math.inf
        self.since = None
        self.failures = 0
        self.failed_pose = None

    def diagnostics(self, array, now):
        for status in array.status:
            if status.name != 'chassis_driver/serial_feedback':
                continue
            values = {item.key: item.value for item in status.values}
            self.received = now
            self.values = values
            self.zero_sent = -math.inf
            try:
                counts = tuple(int(values[k]) for k in (
                    'valid_frame_count', 'cmd_vel_received_count', 'command_frame_sent_count'))
                advancing = self.counts is not None and all(
                    a > b for a, b in zip(counts, self.counts))
                self.counts = counts
                self.ready = (advancing and values['connected'] == 'true'
                              and values['motor_state'] == 'enabled'
                              and float(values['last_frame_age_s']) <= 0.5)
                if (self.ready and float(values['last_command_linear_x_m_s']) == 0.
                        and float(values['last_command_angular_z_rad_s']) == 0.):
                    self.zero_sent = now
            except (KeyError, ValueError):
                self.ready = False

    def online(self, now):
        # Some replay sources only provide wheel/odometry topics.
        if self.received is None:
            return not self.require_diagnostics
        return self.ready and now - self.received <= 2.5

    def stop(self, now, pose, *, stalled):
        self.after = now
        self.still = None
        if self.since is None:
            self.since = now
            if stalled:
                self.failures = min(4, self.failures + 1)
                self.failed_pose = pose
            self.delay = 2. ** self.failures if stalled else 1.

    def waiting(self, now, vx, odom_vx, samples):
        if self.since is None:
            return False
        if not (abs(vx) <= .015 and abs(odom_vx) <= .025):
            self.still = None
            return True
        if self.still is None:
            self.still = now
        if (now - self.still < .4 or now - self.since < self.delay
                or (self.received is not None and self.zero_sent <= self.after)
                or any(samples[k][1] <= self.after for k in (
                    '/map', '/camera/depth/image_raw', '/wheel/odom_raw', '/odometry/filtered'))):
            return True
        self.since = None
        return False

    def progress(self, local):
        if self.failed_pose and math.dist(local[:2], self.failed_pose[:2]) > .05:
            self.failures = 0
            self.failed_pose = None
