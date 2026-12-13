"""Per-run CSV telemetry. Keep filesystem writes out of the control timer."""
import csv
from datetime import datetime
import os
from pathlib import Path
from queue import Full, Queue
from threading import Thread
from time import monotonic


DIAGNOSTICS = ('connected', 'motor_state', 'valid_frame_count', 'cmd_vel_received_count',
               'command_frame_sent_count', 'nonzero_command_frame_sent_count')
COLUMNS = (
    'timestamp', 'elapsed_s', 'ros_time_ns', 'mode', 'state',
    'cmd_vx_mps', 'cmd_wz_radps', 'wheel_vx_mps', 'wheel_wz_radps',
    'ekf_vx_mps', 'ekf_wz_radps', 'odom_x_m', 'odom_y_m', 'odom_yaw_rad',
    'map_x_m', 'map_y_m', 'map_yaw_rad',
    'wheel_age_s', 'ekf_age_s', 'map_age_s', 'depth_age_s',
    'chassis_diag_age_s', *DIAGNOSTICS,
)


def velocity(sample):
    if sample is None:
        return None, None
    twist = sample[0].twist.twist
    return twist.linear.x, twist.angular.z


class MotionLog:
    def __init__(self, move, logger):
        self.logger = logger
        self.mode = 'drive' if move else 'preview'
        self.start = monotonic()
        root = Path(os.environ.get('SENSE_PROJECT_ROOT') or '~/project/SENSE').expanduser()
        stamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
        filename = f'sense_explore_{self.mode}_{stamp}_{os.getpid()}.csv'
        self.path = root / 'save' / 'sense_explore' / filename
        self.rows = Queue(maxsize=300)
        self.dropped = 0
        self.thread = Thread(target=self._write, name='motion-log', daemon=True)
        self.thread.start()

    def _write(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open('x', newline='', encoding='utf-8', buffering=1) as stream:
                writer = csv.writer(stream)
                writer.writerow(COLUMNS)
                self.logger.info(f'Motion log: {self.path}')
                while (row := self.rows.get()) is not None:
                    writer.writerow(row)
        except OSError as exc:
            self.logger.error(f'Motion logging disabled for {self.path}: {exc}')

    def record(self, state, command, samples, local, pose, ros_ns, feedback=None):
        if not self.thread.is_alive():
            return
        wheel = samples.get('/wheel/odom_raw')
        ekf = samples.get('/odometry/filtered')
        inputs = (wheel, ekf, samples.get('/map'), samples.get('/camera/depth/image_raw'))
        now = monotonic()
        ages = [round(now - s[1], 4) if s else None for s in inputs]
        cmd = (command.linear.x, command.angular.z) if command is not None else (None, None)
        missing = (None, None, None)
        diag_age, values = None, {}
        if feedback is not None and feedback.received is not None:
            diag_age, values = round(now - feedback.received, 4), feedback.values
        row = (datetime.now().astimezone().isoformat(timespec='milliseconds'),
               round(now - self.start, 4), ros_ns, self.mode, state,
               *cmd, *velocity(wheel), *velocity(ekf),
               *(local or missing), *(pose or missing), *ages, diag_age,
               *(values.get(key) for key in DIAGNOSTICS))
        try:
            self.rows.put_nowait(row)
        except Full:
            self.dropped += 1
            if self.dropped == 1:
                self.logger.warning('Motion log queue full, dropping samples')

    def close(self):
        if self.thread.is_alive():
            try:
                self.rows.put(None, timeout=1.0)
            except Full:
                self.logger.error('Motion log queue stalled during shutdown')
                return
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                self.logger.error('Motion log did not finish flushing')
        if self.dropped:
            self.logger.warning(f'Motion log dropped {self.dropped} samples')
