import csv
from time import monotonic
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from sense_explore.motion_log import MotionLog


def test_motion_log(monkeypatch, tmp_path):
    monkeypatch.setenv('SENSE_PROJECT_ROOT', str(tmp_path))
    log = MotionLog(True, Mock())
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.09, -0.18
    sample = Odometry()
    sample.twist.twist.linear.x = 0.085
    samples = {'/wheel/odom_raw': (sample, monotonic())}
    feedback = Mock(received=monotonic(), values={'command_frame_sent_count': '417',
                                                  'motor_state': 'enabled'})
    log.record('exploring', cmd, samples, (1., 2., 0.5), (3., 4., 0.7), 123, feedback)
    log.record('stopped: sensor, timeout', Twist(), {}, None, None, 124)
    log.record('shutdown', Twist(), {}, None, None, 125)
    log.close()
    assert log.path.parent == tmp_path / 'save' / 'sense_explore'
    with log.path.open(newline='') as stream:
        moving, stopped, shutdown = csv.DictReader(stream)
    assert moving['command_frame_sent_count'] == '417'
    assert moving['motor_state'] == 'enabled'
    assert float(moving['chassis_diag_age_s']) >= 0.
    assert moving['mode'] == 'drive'
    assert moving['cmd_wz_radps'] == '-0.18'
    assert moving['wheel_vx_mps'] == '0.085'
    assert moving['odom_x_m'] == '1.0' and moving['map_yaw_rad'] == '0.7'
    assert moving['ros_time_ns'] == '123'
    assert stopped['state'] == 'stopped: sensor, timeout'
    assert stopped['map_x_m'] == stopped['wheel_vx_mps'] == ''
    assert shutdown['state'] == 'shutdown'
    assert shutdown['cmd_vx_mps'] == shutdown['cmd_wz_radps'] == '0.0'


def test_preview_files_are_separate(monkeypatch, tmp_path):
    monkeypatch.setenv('SENSE_PROJECT_ROOT', str(tmp_path))
    for _ in range(2):
        log = MotionLog(False, Mock())
        log.record('preview', None, {}, None, None, 0)
        log.close()
    files = list((tmp_path / 'save' / 'sense_explore').glob('sense_explore_preview_*.csv'))
    assert len(files) == 2
    for path in files:
        with path.open(newline='') as stream:
            row, = csv.DictReader(stream)
        assert row['mode'] == 'preview'
        assert row['cmd_vx_mps'] == row['cmd_wz_radps'] == ''


def test_unwritable_directory(monkeypatch, tmp_path):
    monkeypatch.setenv('SENSE_PROJECT_ROOT', str(tmp_path))
    (tmp_path / 'save').mkdir()
    (tmp_path / 'save' / 'sense_explore').touch()
    logger = Mock()
    log = MotionLog(True, logger)
    log.record('waiting', Twist(), {}, None, None, 0)
    log.close()
    logger.error.assert_called_once()
