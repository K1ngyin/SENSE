"""Exercise the actual serial write wrapper with a fake port."""
import csv
from time import monotonic_ns
from unittest.mock import Mock

import pytest
import serial

from chassis_driver.command_log import CommandLog
from chassis_driver.protocol import encode_command_frame
from chassis_driver.serial_driver_node import ChassisDriverNode


def test_all_attempts_including_errors_and_shutdown(monkeypatch, tmp_path):
    monkeypatch.setenv('SENSE_PROJECT_ROOT', str(tmp_path))
    node = ChassisDriverNode.__new__(ChassisDriverNode)
    log = node._command_log = CommandLog(Mock())
    port = Mock(port='mock')
    port.write.side_effect = [11, 11, 4, serial.SerialException('unplugged'), 11, 11, 11]
    forward = encode_command_frame(.09, 0., -.288)
    reverse = encode_command_frame(-.06, 0., 0.)
    stop = encode_command_frame(0., 0., 0.)
    log.feedback = (monotonic_ns(), .08, .10)
    log.write(port, forward, 'active')
    log.write(port, reverse, 'active')
    with pytest.raises(serial.SerialTimeoutException):
        log.write(port, stop, 'timeout_zeroed')
    with pytest.raises(serial.SerialException):
        log.write(port, stop, 'disconnect_stop')
    node._write_shutdown_stop(port)
    log.close()
    assert log.path.parent == tmp_path / 'save' / 'stm32_commands'
    with log.path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == port.write.call_count == 7
    for i, (call, row) in enumerate(zip(port.write.call_args_list, rows), 1):
        assert int(row['seq']) == i
        assert bytes.fromhex(row['frame_hex']) == call.args[0]
        assert row['port'] == 'mock'
        assert row['feedback_vx_mps'] == '0.08'
    assert rows[0]['wz_radps'] == '-0.288'
    assert rows[1]['vx_mps'] == '-0.06'
    assert rows[2]['bytes_written'] == '4' and rows[2]['result'] == 'error'
    assert rows[3]['bytes_written'] == '' and 'unplugged' in rows[3]['error']
    assert [r['state'] for r in rows[-3:]] == ['shutdown_stop'] * 3
    assert all(r['result'] == 'ok' for r in rows[-3:])


def test_log_directory_failure_does_not_stop_writes(monkeypatch, tmp_path):
    monkeypatch.setenv('SENSE_PROJECT_ROOT', str(tmp_path))
    (tmp_path / 'save').mkdir()
    (tmp_path / 'save' / 'stm32_commands').touch()
    log = CommandLog(Mock())
    port = Mock()
    port.write.return_value = 11
    log.write(port, encode_command_frame(0., 0., 0.), 'waiting')
    log.close()
    port.write.assert_called_once()
    log.logger.error.assert_called_once()
