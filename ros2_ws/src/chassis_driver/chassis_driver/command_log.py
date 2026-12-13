"""Record each STM32 command write attempt without doing disk I/O on the serial thread."""
import csv
from datetime import datetime
import os
from pathlib import Path
from queue import SimpleQueue
import struct
from threading import Thread
from time import monotonic_ns, time_ns

import serial


COLUMNS = (
    'timestamp', 'unix_ns', 'elapsed_s', 'seq', 'port', 'state', 'frame_hex',
    'vx_mps', 'vy_mps', 'wz_radps', 'bytes_written', 'write_ms', 'result', 'error',
    'feedback_vx_mps', 'feedback_wz_radps', 'feedback_age_s',
)


class CommandLog:
    def __init__(self, logger):
        self.logger = logger
        root = Path(os.environ.get('SENSE_PROJECT_ROOT') or '~/project/SENSE').expanduser()
        stamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
        self.path = root / 'save' / 'stm32_commands' / f'stm32_commands_{stamp}_{os.getpid()}.csv'
        self.start = monotonic_ns()
        self.sequence = 0
        self.feedback = None
        self.rows = SimpleQueue()
        self.thread = Thread(target=self._save, name='stm32-command-log', daemon=True)
        self.thread.start()

    def _save(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open('x', encoding='utf-8', newline='', buffering=1) as stream:
                writer = csv.writer(stream)
                writer.writerow(COLUMNS)
                self.logger.info(f'STM32 command log: {self.path}')
                while (row := self.rows.get()) is not None:
                    wall, start, seq, port, state, data, count, duration, error, feedback = row
                    stamp = datetime.fromtimestamp(wall / 1e9).astimezone()
                    speeds = [n / 1000. for n in struct.unpack_from('>hhh', data, 3)]
                    measured = (None, None, None)
                    if feedback is not None:
                        when, vx, wz = feedback
                        measured = (vx, wz, round((start - when) / 1e9, 6))
                    writer.writerow((
                        stamp.isoformat(timespec='microseconds'), wall,
                        round((start - self.start) / 1e9, 6), seq, port, state, data.hex(' '),
                        *speeds, count, round(duration / 1e6, 3), 'error' if error else 'ok',
                        error, *measured))
        except OSError as exc:
            self.logger.error(f'STM32 command logging disabled for {self.path}: {exc}')

    def write(self, port, data, state):
        """One row per call, even on partial writes or a disconnected port."""
        self.sequence += 1
        count, error = None, ''
        wall, start = time_ns(), monotonic_ns()
        try:
            count = port.write(data)
            if count != len(data):
                raise serial.SerialTimeoutException(f'short command write: {count}/{len(data)} bytes')
        except Exception as exc:
            error = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            duration = monotonic_ns() - start
            if self.thread.is_alive():
                self.rows.put((wall, start, self.sequence, getattr(port, 'port', ''), state,
                               data, count, duration, error, self.feedback))

    def close(self):
        self.rows.put(None)
        self.thread.join(timeout=2.)
        if self.thread.is_alive():
            self.logger.error('STM32 command log did not finish flushing')
