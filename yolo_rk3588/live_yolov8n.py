#!/usr/bin/env python3
"""Display live Astra RGB detections and performance on the Rockchip board."""

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path
from threading import Condition, Event, Thread
from time import perf_counter

from yolov8n_rknn import ROOT, Yolov8n, draw_detections, verify_installation

WINDOW = "SENSE YOLOv8n Live"
NPU_DEBUG = Path("/sys/kernel/debug/rknpu")
NPU_DEBUG_FILES = tuple(NPU_DEBUG / name for name in ("load", "volt", "power"))


class LatestFrame:
    """Read V4L2 continuously and keep only the newest frame."""

    def __init__(self, cv2, device, width, height):
        sys.path.insert(0, str(ROOT.parent / "camera"))
        from capture_one_frame import configure_rgb_capture, resolve_rgb_device

        self.index = resolve_rgb_device(cv2, device, width, height)
        self.size = (height, width)
        self.cv2 = cv2
        self.configure = configure_rgb_capture
        self.ready = Condition()
        self.stop = Event()
        self.sequence = 0
        self.image = None
        self.error = None
        self.worker = Thread(target=self.read, name="astra-rgb")

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.worker.join()

    def read(self):
        capture = self.cv2.VideoCapture(self.index, self.cv2.CAP_V4L2)
        try:
            if not capture.isOpened():
                raise RuntimeError(f"Could not open /dev/video{self.index}; check other camera users.")
            height, width = self.size
            self.configure(self.cv2, capture, width, height)
            for _ in range(10):
                if self.stop.is_set():
                    return
                if not capture.grab():
                    raise RuntimeError("Camera warmup failed.")
            while not self.stop.is_set():
                ok, image = capture.read()
                if not ok or image is None:
                    raise RuntimeError("Camera stopped delivering RGB frames.")
                if image.shape[:2] != self.size:
                    raise RuntimeError(f"Expected {width}x{height} RGB, got {image.shape[1]}x{image.shape[0]}.")
                with self.ready:
                    self.sequence += 1
                    self.image = image
                    self.ready.notify()
        except Exception as exc:
            with self.ready:
                self.error = str(exc)
                self.ready.notify()
        finally:
            capture.release()

    def next(self, previous):
        with self.ready:
            if not self.ready.wait_for(lambda: self.error or self.sequence > previous, timeout=5):
                raise RuntimeError("Timed out waiting for a fresh RGB frame.")
            if self.error:
                raise RuntimeError(self.error)
            return self.sequence, self.image

    def count(self):
        with self.ready:
            return self.sequence


def read_text(path):
    try:
        return path.read_text(encoding="ascii").strip()
    except OSError:
        return ""


def temperature(path):
    try:
        return float(read_text(path)) / 1000
    except ValueError:
        return None


def value(number, units, decimals=1):
    return "n/a" if number is None else f"{number:.{decimals}f}{units}"


def mhz(path):
    clock = read_text(path) if path else ""
    return value(int(clock) / 1e6 if clock.isdecimal() else None, " MHz", 0)


def load_percent(path):
    raw = read_text(path) if path else ""
    percent = raw.split("@")[0]
    return f"{percent}%" if percent.isdecimal() else "n/a"


class SystemMonitor:
    def __init__(self, psutil, sudo_metrics):
        self.psutil = psutil
        self.sudo_metrics = sudo_metrics
        self.process = psutil.Process()
        self.thermals = {
            read_text(zone / "type"): zone / "temp"
            for zone in Path("/sys/class/thermal").glob("thermal_zone*")
        }
        devfreq = Path("/sys/class/devfreq")
        self.npu_clock = next(devfreq.glob("*.npu/cur_freq"), None)
        self.gpu_clock = next(devfreq.glob("*.gpu/cur_freq"), None)
        self.gpu_load = next(devfreq.glob("*.gpu/load"), None)
        self.ddr_clock = devfreq / "dmc/cur_freq"
        self.ddr_load = devfreq / "dmc/load"
        hwmon = Path("/sys/class/hwmon").glob("hwmon*")
        self.fan_pwm = next((device / "pwm1" for device in hwmon
                             if read_text(device / "name") == "pwmfan"), None)
        self.psutil.cpu_percent()
        self.process.cpu_percent()

    def npu_debug(self):
        readings = {path.name: read_text(path) for path in NPU_DEBUG_FILES}
        if self.sudo_metrics and not all(readings.values()):
            try:
                result = subprocess.run(
                    ["sudo", "-n", "--", "/usr/bin/head", "-v", "-n", "1",
                     *(str(path) for path in NPU_DEBUG_FILES)],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=0.5,
                )
            except (OSError, subprocess.TimeoutExpired):
                return readings
            for path, sample in re.findall(r"^==> (.+) <==\n([^\n]+)", result.stdout, re.M):
                readings[Path(path).name] = sample.strip()
        return readings

    def sample(self):
        cpu = self.psutil.cpu_percent()
        app_cpu = self.process.cpu_percent()
        memory = self.psutil.virtual_memory()
        rss = self.process.memory_info().rss / 2**20
        temperatures = {name: temperature(path) for name, path in self.thermals.items()}
        cpu_zones = [temp for name, temp in temperatures.items()
                     if name.startswith(("bigcore", "littlecore", "cpu")) and temp is not None]
        soc = value(temperatures.get("soc-thermal"), " C")
        cpu_temp = value(max(cpu_zones, default=None), " C")
        npu_temp = value(temperatures.get("npu-thermal"), " C")
        gpu_temp = value(temperatures.get("gpu-thermal"), " C")

        npu_data = self.npu_debug()
        cores = re.findall(r"Core(\d+)\s*:\s*(\d+)\s*%", npu_data["load"], re.I)
        npu_load = " ".join(f"C{core} {load}%" for core, load in cores) or "n/a"
        microvolts = npu_data["volt"]
        voltage = value(int(microvolts) / 1e6 if microvolts.isdecimal() else None, " V", 3)
        state = npu_data["power"] or "n/a"
        pwm = read_text(self.fan_pwm) if self.fan_pwm else ""

        little = value(temperatures.get("littlecore-thermal"), " C")
        big0 = value(temperatures.get("bigcore0-thermal"), " C")
        big1 = value(temperatures.get("bigcore1-thermal"), " C")
        center = value(temperatures.get("center-thermal"), " C")
        return (
            f"CPU {cpu:.1f}% | App {app_cpu:.1f}% (1 core=100%)"
            f" | RAM {memory.percent:.1f}% | RSS {rss:.0f} MiB",
            f"Temp SoC {soc} | CPU max {cpu_temp} | NPU {npu_temp} | GPU {gpu_temp}",
            f"Temp Little {little} | Big0 {big0} | Big1 {big1} | Center {center}",
            f"NPU {npu_load} | Clock {mhz(self.npu_clock)} | {voltage} | State {state}",
            f"GPU {load_percent(self.gpu_load)} @ {mhz(self.gpu_clock)}"
            f" | DDR {load_percent(self.ddr_load)} @ {mhz(self.ddr_clock)} | Fan PWM {pwm or 'n/a'}",
        )


def status_image(cv2, image, lines):
    line_height = 21
    panel_height = line_height * len(lines) + 10
    screen = cv2.copyMakeBorder(image, panel_height, 0, 0, 0, cv2.BORDER_CONSTANT, value=(24, 24, 24))
    font = cv2.FONT_HERSHEY_SIMPLEX
    for index, line in enumerate(lines):
        (width, _), _ = cv2.getTextSize(line, font, 0.48, 1)
        scale = min(0.48, 0.48 * (screen.shape[1] - 16) / max(1, width))
        cv2.putText(screen, line, (8, 18 + index * line_height), font, scale,
                    (229, 243, 230), 1, cv2.LINE_AA)
    return screen


def run(cv2, psutil, args):
    if not args.headless:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
    monitor = SystemMonitor(psutil, args.sudo_metrics)
    stream = LatestFrame(cv2, args.rgb_device, args.width, args.height)
    with Yolov8n() as detector, stream:
        print(f"/dev/video{stream.index} | {args.width}x{args.height} | "
              f"RKNN Runtime {detector.runtime_version} | driver {detector.driver_version}", flush=True)
        first_sequence, _ = stream.next(0)
        sequence = last_captured = first_sequence
        start = last_sample = perf_counter()
        processed = dropped = sample_frames = 0
        inference_total = 0
        lines = ("Measuring capture, inference and system usage ...", *monitor.sample())
        while True:
            sequence, image = stream.next(sequence)
            detections, inference_ms = detector.detect(image)
            processed += 1
            dropped = sequence - first_sequence - processed
            sample_frames += 1
            inference_total += inference_ms
            now = perf_counter()
            elapsed = now - last_sample
            if elapsed >= 1:
                captured = stream.count()
                lines = (
                    f"Camera {(captured - last_captured) / elapsed:.1f} FPS | "
                    f"Detection {sample_frames / elapsed:.1f} FPS | "
                    f"RKNN {inference_total / sample_frames:.1f} ms | Dropped {dropped}",
                    *monitor.sample(),
                )
                print(" | ".join(lines), flush=True)
                last_captured, last_sample = captured, now
                sample_frames = 0
                inference_total = 0

            if not args.headless:
                draw_detections(cv2, image, detections)
                screen = status_image(cv2, image, lines)
                if processed == 1:
                    width = min(screen.shape[1], 960)
                    height = round(screen.shape[0] * width / screen.shape[1])
                    cv2.resizeWindow(WINDOW, width, height)
                cv2.imshow(WINDOW, screen)
                key = cv2.waitKey(1) & 0xff
                if key in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            if args.duration and now - start >= args.duration:
                break
        elapsed = perf_counter() - start
        print(f"Processed {processed} frames in {elapsed:.2f} s "
              f"({processed / elapsed:.2f} FPS average, {dropped} superseded frames).", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rgb-device", default="auto", help="auto, V4L2 index, or device path")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--duration", type=float, default=0, help="stop after this many seconds (0: until quit)")
    parser.add_argument("--headless", action="store_true", help="log metrics without opening a window")
    parser.add_argument("--sudo-metrics", action="store_true",
                        help="request sudo in the terminal for read-only NPU debug metrics")
    args = parser.parse_args()
    if args.width <= 0 or args.height <= 0 or not 0 <= args.duration < float("inf"):
        parser.error("Width and height must be positive, and duration finite and nonnegative.")
    if not args.headless and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        parser.error("Open this from the board's graphical desktop or use --headless.")
    try:
        verify_installation()
    except RuntimeError as exc:
        parser.exit(1, f"{exc}\n")

    if args.sudo_metrics and not all(os.access(path, os.R_OK) for path in NPU_DEBUG_FILES):
        try:
            subprocess.run(["sudo", "-v"], check=True)
        except (OSError, subprocess.CalledProcessError) as exc:
            parser.exit(1, f"Could not authorize NPU metrics via sudo: {exc}\n")

    import cv2
    import psutil
    import torch

    # DFL post-processing is small. A single worker avoids competing with capture and display.
    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    try:
        run(cv2, psutil, args)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, cv2.error) as exc:
        parser.exit(1, f"Live detection failed: {exc}\n")
    finally:
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
