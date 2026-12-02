#!/usr/bin/env python3
"""Capture time-matched Astra Pro Plus RGB-depth pairs."""

import argparse
import csv
from collections import deque
from datetime import datetime
import multiprocessing as mp
import os
import re
import select
import shutil
import struct
import subprocess
import sys
import time
from queue import Empty, Full
from pathlib import Path


def load_dependencies():
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError(
            "NumPy/OpenCV are missing. Activate the project virtual environment "
            "and run: python -m pip install -r requirements.txt"
        ) from exc
    return cv2, np


def find_depth_helper():
    user_install = Path.home() / ".local" / "bin" / "openni_depth_capture"
    if user_install.is_file():
        return user_install
    from_path = shutil.which("openni_depth_capture")
    if from_path:
        return Path(from_path)
    raise RuntimeError(
        "OpenNI depth helper is missing. First run camera/install_astra_openni.sh "
        "with the official Linux ARM64 OpenNI SDK archive."
    )


def resolve_rgb_device(cv2, device, width, height):
    device_text = str(device)
    if device_text == "auto":
        return find_rgb_device(cv2, width, height)
    match = re.fullmatch(r"(?:/dev/video)?(\d+)", device_text)
    if match is None:
        resolved_name = Path(device_text).resolve().name
        match = re.fullmatch(r"video(\d+)", resolved_name)
    if match is None:
        raise RuntimeError(
            "Unsupported RGB device '{}'. Use 'auto', a device index such "
            "as 0, /dev/video0, or a /dev/v4l/by-id symlink.".format(device_text)
        )
    return int(match.group(1))


def rgb_capture_process(device_index, width, height, frames, stop, errors,
                       counters):
    try:
        import cv2
    except ImportError as exc:
        errors.put("NumPy/OpenCV are missing: {}".format(exc))
        return

    capture = cv2.VideoCapture(device_index, cv2.CAP_V4L2)
    if not capture.isOpened():
        errors.put("Cannot open RGB camera /dev/video{}".format(device_index))
        return
    configure_rgb_capture(cv2, capture, width, height)
    try:
        # Discard startup frames while the depth stream is being initialized.
        warmup = 10
        while not stop.is_set():
            ok, image = capture.read()
            stamp_ns = time.monotonic_ns()
            if not ok or image is None:
                with counters.get_lock():
                    counters[1] += 1
                time.sleep(0.01)
                continue
            if image.shape[1] != width or image.shape[0] != height:
                errors.put(
                    "RGB frame is {}x{}; requested {}x{}"
                    .format(image.shape[1], image.shape[0], width, height)
                )
                return
            with counters.get_lock():
                counters[0] += 1
            if warmup:
                warmup -= 1
                continue
            sample = (stamp_ns, image)
            try:
                frames.put_nowait(sample)
            except Full:
                try:
                    frames.get_nowait()
                    with counters.get_lock():
                        counters[2] += 1
                except Empty:
                    pass
                try:
                    frames.put_nowait(sample)
                except Full:
                    with counters.get_lock():
                        counters[2] += 1
    except Exception as exc:
        errors.put("RGB capture failed: {}".format(exc))
    finally:
        capture.release()


def configure_rgb_capture(cv2, capture, width, height):
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    capture.set(cv2.CAP_PROP_FOURCC, fourcc)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return fourcc


def find_rgb_device(cv2, width, height):
    candidates = sorted(
        int(match.group(1))
        for path in Path("/dev").glob("video[0-9]*")
        if (match := re.fullmatch(r"video(\d+)", path.name))
    )
    for device_index in candidates:
        capture = cv2.VideoCapture(device_index, cv2.CAP_V4L2)
        if not capture.isOpened():
            capture.release()
            continue
        try:
            requested_fourcc = configure_rgb_capture(cv2, capture, width, height)
            actual_fourcc = int(capture.get(cv2.CAP_PROP_FOURCC))
            if actual_fourcc not in (0, requested_fourcc):
                continue
            for _ in range(10):
                ok, image = capture.read()
                if ok and image is not None:
                    if image.shape[1] == width and image.shape[0] == height:
                        return device_index
                    break
        finally:
            capture.release()
    raise RuntimeError(
        "Could not auto-detect an RGB V4L2 device returning MJPG frames at "
        "{}x{}. Check `v4l2-ctl --list-devices`, supported formats, and "
        "camera permissions; or set --rgb-device explicitly.".format(width, height)
    )


DEPTH_PACKET = struct.Struct("<8sQQIIIBB")
DEPTH_MAGIC = b"ASDEP001"


class DepthPacketReader:
    def __init__(self, stream):
        self.stream = stream
        self.buffer = bytearray()
        self.noise_bytes = 0
        self.prefix = bytearray()

    def _fill(self, size, deadline):
        descriptor = self.stream.fileno()
        while len(self.buffer) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Timed out waiting for an RGB-depth pair")
            readable, _, _ = select.select([descriptor], [], [], remaining)
            if not readable:
                raise TimeoutError("Timed out waiting for an RGB-depth pair")
            chunk = os.read(descriptor, max(4096, size - len(self.buffer)))
            if not chunk:
                detail = bytes(self.prefix).hex(" ")
                raise RuntimeError(
                    "OpenNI depth stream ended before a complete frame header; "
                    "stdout prefix (hex): {}. Rebuild the helper from "
                    "camera/openni_depth_capture.cpp."
                    .format(detail or "(empty)")
                )
            if len(self.prefix) < 64:
                self.prefix.extend(chunk[:64 - len(self.prefix)])
            self.buffer.extend(chunk)

    def read_exact(self, size, deadline):
        self._fill(size, deadline)
        result = bytes(self.buffer[:size])
        del self.buffer[:size]
        return result

    def read_header(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            self._fill(len(DEPTH_MAGIC), deadline)
            marker_index = self.buffer.find(DEPTH_MAGIC)
            if marker_index >= 0:
                self.noise_bytes += marker_index
                del self.buffer[:marker_index]
                return self.read_exact(DEPTH_PACKET.size, deadline)
            # Retain a possible partial magic marker spanning the next read.
            discard = max(0, len(self.buffer) - len(DEPTH_MAGIC) + 1)
            self.noise_bytes += discard
            del self.buffer[:discard]
            self._fill(len(self.buffer) + 1, deadline)


def read_depth_packet(reader, timeout):
    try:
        header = reader.read_header(timeout)
    except TimeoutError as exc:
        detail = bytes(reader.prefix).hex(" ")
        raise RuntimeError(
            "No ASDEP001 binary frame header arrived; stdout prefix (hex): "
            "{}. Rebuild the helper from camera/openni_depth_capture.cpp."
            .format(detail or "(empty)")
        ) from exc
    magic, host_ns, device_us, width, height, byte_count, units_code, aligned = \
        DEPTH_PACKET.unpack(header)
    if magic != DEPTH_MAGIC:
        raise RuntimeError("Invalid OpenNI stream packet marker")
    if width <= 0 or height <= 0 or byte_count != width * height * 2:
        raise RuntimeError("Invalid dimensions in OpenNI stream packet")
    raw = reader.read_exact(byte_count, time.monotonic() + timeout)
    return {
        "host_ns": host_ns,
        "device_us": device_us,
        "width": width,
        "height": height,
        "depth": np_from_raw(raw, width, height),
        "units": {0: "MM", 1: "100UM", 2: "RAW"}.get(units_code, "RAW"),
        "aligned": bool(aligned),
    }


def np_from_raw(raw, width, height):
    import numpy as np
    return np.frombuffer(raw, dtype="<u2").reshape((height, width)).copy()


def check_rgb_error(errors, state):
    try:
        state["error"] = errors.get_nowait()
    except Empty:
        pass


def drain_rgb_queue(frames, buffered, errors, state):
    check_rgb_error(errors, state)
    while True:
        try:
            buffered.append(frames.get_nowait())
        except Empty:
            return


def wait_for_rgb_window(frames, buffered, depth_stamp_ns, max_skew_ns,
                        timeout, errors, state):
    deadline = time.monotonic() + timeout
    target_ns = depth_stamp_ns + max_skew_ns
    drain_rgb_queue(frames, buffered, errors, state)
    while not buffered or buffered[-1][0] < target_ns:
        check_rgb_error(errors, state)
        if state["error"]:
            raise RuntimeError(state["error"])
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Timed out waiting for a matching RGB frame")
        try:
            buffered.append(frames.get(timeout=min(remaining, 0.1)))
        except Empty:
            continue
        drain_rgb_queue(frames, buffered, errors, state)


def save_pair(cv2, rgb, depth_packet, rgb_stamp_ns, index, output_dir,
              manifest_writer, manifest_file):
    if rgb.shape[1] != depth_packet["width"] or \
            rgb.shape[0] != depth_packet["height"]:
        raise RuntimeError(
            "RGB/depth dimensions differ ({}x{} vs {}x{}); depth registration "
            "is required for pixel-aligned RGB-D input."
            .format(rgb.shape[1], rgb.shape[0], depth_packet["width"],
                    depth_packet["height"])
        )
    stem = "frame_{:06d}".format(index)
    rgb_path = output_dir / (stem + "_rgb.png")
    depth_path = output_dir / (stem + "_depth.png")
    rgb_temp = output_dir / ("." + stem + "_rgb.tmp.png")
    depth_temp = output_dir / ("." + stem + "_depth.tmp.png")
    if not cv2.imwrite(str(rgb_temp), rgb):
        raise RuntimeError("Failed to write {}".format(rgb_temp))
    if not cv2.imwrite(str(depth_temp), depth_packet["depth"]):
        rgb_temp.unlink(missing_ok=True)
        raise RuntimeError("Failed to write {}".format(depth_temp))
    os.replace(rgb_temp, rgb_path)
    os.replace(depth_temp, depth_path)
    skew_ms = (rgb_stamp_ns - depth_packet["host_ns"]) / 1_000_000.0
    manifest_writer.writerow({
        "index": index,
        "rgb_file": rgb_path.name,
        "depth_file": depth_path.name,
        "rgb_host_monotonic_ns": rgb_stamp_ns,
        "depth_host_monotonic_ns": depth_packet["host_ns"],
        "depth_device_timestamp_us": depth_packet["device_us"],
        "receive_skew_ms": "{:.3f}".format(skew_ms),
        "depth_units": depth_packet["units"],
        "depth_to_color_aligned": int(depth_packet["aligned"]),
    })
    manifest_file.flush()
    return skew_ms


def capture_matched_pairs(cv2, helper, device_index, args, output_dir):
    context = mp.get_context("spawn")
    frames = context.Queue(maxsize=12)
    errors = context.Queue(maxsize=1)
    stop = context.Event()
    counters = context.Array("Q", [0, 0, 0])
    state = {"error": None}
    rgb_process = context.Process(
        target=rgb_capture_process,
        args=(device_index, args.width, args.height, frames, stop, errors,
              counters),
        name="rgb-capture",
    )
    process = None
    reader = None
    buffered_rgb = deque()
    skew_values = []
    depth_unmatched = 0
    rgb_unmatched = 0
    unaligned_pairs = 0
    manifest_path = output_dir / "pairs.csv"
    try:
        rgb_process.start()
        process = subprocess.Popen(
            [str(helper), "--stream"], stdout=subprocess.PIPE, stderr=None,
            bufsize=0,
        )
        reader = DepthPacketReader(process.stdout)
        fieldnames = [
            "index", "rgb_file", "depth_file", "rgb_host_monotonic_ns",
            "depth_host_monotonic_ns", "depth_device_timestamp_us",
            "receive_skew_ms", "depth_units", "depth_to_color_aligned",
        ]
        with manifest_path.open("w", newline="", encoding="utf-8") as manifest_file:
            writer = csv.DictWriter(manifest_file, fieldnames=fieldnames)
            writer.writeheader()
            pair_deadline = time.monotonic() + args.timeout
            while len(skew_values) < args.count:
                pair_index = len(skew_values) + 1
                remaining = pair_deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(
                        "No RGB-depth pair met the {:.1f} ms limit within "
                        "{:.1f} seconds"
                        .format(args.max_skew_ms, args.timeout)
                    )
                packet = read_depth_packet(reader, remaining)
                wait_for_rgb_window(
                    frames, buffered_rgb, packet["host_ns"],
                    int(args.max_skew_ms * 1_000_000), remaining, errors,
                    state,
                )
                min_stamp = packet["host_ns"] - int(args.max_skew_ms * 1_000_000)
                while buffered_rgb and buffered_rgb[0][0] < min_stamp:
                    buffered_rgb.popleft()
                    rgb_unmatched += 1

                candidates = [
                    (abs(stamp - packet["host_ns"]), i)
                    for i, (stamp, _) in enumerate(buffered_rgb)
                    if abs(stamp - packet["host_ns"]) <=
                    int(args.max_skew_ms * 1_000_000)
                ]
                if not candidates:
                    depth_unmatched += 1
                    continue
                _, best_index = min(candidates)
                rgb_stamp_ns, rgb = buffered_rgb[best_index]
                rgb_unmatched += best_index
                for _ in range(best_index + 1):
                    buffered_rgb.popleft()
                if not packet["aligned"]:
                    unaligned_pairs += 1
                skew_values.append(save_pair(
                    cv2, rgb, packet, rgb_stamp_ns, pair_index, output_dir,
                    writer, manifest_file,
                ))
                pair_deadline = time.monotonic() + args.timeout
    finally:
        stop.set()
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        rgb_process.join(timeout=3)
        if rgb_process.is_alive():
            rgb_process.terminate()
            rgb_process.join(timeout=3)
        with counters.get_lock():
            state["frames_read"] = counters[0]
            state["read_errors"] = counters[1]
            state["queue_drops"] = counters[2]
        state["unaligned_pairs"] = unaligned_pairs
        state["helper_stdout_noise_bytes"] = (
            reader.noise_bytes if reader is not None else 0
        )
        check_rgb_error(errors, state)

    if state["error"]:
        raise RuntimeError(state["error"])
    if not skew_values:
        raise RuntimeError(
            "No RGB-depth pairs met the {:.1f} ms limit. Check camera timing, "
                "then inspect the capture timing before changing the limit."
            .format(args.max_skew_ms)
        )
    return skew_values, depth_unmatched, rgb_unmatched, state


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Capture time-matched RGB-depth pairs from an Orbbec Astra Pro Plus."
        )
    )
    parser.add_argument(
        "--rgb-device", default="auto",
        help="V4L2 device index/path, or auto to detect the RGB stream (default: auto)",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument(
        "--count", type=int, default=1,
        help="Number of matched pairs to save (default: 1)",
    )
    parser.add_argument(
        "--max-skew-ms", type=float, default=20.0,
        help="Maximum host receive-time difference for a pair (default: 20 ms)",
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument(
        "--output-dir", type=Path, default=None,
        help="New output directory; defaults to camera/test_img/session_<time>",
    )
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")
    if args.count <= 0:
        parser.error("--count must be greater than zero")
    if args.max_skew_ms <= 0:
        parser.error("--max-skew-ms must be greater than zero")

    try:
        cv2, np = load_dependencies()
        helper = find_depth_helper()
        device_index = resolve_rgb_device(
            cv2, args.rgb_device, args.width, args.height
        )
        print("RGB device: /dev/video{} (requested {}x{}, MJPG)".format(
            device_index, args.width, args.height
        ))

        if args.output_dir is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            output_dir = Path(__file__).resolve().parent / "test_img" / (
                "session_" + timestamp
            )
        else:
            output_dir = args.output_dir.expanduser().resolve()
        output_dir.mkdir(parents=True, exist_ok=False)

        print(
            "Collecting {} matched pair(s); maximum host receive-time skew: "
            "{:.1f} ms".format(args.count, args.max_skew_ms)
        )
        skews, depth_unmatched, rgb_unmatched, state = capture_matched_pairs(
            cv2, helper, device_index, args, output_dir
        )
        valid_counts = []
        for index in range(1, len(skews) + 1):
            depth = cv2.imread(
                str(output_dir / "frame_{:06d}_depth.png".format(index)),
                cv2.IMREAD_UNCHANGED,
            )
            if depth is not None:
                valid_counts.append(int(np.count_nonzero(depth)))

        print("Saved {} matched pair(s) in {}".format(len(skews), output_dir))
        print("Pair manifest: {}".format(output_dir / "pairs.csv"))
        if state["helper_stdout_noise_bytes"]:
            print(
                "Warning: skipped {} non-frame byte(s) before OpenNI packets."
                .format(state["helper_stdout_noise_bytes"])
            )
        abs_skews = [abs(skew) for skew in skews]
        print("Absolute receive-time skew (ms): min={:.3f}, max={:.3f}, mean={:.3f}".format(
            min(abs_skews), max(abs_skews),
            sum(abs_skews) / len(abs_skews)
        ))
        print(
            "Unmatched frames: depth={}, RGB={}, RGB queue drops={}".format(
                depth_unmatched, rgb_unmatched, state["queue_drops"]
            )
        )
        if state["unaligned_pairs"]:
            print(
                "Warning: {} saved depth frame(s) were not registered to RGB; "
                "do not use them as pixel-aligned RGB-D input.".format(
                    state["unaligned_pairs"]
                )
            )
        if state["read_errors"]:
            print("RGB read errors: {}".format(state["read_errors"]))
        if valid_counts:
            print("Nonzero depth pixels: min={}, max={}".format(
                min(valid_counts), max(valid_counts)
            ))
        return 0
    except (RuntimeError, OSError, subprocess.SubprocessError, TimeoutError) as exc:
        print("Camera capture failed: {}".format(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
