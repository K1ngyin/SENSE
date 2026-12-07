#!/usr/bin/env python3
"""Capture a single RGB frame and detect objects with YOLOv8n on the Rockchip NPU."""

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

from yolov8n_rknn import MODEL, ROOT, Yolov8n, draw_detections, verify_installation


def capture_camera_frame(cv2, device, width, height):
    sys.path.insert(0, str(ROOT.parent / "camera"))
    from capture_one_frame import configure_rgb_capture, resolve_rgb_device

    index = resolve_rgb_device(cv2, device, width, height)
    device_path = f"/dev/video{index}"
    capture = cv2.VideoCapture(index, cv2.CAP_V4L2)
    try:
        if not capture.isOpened():
            raise RuntimeError(f"Could not open {device_path}; check permissions and other camera users.")
        configure_rgb_capture(cv2, capture, width, height)
        # Match the Astra RGB-D capture script's ten-frame warmup for auto exposure.
        for _ in range(10):
            if not capture.grab():
                raise RuntimeError(f"Could not warm up {device_path}.")
        ok, image = capture.read()
        if not ok or image is None:
            raise RuntimeError(f"Could not capture an RGB frame from {device_path}.")
        captured_at = datetime.now().astimezone()
        if image.shape[:2] != (height, width):
            raise RuntimeError(
                f"{device_path} returned {image.shape[1]}x{image.shape[0]}; expected {width}x{height}."
            )
        return image, device_path, captured_at
    finally:
        capture.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "image", nargs="?", type=Path,
        help="optional local image; omit to capture one RGB frame from the camera",
    )
    parser.add_argument("--rgb-device", default="auto", help="auto, V4L2 index, or device path")
    parser.add_argument("--width", type=int, default=640, help="camera frame width")
    parser.add_argument("--height", type=int, default=480, help="camera frame height")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "results")
    args = parser.parse_args()

    try:
        verify_installation()
    except RuntimeError as exc:
        parser.exit(1, f"{exc}\n")

    import cv2

    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    image_source = {"source": "file"}
    if args.image is None:
        if args.width <= 0 or args.height <= 0:
            parser.error("Camera width and height must be positive.")
        try:
            image, device, captured_at = capture_camera_frame(
                cv2, args.rgb_device, args.width, args.height,
            )
        except RuntimeError as exc:
            parser.exit(1, f"Camera capture failed: {exc}\n")
        stem = captured_at.strftime("camera_%Y%m%d_%H%M%S_%f")
        image_path = output_dir / f"{stem}.rgb.png"
        if not cv2.imwrite(str(image_path), image):
            raise RuntimeError(f"Could not save {image_path}")
        image_source = {
            "source": "camera",
            "rgb_device": device,
            "captured_at": captured_at.isoformat(timespec="microseconds"),
        }
        print(f"Captured {args.width}x{args.height} from {device}: {image_path}")
    else:
        image_path = args.image.resolve()
        stem = image_path.stem
        image = cv2.imread(str(image_path))
        if image is None:
            parser.exit(1, f"Could not read image: {image_path}\n")

    with Yolov8n() as detector:
        detections, inference_ms = detector.detect(image)
    draw_detections(cv2, image, detections)

    annotated = output_dir / f"{stem}.detected.jpg"
    report = output_dir / f"{stem}.detections.json"
    if not cv2.imwrite(str(annotated), image):
        raise RuntimeError(f"Could not save {annotated}")

    result = {
        **image_source,
        "image": str(image_path),
        "image_width": image.shape[1],
        "image_height": image.shape[0],
        "model": str(MODEL),
        "runtime_version": detector.runtime_version,
        "driver_version": detector.driver_version,
        "score_threshold": detector.score_threshold,
        "inference_ms": round(inference_ms, 2),
        "detections": detections,
    }
    report.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"RKNN Runtime {detector.runtime_version}, driver {detector.driver_version}")
    print(f"{len(detections)} detection(s), RKNN inference call {inference_ms:.2f} ms")
    for detection in detections:
        print(f"{detection['category']:15} {detection['confidence']:.3f} {detection['bbox_xyxy']}")
    print(f"Image: {annotated.resolve()}\nJSON:  {report.resolve()}")


if __name__ == "__main__":
    main()
