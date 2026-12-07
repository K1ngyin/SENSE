"""Shared Rockchip YOLOv8n INT8 inference and drawing."""

import ctypes
import os
import sys
from pathlib import Path
from time import perf_counter

ROOT = Path(__file__).resolve().parent
ZOO = (ROOT / ".rknn" / "model-zoo").resolve()
RUNTIME = ROOT / ".rknn/lib/librknnrt.so"
MODEL = ROOT / "models" / "yolov8n-rk3588-int8.rknn"


def verify_installation():
    if not MODEL.is_file() or not ZOO.is_dir() or not RUNTIME.is_file():
        raise RuntimeError("Run setup_rk3588.sh first.")
    if Path(sys.prefix).resolve() != ROOT / ".venv":
        raise RuntimeError(f"Run with {ROOT / '.venv/bin/python'}.")


# ARM64 ABI from the pinned RKNN Runtime's rknn_api.h.
class RknnInput(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("buf", ctypes.c_void_p),
        ("size", ctypes.c_uint32),
        ("pass_through", ctypes.c_uint8),
        ("type", ctypes.c_int),
        ("fmt", ctypes.c_int),
    ]


class RknnOutput(ctypes.Structure):
    _fields_ = [
        ("want_float", ctypes.c_uint8),
        ("is_prealloc", ctypes.c_uint8),
        ("index", ctypes.c_uint32),
        ("buf", ctypes.c_void_p),
        ("size", ctypes.c_uint32),
    ]


class RknnSdkVersion(ctypes.Structure):
    _fields_ = [("api", ctypes.c_char * 256), ("driver", ctypes.c_char * 256)]


class Yolov8n:
    # Rockchip's export has box distributions, class scores, and score sums at each scale.
    OUTPUT_SHAPES = [(1, channels, size, size) for size in (80, 40, 20)
                     for channels in (64, 80, 1)]

    def __init__(self):
        import cv2
        import numpy as np

        sys.path.insert(0, str(ZOO / "examples/yolov8/python"))
        sys.path.insert(0, str(ZOO))
        from py_utils.coco_utils import COCO_test_helper
        import yolov8

        self.cv2 = cv2
        self.np = np
        self.model = yolov8
        self.letterbox = COCO_test_helper
        self.score_threshold = yolov8.OBJ_THRESH

        context_type = ctypes.c_uint64
        u32 = ctypes.c_uint32
        void = ctypes.c_void_p
        self.api = ctypes.CDLL(str(RUNTIME))
        self.api.rknn_init.argtypes = [ctypes.POINTER(context_type), ctypes.c_char_p, u32, u32, void]
        self.api.rknn_query.argtypes = [context_type, ctypes.c_int, void, u32]
        self.api.rknn_inputs_set.argtypes = [context_type, u32, ctypes.POINTER(RknnInput)]
        self.api.rknn_run.argtypes = [context_type, void]
        self.api.rknn_outputs_get.argtypes = [context_type, u32, ctypes.POINTER(RknnOutput), void]
        self.api.rknn_outputs_release.argtypes = [context_type, u32, ctypes.POINTER(RknnOutput)]
        self.api.rknn_destroy.argtypes = [context_type]
        self.context = context_type()

    @staticmethod
    def check(operation, *args):
        code = operation(*args)
        if code != 0:
            raise RuntimeError(f"{operation.__name__} failed with RKNN error {code}")

    def __enter__(self):
        api = self.api
        self.check(api.rknn_init, ctypes.byref(self.context), os.fsencode(MODEL), 0, 0, None)
        version = RknnSdkVersion()
        try:
            self.check(api.rknn_query, self.context, 5, ctypes.byref(version), ctypes.sizeof(version))
        except Exception:
            api.rknn_destroy(self.context)
            raise
        self.runtime_version = version.api.decode()
        self.driver_version = version.driver.decode()
        return self

    def __exit__(self, *exc):
        self.api.rknn_destroy(self.context)

    def infer(self, rgb):
        api = self.api
        context = self.context
        outputs = (RknnOutput * len(self.OUTPUT_SHAPES))()
        for index, output in enumerate(outputs):
            output.want_float = 1
            output.index = index

        tensor_uint8 = 3
        tensor_nhwc = 1
        input_frame = RknnInput(0, rgb.ctypes.data, rgb.nbytes, 0, tensor_uint8, tensor_nhwc)
        start = perf_counter()
        self.check(api.rknn_inputs_set, context, 1, ctypes.byref(input_frame))
        self.check(api.rknn_run, context, None)
        self.check(api.rknn_outputs_get, context, len(outputs), outputs, None)
        elapsed_ms = (perf_counter() - start) * 1000
        try:
            tensors = []
            for shape, output in zip(self.OUTPUT_SHAPES, outputs):
                count = int(self.np.prod(shape))
                if not output.buf or output.size != count * ctypes.sizeof(ctypes.c_float):
                    raise RuntimeError(f"Unexpected byte count in YOLOv8n output {output.index}")
                data = ctypes.cast(output.buf, ctypes.POINTER(ctypes.c_float))
                tensors.append(self.np.ctypeslib.as_array(data, shape=(count,)).copy().reshape(shape))
        finally:
            api.rknn_outputs_release(context, len(outputs), outputs)
        return tensors, elapsed_ms

    def detect(self, image):
        letterbox = self.letterbox(enable_letter_box=True)
        padded = letterbox.letter_box(image, new_shape=self.model.IMG_SIZE[::-1])
        rgb = self.cv2.cvtColor(padded, self.cv2.COLOR_BGR2RGB)
        outputs, inference_ms = self.infer(rgb)
        boxes, class_ids, scores = self.model.post_process(outputs)
        if boxes is None:
            return [], inference_ms

        boxes = letterbox.get_real_box(boxes)
        detections = []
        for index in scores.argsort()[::-1]:
            class_id = int(class_ids[index])
            detections.append({
                "class_id": class_id,
                "category": self.model.CLASSES[class_id].strip(),
                "confidence": round(float(scores[index]), 4),
                "bbox_xyxy": [round(float(value), 2) for value in boxes[index]],
            })
        return detections, inference_ms


def draw_detections(cv2, image, detections):
    font = cv2.FONT_HERSHEY_SIMPLEX
    for detection in detections:
        x1, y1, x2, y2 = map(int, detection["bbox_xyxy"])
        label = f"{detection['category']} {detection['confidence']:.2f}"
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 210, 0), 2)
        (label_width, label_height), _ = cv2.getTextSize(label, font, 0.55, 2)
        label_x = max(0, min(x1, image.shape[1] - label_width - 2))
        label_y = max(label_height + 2, y1 - 5)
        cv2.putText(image, label, (label_x, label_y), font, 0.55, (0, 210, 0), 2, cv2.LINE_AA)
