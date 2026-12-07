#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "$0")" && pwd)
zoo_revision=837db8e992815ff8647eadb709f07067f4bc3a71
zoo="$root/.rknn/$zoo_revision/rknn_model_zoo"
demo="$zoo/examples/yolov8"
models="$root/models"
onnx="$models/yolov8n.onnx"
rknn="$models/yolov8n-rk3588-int8.rknn"
toolkit_version=2.5.0
runtime="$root/.rknn/lib/librknnrt.so"

if [[ $(uname -m) != aarch64 ]]; then
    echo "Run this script on the 64-bit RK3588/RK3588S board." >&2
    exit 1
fi

mkdir -p -- "$root/.rknn" "$models"
# Serialize setup so a retry cannot race model conversion or venv installation.
exec 9>"$root/.rknn/setup.lock"
flock 9
work=$(mktemp -d "$root/.rknn/setup.XXXXXX")
trap 'rm -rf -- "$work"' EXIT

download() {
    curl --fail --location --silent --show-error --retry 3 \
        --connect-timeout 15 --max-time 300 --output "$2" "$1"
}

if [[ ! -d "$zoo" ]]; then
    echo "Downloading Rockchip's pinned Model Zoo example and calibration images..."
    archive="$work/model-zoo.tar.gz"
    download "https://codeload.github.com/airockchip/rknn_model_zoo/tar.gz/$zoo_revision" "$archive"
    mkdir -p "$work/rknn_model_zoo" "$(dirname "$zoo")"
    prefix="rknn_model_zoo-$zoo_revision"
    tar -xzf "$archive" -C "$work/rknn_model_zoo" --strip-components=1 \
        "$prefix/examples/yolov8" "$prefix/py_utils" \
        "$prefix/datasets/COCO/coco_subset_20.txt" "$prefix/datasets/COCO/subset"
    mv -- "$work/rknn_model_zoo" "$zoo"
fi

if [[ ! -s "$onnx" ]]; then
    echo "Downloading Rockchip's YOLOv8n ONNX model..."
    model_url=$(awk '/yolov8n\.onnx/ { print $NF; exit }' "$demo/model/download_model.sh")
    download "$model_url" "$work/yolov8n.onnx"
    mv -- "$work/yolov8n.onnx" "$onnx"
fi

if [[ ! -s "$runtime" ]]; then
    echo "Downloading the matching Rockchip ARM64 runtime..."
    sdk_blob=1893dd0025a39b4c466f1bdfe99d5ab88e33a5ce
    curl --fail --location --silent --show-error --retry 3 \
        --connect-timeout 15 --max-time 120 -H 'Accept: application/vnd.github.raw+json' \
        --output "$work/librknnrt.so" \
        "https://api.github.com/repos/airockchip/rknn-toolkit2/git/blobs/$sdk_blob"
    echo "4b6cc575bedf8952b13db4b1190fa3b3d2ac213f00be774ff6ccd19d651970c0  $work/librknnrt.so" |
        sha256sum --check --status
    mkdir -p -- "$(dirname "$runtime")"
    mv -- "$work/librknnrt.so" "$runtime"
fi

if [[ ! -x "$root/.venv/bin/pip" ]]; then
    python3 -m venv "$root/.venv"
fi
python="$root/.venv/bin/python"
echo "Installing RKNN-Toolkit2 $toolkit_version..."
"$python" -m pip --disable-pip-version-check install --only-binary=:all: \
    "rknn-toolkit2==$toolkit_version" \
    "numpy==1.26.4" "opencv-python==4.11.0.86" "psutil>=5.9"

echo "Converting YOLOv8n to RK3588 INT8..."
# Rockchip's converter resolves its calibration dataset relative to this directory.
(
    cd -- "$demo/python"
    "$python" convert.py "$onnx" rk3588 i8 "$work/yolov8n.rknn"
)
test -s "$work/yolov8n.rknn"
mv -- "$work/yolov8n.rknn" "$rknn"
ln -sfnT -- "$zoo" "$root/.rknn/model-zoo"
printf 'Model ready: %s\nTest: %s %s/test_yolov8n.py\n' "$rknn" "$python" "$root"
