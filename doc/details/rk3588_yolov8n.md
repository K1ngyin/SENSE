# RK3588S 上的 YOLOv8n 目标检测

SENSE 在香橙派 5 Pro 的 RK3588S NPU 上运行 YOLOv8n INT8。当前用 Astra Pro Plus 的彩色图做二维目标检测，支持单帧采集、VNC 桌面实时显示和运行指标采样。本页记录实际实现和板端测试。运行命令集中在 [部署目录 README](../../yolo_rk3588/README.md)。

## 模型与板端环境

| 项目 | 当前配置 |
| --- | --- |
| 实测环境 | 香橙派 5 Pro 16 GB，Ubuntu 22.04.5 ARM64，Python 3.10.12 |
| 模型 | Rockchip Model Zoo 的 YOLOv8n ONNX，模型输入 640×640，COCO 80 类 |
| 转换 | RKNN-Toolkit2 2.5.0，目标 `rk3588`，INT8，使用 Model Zoo 的 COCO 20 图子集校准 |
| 推理 | Rockchip ARM64 C Runtime 2.5.0，通过 Python `ctypes` 调用，实测 RKNPU 驱动 0.9.6 |
| 模型文件 | `models/yolov8n.onnx` 约 13 MiB，`models/yolov8n-rk3588-int8.rknn` 约 4.2 MiB |

[部署脚本](../../yolo_rk3588/setup_rk3588.sh) 在板上建立独立的 `.venv`，下载固定版本的 Model Zoo、ONNX 和匹配的 `librknnrt.so`，然后转换模型。运行库保存在部署目录的 `.rknn/lib/`，推理代码按其绝对路径加载。这样可以在当前板上使用官方 C API，无需把库安装到系统目录。模型导出成功后，脚本才用新文件替换 `models/` 中原有的 RKNN 模型。 [固定版本的 YOLOv8 示例](https://github.com/airockchip/rknn_model_zoo/tree/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolov8) · [RKNN-Toolkit2 2.5.0](https://github.com/airockchip/rknn-toolkit2/tree/v2.5.0)

## 转换工作流与量化验证

### 从权重到板端模型

1. **选定 ONNX 格式。** 新模型先找 Rockchip Model Zoo 的同任务示例，配套查看模型、转换脚本和后处理。自行训练的 YOLOv8 权重可以用 Rockchip 的优化导出器生成 ONNX，先固定批大小为 1，并确认输入尺寸和类别文件。常见 Ultralytics 原生 ONNX 与本项目采用的九输出版本有不同的输出布局，接入时要用各自的解码和 NMS。 [Rockchip 优化导出说明](https://github.com/airockchip/ultralytics_yolov8/blob/main/RKOPT_README.md) · [Model Zoo 的 YOLOv8 输出说明](https://github.com/airockchip/rknn_model_zoo/blob/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolov8/README.md)
2. **转换。** 当前脚本依次执行 `rknn.config()`、`load_onnx()`、`build()` 和 `export_rknn()`，目标填写 `rk3588`。当前模型配置 RGB 三通道均值为 0、缩放分母为 255，板端传入范围为 0–255 的 `uint8 NHWC`，由 Runtime 按模型配置处理。独立用 ONNX Runtime 做参考推理时，要按 ONNX 的输入类型、布局及归一化方式准备同一帧。
3. **校准并验收。** `i8` 使用代表性图片估计量化范围。官方 20 图子集用于跑通部署，后续可为 SENSE 单独准备覆盖室内光照、目标距离和遮挡程度的 Astra 图像。校准图与带标注的验证图分开，每个版本用同一份验证集比较类别、框位置、召回率和误检。
4. **打包并上板。** 对应保存 `.rknn`、类别表、预处理参数和后处理实现，同时记录 ONNX/RKNN 的 SHA-256、Toolkit2 和 Runtime 版本、驱动版本、量化选项及校准清单。板端先用固定图片检查结果，再接实时流测帧率、耗时分位数和温度，最后与 RTAB-Map 并行运行，验证 SLAM 输入是否积压。

已经运行过部署脚本时，可以用相同的 Model Zoo 转换器输出两份对照模型。转换器以当前工作目录解析默认校准清单，以下命令在示例的 `python/` 下运行，产物写到独立的对照目录。

```bash
cd /home/ucas/project/SENSE/yolo_rk3588
deploy_dir="$PWD"
mkdir -p "$deploy_dir/.rknn/compare"
cd "$deploy_dir/.rknn/model-zoo/examples/yolov8/python"
"$deploy_dir/.venv/bin/python" convert.py "$deploy_dir/models/yolov8n.onnx" rk3588 fp "$deploy_dir/.rknn/compare/yolov8n-rk3588-fp.rknn"
"$deploy_dir/.venv/bin/python" convert.py "$deploy_dir/models/yolov8n.onnx" rk3588 i8 "$deploy_dir/.rknn/compare/yolov8n-rk3588-int8.rknn"
```

`fp` 表示跳过 INT8 量化构建，可用于分辨量化造成的差异和导出或后处理本身的问题。正式单帧和实时入口固定加载 `models/yolov8n-rk3588-int8.rknn`，测试对照模型时可以在独立的 Python 进程中为 `yolov8n_rknn.MODEL` 指定另一个文件再创建 `Yolov8n` 实例。

### 实测 INT8 与不量化版本

同一个 YOLOv8n ONNX、同一张 640×480 Astra 实拍图、同一套预处理和解码。每个模型预热一次，连续测量 10 次 RKNN 调用并取中位数。

| 构建方式 | RKNN 文件大小 | 调用耗时中位数 | 该图的水瓶分数 | 超过 0.25 阈值的候选 |
| --- | ---: | ---: | ---: | --- |
| `i8` | 4.15 MiB | 15.24 ms | 0.873 | 水瓶、person、bed |
| `fp` | 7.31 MiB | 39.22 ms | 0.860 | 水瓶 |

这张图上，INT8 的水瓶框与 `fp` 框的位置接近，同时多报了两个低分候选。单图比较可复核转换和解码，模型精度仍需在标注验证集上评估。

### 换模型时的接入边界

| 候选模型 | 在 SENSE 中的用途 | 需要核对的接口 |
| --- | --- | --- |
| YOLOv8s / 室内类别微调的 YOLOv8n | 保留二维检测流程，对比桌椅、门、柜子等目标的识别表现 | 若训练类别数发生变化，必须同步类别表和输出形状。当前代码将分类通道固定为 80。 [YOLOv8 示例](https://github.com/airockchip/rknn_model_zoo/tree/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolov8) |
| YOLO11n | 比较同尺寸二维检测模型在板端的时延和识别效果 | 以该模型示例的输入配置和输出定义为准，用实拍图对齐解码。 [YOLO11 示例](https://github.com/airockchip/rknn_model_zoo/tree/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolo11) |
| YOLOv8n-seg | 用实例掩码从配准深度图选取前景像素，减少框内背景深度混入 | 增加掩码系数与原型掩码解码，再把掩码折回原 RGB 分辨率。 [YOLOv8 实例分割示例](https://github.com/airockchip/rknn_model_zoo/tree/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolov8_seg) |

换模型、输入尺寸、布局或类别数时，可用 C API 的 `rknn_query` 查询模型的输入输出数量、形状、数据类型和量化属性，再与预处理和解码代码逐项对应。当前封装校验输出字节数，并复用单个 Runtime 上下文。需要试验核分配时，可以通过 `rknn_set_core_mask` 对照不同配置，记录实际时延、各 NPU 核利用率与 SLAM 并发时的表现。 [RKNN Runtime C API](https://github.com/airockchip/rknn-toolkit2/blob/v2.5.0/rknpu2/runtime/Linux/librknn_api/include/rknn_api.h)

### 部署排查

| 现象 | 检查 |
| --- | --- |
| `load_onnx` 或 `build` 失败 | 查看首个出错节点和输入形状，核对导出器、opset、动态维度与算子支持。INT8 构建还要检查校准清单里的图片路径。 |
| 板端初始化失败 | 核对 `rk3588` 目标、ARM64 Runtime、驱动版本和 NPU 设备访问权限。可用 `ldd .rknn/lib/librknnrt.so` 检查运行库依赖。 |
| 能推理但类别、分数或框异常 | 先用固定图对齐 ONNX 与 `fp` 的输出，检查 RGB/BGR、输入布局、归一化、输出顺序、分类通道和缩放补边。然后对照 INT8 结果找量化差异。 |
| NPU 调用快而窗口帧率低 | 分开记录采集、预处理、RKNN、CPU 后处理和显示耗时，比较窗口的 Camera FPS 与 Detection FPS。实时评估保留队列替换帧数及温度记录。 |

## 从相机到检测框

1. **采集。** 单帧和实时入口都复用 `camera/capture_one_frame.py` 的 V4L2 设备选择和 MJPG 配置。默认自动查找相机，实测打开 `/dev/video0`，输出 **640×480**。两种模式都先跳过 10 帧供相机曝光稳定。 [相机采集实现](../../camera/capture_one_frame.py)
2. **预处理。** 将原始 BGR 图按比例缩放并补边到 **640×640**，转成 RGB，按 `uint8 NHWC` 输入 Runtime。
3. **推理和解码。** NPU 返回 80×80、40×40 和 20×20 三个尺度的输出，每个尺度包含框回归分布、分类分数和分数总和辅助张量，共九个张量。沿用 Rockchip 示例的 DFL 解码和按类别 NMS，默认分数阈值为 **0.25**，NMS IoU 阈值为 **0.45**。
4. **恢复坐标。** 去除补边并按缩放比例折回原图，输出 `bbox_xyxy = [x1, y1, x2, y2]`。检测框坐标以原始 RGB 图的左上角为原点，单位为像素。 [共用推理及绘制模块](../../yolo_rk3588/yolov8n_rknn.py)

| 入口 | 行为 |
| --- | --- |
| [单帧检测](../../yolo_rk3588/test_yolov8n.py) | 默认从相机拍一张，也可以显式传入本地图片。相机模式在 `results/` 保存原图 PNG、标注 JPG 和检测 JSON。JSON 含图像尺寸、相机设备、采集时间、类别、分数、框坐标及 Runtime 信息。 |
| [实时检测](../../yolo_rk3588/live_yolov8n.py) | 采集线程持续更新最新帧，推理循环复用同一个 RKNN 上下文。推理来不及时，中间帧由更新的画面替换，避免积压。窗口按 `Q` 或 `Esc` 退出；`--duration` 可限定测试时长，`--headless` 可只输出终端指标。 |

单帧 JSON 的 `captured_at` 取自读帧完成后的主机时间。后续与 ROS 2 深度帧和 TF 对齐时，应沿用 ROS 图像消息的观测时间戳。

## 实时窗口监控

| 指标 | 读取方式和含义 |
| --- | --- |
| Camera FPS / Detection FPS | 约每秒更新一次，分别统计采集线程取得的帧数和检测循环处理的帧数。 |
| RKNN 耗时 / Dropped | RKNN 耗时包含提交输入、执行推理和取回输出。Dropped 累计统计采集线程里被新帧替换且未进入检测的帧。 |
| CPU / RAM / RSS | `psutil` 读取整机 CPU 和 RAM 使用率，以及检测进程 CPU 和常驻内存。进程 CPU 以一个逻辑核为 100%。 |
| 温度 / GPU / DDR / 风扇 | 从 `/sys/class/thermal`、`/sys/class/devfreq` 和 `/sys/class/hwmon` 读取温区、负载、时钟及风扇 PWM。 |
| NPU 利用率 / 电压 / 供电状态 | `--sudo-metrics` 启动时在终端授权，只对 `/sys/kernel/debug/rknpu/` 下相关文件执行限时的只读采样。普通权限下读不到的项显示 `n/a`。NPU 时钟来自 devfreq。 |

NPU 的 `State` 表示驱动报告的供电状态。当前板端接口提供电压和 PWM，整板功耗、电流及风扇转速缺少实测读数。

## 板端结果

2026-12-07 在同一块香橙派上使用 Astra 实拍并在 VNC 桌面运行。实时测试使用 640×480 RGB，样本来自短时运行，当时 RTAB-Map 与检测没有并行运行。

| 测试 | 结果 |
| --- | --- |
| 单帧实拍 | 一次 RKNN 调用耗时 25.31 ms，水瓶置信度 0.873。另有低置信度候选，说明单帧结果需要经过多帧确认才能用于入图。 |
| 普通权限实时检测 | 12.04 秒处理 201 帧，平均 16.69 FPS，采集队列替换帧数为 0。 |
| 启用 `--sudo-metrics` | 8.04 秒处理 134 帧，平均 16.66 FPS，采集队列替换帧数为 0，稳定后 RKNN 约 15.4–15.5 ms/帧。 |
| 启用监控后的资源占用 | 整机 CPU 约 11–17%，检测进程常驻内存约 271–272 MiB，NPU 温度约 44–45°C。稳定时 NPU Core 0 约 21–22%，Core 1/2 为 0%，NPU 时钟 1000 MHz，电压约 0.787 V。 |

本机记录位于部署目录的 `results/live_vnc_benchmark.log`、`results/live_sudo_metrics.log` 和 `results/camera_*.detections.json`。实时帧率是相机与检测循环的实测吞吐，15 ms 左右的 RKNN 时间只对应 Runtime 调用。要评估语义建图时的吞吐，需要与 SLAM 同时运行再测。

## 与语义地图的接口

本阶段输出类别、置信度和原始 RGB 像素框。接入 ROS 2 时，可沿用 [Astra 驱动](../../ros2_ws/src/astra_camera_driver/README.md) 的彩色图、配准深度和 `CameraInfo`，按图像时间戳用 TF 将反投影得到的三维点变换到 `map`。多帧关联、物体 ID、区域及地图版本归入后续的语义地图层。 [SENSE 总体方案](../plan.md)
