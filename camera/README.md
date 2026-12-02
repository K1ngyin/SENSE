# SENSE

## Astra Pro Plus RGB-D 配对采集

此项目通过 V4L2 直接采集 RGB，通过 Orbbec OpenNI SDK 采集 Astra Pro Plus 深度。OpenNI SDK 官方设备列表包含 Astra Pro Plus，并提供 Linux ARM64 支持；本相机不使用 `pyorbbecsdk`。

### 一键安装环境和 SDK

在连接相机的 Ubuntu/Linux ARM64 计算板上，从项目根目录运行：

```bash
bash camera/install_astra_openni.sh
```

脚本会下载 Orbbec OpenNI 发布包及其中的 ARM64 SDK 包，安装系统依赖和 SDK，创建 `.venv` 并安装 `requirements.txt`，最后编译深度采集辅助程序到 `~/.local/bin/openni_depth_capture`。脚本需要网络连接和 sudo 权限，请以普通用户运行，不要在整个命令前加 `sudo`。SDK 官方安装说明见 [OpenNI Linux 安装文档](https://github.com/orbbec/OpenNI_SDK/blob/main/Doc/English/0100_Installation.md)。

### 同时采集并配对 RGB 和深度帧

如果安装脚本提示当前用户刚加入 `video` 组，先注销并重新登录。然后在项目根目录运行：

```bash
source .venv/bin/activate
python camera/capture_one_frame.py
```

RGB（V4L2）和深度（OpenNI）由两个独立采集进程同时持续读取；主进程收帧并配对。默认保存一对；--count 可指定采集多对。程序使用同一台主机的单调时钟接收时间，为每张深度图寻找最近的一张 RGB 图；每帧最多配对一次，超过 --max-skew-ms 的组合会被丢弃，默认限值为 20 ms。采集过程中不运行 SLAM；配好的图像先写入会话目录，之后可再慢速处理。

例如采集 300 对：

    python camera/capture_one_frame.py --count 300 --max-skew-ms 20

每次运行会在 camera/test_img/session_时间戳/ 下新建目录，保存 frame_000001_rgb.png、frame_000001_depth.png 等图像，以及记录每对文件名、RGB/深度接收时间、OpenNI 设备时间戳、时差、深度单位和配准状态的 pairs.csv。也可用 --output-dir 指定一个尚不存在的目录。深度图是 16 位 PNG，单位记在清单中。

配对依据是同一主机的帧接收时间，不是相机曝光时间；OpenNI 设备时间戳也记录在清单中，但不与 RGB 接收时间混用。若 20 ms 内没有匹配帧，程序报错，不会放宽阈值凑对。先检查采集时差和驱动延迟，再决定是否调整限值。深度注册负责空间对齐，不能替代时间配对。

代码更新后，需要重新编译深度流辅助程序。可重新运行安装脚本：

    bash camera/install_astra_openni.sh

默认 --rgb-device auto 会扫描 /dev/videoN 并检查 RGB 帧尺寸；也可设置 --rgb-device、--width、--height、--timeout 和 --output-dir。

如果自动识别不到 RGB 流，先查看 V4L2 设备及支持的格式：

```bash
v4l2-ctl --list-devices
for device in /dev/video[0-9]*; do
  v4l2-ctl --list-formats-ext -d "$device"
done
```

如果视频设备访问权限不足，将当前用户加入 `video` 组并重新登录：

```bash
sudo usermod -aG video "$USER"
```

完成后退出虚拟环境：

```bash
deactivate
```
