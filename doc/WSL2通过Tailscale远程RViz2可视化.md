# WSL2 通过 Tailscale 远程使用 RViz2

本文记录在计算板运行 SENSE ROS 2 SLAM 节点，并在本机 WSL2 中通过 Tailscale 使用 RViz2 查看地图、TF 和里程计的配置方法。

## 1. 网络结构与当前检查结果

数据链路如下：

```text
计算板：sense_slam + Cyclone DDS
          │ Tailscale 单播 DDS
          ▼
WSL2：Cyclone DDS + RViz2
```

ROS 2 的节点发现和话题数据都使用 DDS。能 ping 通只证明 IP 层可达，不代表 DDS 组播发现或 UDP 数据传输一定正常。Tailscale 环境下使用 Cyclone DDS 静态 peer，避免依赖跨网络组播。

本次 WSL 检查结果：

| 项目 | 结果 |
|---|---|
| WSL Tailscale 接口 | `eth3` |
| WSL Tailscale IPv4 | `100.118.142.21` |
| 计算板 Tailscale IPv4 | `100.84.21.48` |
| WSL 到计算板路由 | `dev eth3 src 100.118.142.21` |
| WSL ping 计算板 | 3/3 成功；前两次延迟较高，第三次约 8.8 ms |
| 计算板 ping WSL | 3/3 成功，平均约 5.0 ms |
| ROS 2 DDS 发现 | 尚未成功；WSL 看不到计算板节点 |
| 计算板本机相机话题 | 已发现；彩色、深度和 CameraInfo 约 16 Hz |
| SLAM 相机订阅 | 日志确认 QoS Reliability 不兼容；`qos=1` 仍未解决，参数值待核实 |

WSL 已有自己的 Tailscale 接口和地址，因此当前 Tailscale 通信不需要额外依赖 WSL 镜像网络。若 Windows/WSL 网络配置变化，应重新检查接口名、地址和双向连通性。

## 2. 确认双向网络可达

在 WSL 检查接口、路由和到计算板的连接：

```bash
ip -br addr
ip route get 100.84.21.48
ping 100.84.21.48
```

预期路由包含：

```text
100.84.21.48 dev eth3 src 100.118.142.21
```

在计算板检查接口并测试到 WSL 的反向连接：

```bash
ip -br addr
ping 100.118.142.21
```

计算板的 Tailscale 接口通常叫 `tailscale0`，但以 `ip -br addr` 的实际输出为准。本次计算板到 WSL `100.118.142.21` 的 ping 已成功（3/3）。

可选地在两端用 `tailscale ping <对端Tailscale-IP>` 查看 Tailscale 连接状态。若网络路径使用 DERP 中继，低频地图/TF 通常仍适合验证；相机原始图像会占用更多带宽。

## 3. 安装 ROS 2 依赖

项目 README 以 Ubuntu 22.04 / ROS 2 Humble 为例。计算板和 WSL 应使用兼容的 ROS 2 发行版，并在两端安装 Cyclone DDS RMW：

```bash
sudo apt update
sudo apt install -y ros-humble-rmw-cyclonedds-cpp
```

WSL 还需安装 RViz2：

```bash
sudo apt install -y ros-humble-rviz2
```

## 4. 配置 Cyclone DDS 静态 peer

下面分别在 WSL 和计算板的终端中创建配置文件。命令会覆盖对应位置已有的 `cyclonedds.xml`；如果已经有需要保留的同名文件，先备份。配置同时启用本机回环网卡 `lo` 和 Tailscale 网卡，并添加 `127.0.0.1` 本机 peer。这样在关闭组播发现后，同一台机器上的 ROS 2 进程仍可通过回环地址互相发现。

### 4.1 在 WSL 创建配置文件

在 WSL 终端复制执行：

```bash
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="lo"/>
        <NetworkInterface name="eth3"/>
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
        <Peer Address="100.84.21.48"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
```

确认文件已写入：

```bash
cat ~/cyclonedds.xml
```

### 4.2 在计算板创建配置文件

通过 SSH 或本地终端登录计算板，在计算板终端复制执行：

```bash
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="lo"/>
        <NetworkInterface name="tailscale0"/>
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
        <Peer Address="100.118.142.21"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
```

确认文件已写入：

```bash
cat ~/cyclonedds.xml
```

### 4.3 这两个地址分别是什么意思

`NetworkInterface` 填的是**本机参与 DDS 通信的网卡名**；`Peer Address` 填的是**DDS 要主动发现的地址**。配置中的 `lo` 和 `127.0.0.1` 用于本机进程互相发现；另一个网卡和地址用于跨 Tailscale 通信。所以：

- WSL 使用本机回环网卡 `lo` 和 Tailscale 网卡 `eth3`；对端计算板的 IP 是 `100.84.21.48`。
- 计算板使用本机回环网卡 `lo` 和 Tailscale 网卡 `tailscale0`；对端 WSL 的 IP 是 `100.118.142.21`。

这些名称和地址来自当前检查结果。若某台机器上 `ip -br addr` 显示的 Tailscale 网卡名不同，只替换该机器 XML 中对应的 Tailscale `NetworkInterface name`；若 Tailscale IP 发生变化，则把两端 XML 中的对端 `Peer Address` 更新为新的 IP。保留 `lo` 和 `127.0.0.1`，它们指向本机，不是对端。

## 5. 设置环境变量

在**每一个启动 ROS 2 程序的终端**中先加载 ROS 环境，再设置 DDS 和 ROS 变量。两端的 `ROS_DOMAIN_ID` 必须相同；下面使用 `30` 作为示例。修改环境变量或 XML 后，必须停止并重新启动已运行的 ROS 2 进程，已有进程不会自动读取新配置。

WSL：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/zyh/cyclonedds.xml
```

计算板：

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/ucas/cyclonedds.xml
```

计算板用户名为 `ucas`。若 `sense_slam` 已安装到其他工作区，请按设备上的实际路径调整工作区 `setup.bash` 路径。

## 6. 启动和验证

如果计算板上已有旧的 `sense_slam` 进程，先在运行它的终端按 `Ctrl+C` 停止。然后在计算板终端按第 5 节设置环境变量，并在**同一终端**启动 SLAM：

```bash
ros2 launch sense_slam sense_slam.launch.py
```

在计算板另开一个终端，加载相同环境后检查计算板本机节点及相机话题：

```bash
source /opt/ros/humble/setup.bash
source ~/project/SENSE/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/ucas/cyclonedds.xml

ros2 node list --no-daemon
ros2 topic list --no-daemon -t | grep -E 'camera|wheel|imu'
```

对相机话题逐个检查发布频率：

```bash
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/color/camera_info
```

然后在 WSL 的终端设置第 5 节中的环境变量，检查跨机发现：

```bash
ros2 node list --no-daemon
ros2 topic list --no-daemon -t
ros2 topic info -v /map
```

预期 WSL 能发现计算板节点及 `/map`、`/tf`、`/tf_static`、`/odometry/filtered` 等话题。只有在这些检查通过后，再在 WSL 启动 RViz2：

```bash
rviz2
```

在 RViz2 中：

1. 将 **Fixed Frame** 设为 `map`；地图尚未建立时可先尝试 `odom`。
2. 添加 **Map**，Topic 选择 `/map`。
3. 添加 **TF**。
4. 添加 **Odometry**，Topic 选择 `/odometry/filtered`。

建议先只显示地图、TF 和里程计。确认正常后再订阅 `/camera/color/image_raw`；原始相机图像会明显增加网络流量。

## 7. 故障排查

### `ros2 node list` 看不到计算板节点

依次检查：

- 计算板能否 `ping 100.118.142.21`。
- 两端 `ROS_DOMAIN_ID` 是否相同。
- 两端是否都设置 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。
- `CYCLONEDDS_URI` 指向的文件是否存在且可读。
- 两端 XML 是否同时包含本机 `lo` 接口和 `127.0.0.1` peer。
- WSL 是否绑定 `eth3`，计算板是否绑定实际 Tailscale 接口。
- XML 中的对端 peer 是否为对方 Tailscale IP。
- 修改环境变量或 XML 后，是否停止并重新启动了计算板 SLAM 进程。

如果 WSL 的 `ros2 topic list --no-daemon -t` 只显示 `/parameter_events`、`/rosout`，而 `ros2 node list --no-daemon` 没有计算板节点，说明 WSL 的 ROS 2 图中尚未发现计算板。此时先不要启动 RViz，继续排查 DDS 发现和 UDP 通信。

### 计算板看不到相机话题或 RTAB-Map 报无输入数据

先看计算板本机的 `ros2 node list --no-daemon` 和相机话题列表：

- 若计算板本机也看不到相机话题，检查 Astra 相机驱动节点是否启动、驱动日志和 USB 相机连接。
- 若能列出话题但 `ros2 topic hz` 没有频率，检查相机驱动是否实际发布图像。
- 若计算板本机能看到话题并且频率正常，但 WSL 看不到，则相机源基本可用，转而排查跨机 DDS 配置、防火墙和 Tailscale ACL。
- 若三路相机话题在计算板均有频率，但 `rgbd_odometry` / `rtabmap` 仍警告收不到同步数据，再检查消息时间戳、QoS 和同步队列。

计算板相机和 SLAM 节点在同一台设备时，先确认话题存在和有频率；不要仅凭 RTAB-Map 通用警告就先修改系统时钟。

### 话题有频率，但 SLAM 日志提示 QoS Reliability 不兼容

本次计算板日志确认：Astra 相机发布图像和 CameraInfo 时使用 `SensorDataQoS`（Best Effort），而 `rgbd_odometry` 和 RTAB-Map 原来以默认 Reliable QoS 订阅。DDS 会发现这些话题，但因 Reliability 不兼容而不传消息。日志特征包括：

```text
New publisher discovered on topic '/camera/color/image_raw', offering incompatible QoS.
Last incompatible policy: RELIABILITY_QOS_POLICY
```

目前 `sense_slam.launch.py` 为 `rgbd_odometry` 和 RTAB-Map 设置了：

```python
"qos": 1,
"qos_camera_info": 1,
```

计算板构建成功，日志确认两个节点读取到 `qos=1` 和 `qos_camera_info=1`，但仍然报 `RELIABILITY_QOS_POLICY` 不兼容。因此，不能把 `1` 当作该设备当前 `rtabmap_ros` 版本的 Sensor Data QoS 值；需要先用下面命令查看实际发布端/订阅端 QoS，并查询参数说明，再确定正确的枚举值：

```bash
ros2 topic info -v /camera/color/image_raw
ros2 topic info -v /camera/depth/image_raw
ros2 topic info -v /camera/color/camera_info
ros2 param describe /rgbd_odometry qos
ros2 param describe /rgbd_odometry qos_camera_info
ros2 param describe /rtabmap qos
ros2 param describe /rtabmap qos_camera_info
```

后续一次 `ros2 topic info --no-daemon -v` 检查已确认：Astra 发布端 Reliability 为 `BEST_EFFORT`、History Depth 为 5；`rgbd_odometry` 订阅端仍为 `RELIABLE`、History Depth 为 10。四条 `ros2 param describe` 命令均返回 `Node not found`，所以安装版本的数值映射仍未确认。以 `topic info -v` 显示的实际端点 QoS 为准；在订阅端显示 Best Effort 之前，不能认为输入链路已修复。

启动文件也已将旧的 `queue_size` 改成 `sync_queue_size`。只有当日志不再报告 Reliability 不兼容后，才继续确认里程计输出：

```bash
ros2 topic hz /visual/odom
```

本次日志还出现 Astra 丢弃 RGB/Depth 接收时间差超过 60 ms 的帧（偶发约 61–62 ms，启动时曾有约 1.15 s）。相机话题本身约 16 Hz。QoS 不兼容是目前明确阻止图像进入订阅端的问题；修正 QoS 后若仍频繁丢帧，再评估是否调整 `astra_camera.yaml` 中的 `sync_tolerance_ms`。

### DDS 静态 peer 向 WSL 的 UDP 写入失败

启用自定义 `CYCLONEDDS_URI` 时，计算板日志曾出现向 `100.118.142.21:14910` 等端口写 UDP 失败。为单独排查计算板本机 SLAM，可先停止 SLAM，在计算板启动终端执行 `unset CYCLONEDDS_URI` 后重新启动，并在检查终端也使用相同设置。确认计算板本机相机输入、RGB-D 里程计和 RTAB-Map 正常后，再恢复 Tailscale peer 配置排查远程发现；不要把这类 UDP 写入错误与相机 QoS 不兼容混为一个问题。

### 能发现节点/话题，但收不到数据

检查 Windows、WSL、计算板的防火墙和 Tailscale ACL 是否允许两端之间的 DDS UDP 流量。ICMP ping 成功不代表 DDS 所需 UDP 流量也被允许。

### RViz2 报 Fixed Frame 错误

检查 `/tf` 和 `/tf_static` 是否可见；将 Fixed Frame 从 `map` 暂时改为 `odom`，以区分地图 TF 尚未产生和链路故障。

### 地图正常但图像卡顿

这通常是带宽问题。先关闭相机图像显示，只保留 `/map`、TF 和 `/odometry/filtered`。确认 Tailscale 是否经 DERP 中继，再决定是否需要降低相机发布帧率或使用压缩图像传输。

## 参考

- [Eclipse Cyclone DDS：网络接口配置](https://cyclonedds.io/docs/cyclonedds/latest/config/network_interfaces.html)
- [Eclipse Cyclone DDS：发现配置与 peers](https://cyclonedds.io/docs/cyclonedds/latest/config/discovery-config.html)
- [ROS 2 `rmw_cyclonedds`](https://github.com/ros2/rmw_cyclonedds)
- [Microsoft Learn：WSL 网络配置](https://learn.microsoft.com/en-us/windows/wsl/networking)
