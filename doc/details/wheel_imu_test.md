# WHEELTEC L150 轮式里程计与 IMU 运动测试复盘

适用于 SENSE 项目中的 WHEELTEC L150-C30D SE 底盘和香橙派 ROS 2 Humble 工作区。测试入口是 [wheel_imu_test.launch.py](../../ros2_ws/src/chassis_driver/launch/wheel_imu_test.launch.py)。

## 2. 实车转一圈，IMU 航向只显示约 90°

手动旋转车体 `360°` 时，RViz 的 IMU 航向累计只转约 `90°`。检查 WHEELTEC 资料目录中的 `6.STM32源码` 后发现，`2026.11.11` 标准库和 HAL 工程都给 **ICM45608** 陀螺仪配置了 **±2000°/s**。量程配置在 `icm45608_port.c`，`usartx.c` 直接把有符号 16 位陀螺仪原始计数写入反馈帧。旧 ROS 驱动采用的除数 `3755` 对应 ±500°/s，换算后的角速度只有正确值的约四分之一。

**处理方式。** ROS 驱动与独立串口监视脚本统一使用下面的换算。修改覆盖 X、Y、Z 三轴。

```text
angular_velocity_rad_s = raw_count * radians(2000.0) / 32768.0
```

同一组模拟串口帧在旧解码中约为 `90°`。修复后回放一次顺时针整圈，`/imu/data_raw` 的角速度积分为 `−360.02°`，EKF 累计航向为 `−360.06°`。实车复测时可手动转一整圈，观察完整转动过程，或者用时间戳积分 Z 轴角速度。RViz 最后一支箭头显示的是当前朝向，一整圈后会回到起始方向。 [ROS 协议解码](../../ros2_ws/src/chassis_driver/chassis_driver/protocol.py) · [串口监视脚本](../../stm32/serial_monitor.py)

## 3. 转弯后的直行轨迹明显分叉

偏差主要从圆弧段开始。转弯阶段积累的航向误差会延续到下一段直行，所以即使前进距离接近，两条线也会沿不同方向离开弯道。

固件每 `5 ms` 读取左右轮编码器增量，从瞬时轮速差和轮距得到轮式偏航角速度，却每 `50 ms` 只上报最近一次的结果。低速时，左右轮相差一个编码器计数就会让上报的角速度跳约 `0.167 rad/s`。历史实车日志出现的 `0.166`、`0.333`、`0.499 rad/s` 与这个步长相符。ROS 只能拿到这次采样结果，无法补回其余周期的编码器计数。

**处理方式。** STM32 固件无法改动时，在香橙派上用轮速积分前进位移，用同一串口帧内已校准的 IMU Z 轴角速度积分航向。默认启动参数为 `odom_yaw_source:=imu`。纯轮式积分继续单独发布，供诊断和对照。

| RViz 显示 | 话题 | 前进速度 | 航向与计算方式 |
| --- | --- | --- | --- |
| 橙线 | `/wheel/odom` | 轮速 | 默认用 IMU Z 轴角速度，驱动按反馈帧直接积分 |
| 蓝线 | `/chassis_test/imu_odom` | 轮速 | EKF 对轮速及 IMU Z 轴角速度做预测与更新 |
| 原始轮式参考，需手动添加 | `/wheel/odom_raw` | 轮速 | 用 STM32 上报的轮式角速度直接积分 |

修复后橙线和蓝线共用轮速与 IMU，因此两条线接近是预期结果。要量化**纯轮式航向误差**，比较原始轮式参考和蓝线。也可以加 `odom_yaw_source:=wheel`，让橙线显示纯轮式结果。 [底盘里程计实现](../../ros2_ws/src/chassis_driver/chassis_driver/serial_driver_node.py) · [SLAM 与运动测试共用的 EKF 配置](../../ros2_ws/src/chassis_driver/config/ekf.yaml) · [RViz 配置](../../ros2_ws/src/chassis_driver/rviz/wheel_imu_test.rviz)

同一组虚拟串口右转输入的验证结果如下。这些数值用于验证代码走向，实车误差以现场采集为准。

| 轨迹 | 累计转角 |
| --- | ---: |
| 纯轮式参考 | −43.80° |
| IMU 修正后的橙线 | −90.03° |
| 蓝色 EKF | −90.09° |