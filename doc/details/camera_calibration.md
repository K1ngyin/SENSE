# 从相机驱动读取标定参数

本文对应 `camera/read_camera_calibration.cpp`，通过 Orbbec OpenNI 2 扩展读取 Astra Pro Plus 的标定参数。程序不采集图像，也不重新标定；对 SDK 驱动二进制的检查表明，驱动从设备 Flash 读取参数；具体芯片及生产写入流程仍需厂商资料确认。

## 读取流程

1. 调用 `openni::OpenNI::initialize()` 初始化 SDK。
2. 调用 `device.open(openni::ANY_DEVICE)` 打开一个设备。多台设备时应枚举并按 URI 指定目标。
3. 读取 Orbbec 扩展属性：

```cpp
OBCameraParams params = {};
int size = static_cast<int>(sizeof(params));
openni::Status status = device.getProperty(
    openni::OBEXTENSION_ID_CAM_PARAMS,
    reinterpret_cast<std::uint8_t*>(&params), &size);
```

SDK 的 `OniProperties.h` 将 `OBEXTENSION_ID_CAM_PARAMS` 定义为 14；`OniCTypes.h` 定义了 `OBCameraParams`。接口通过 OpenNI/Orbbec 驱动读取整个结构体：`size` 输入缓冲区容量，返回实际字节数。程序检查状态以及返回长度不小于结构体大小；项目已有输出为 120 字节。使用匹配驱动的 SDK 头文件和库，此属性是 Orbbec 扩展，并非所有 OpenNI 设备都支持。

4. 从结构体提取参数，通过 `getDeviceInfo()` 记录设备名称、厂商、URI 和 USB VID/PID，写入文件，关闭设备并调用 `OpenNI::shutdown()`。失败时程序返回非零状态，并使用 `getExtendedError()` 提示 OpenNI 错误。

## 参数含义

| SDK 字段 | 输出字段 | 含义 |
| --- | --- | --- |
| `l_intr_p[4]` | `depth_ir_intrinsics_l` | 左相机内参 `[fx, fy, cx, cy]`，项目按深度/IR 使用 |
| `r_intr_p[4]` | `rgb_intrinsics_r` | 右相机内参 `[fx, fy, cx, cy]`，项目按 RGB 使用 |
| `l_k[5]`、`r_k[5]` | `depth_ir_distortion_l`、`rgb_distortion_r` | 畸变系数 `[k1, k2, p1, p2, k3]` |
| `r2l_r[9]` | `r2l_R_row_major` | 右到左的旋转矩阵，按行排列 |
| `r2l_t[3]` | `r2l_t_sdk_units` | 右到左的平移，项目代码按毫米解释 |

内参矩阵为 `K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`，焦距和主点使用像素坐标。左右与深度/IR、RGB 的对应关系是本项目对该机型的约定，换型号时需核实。程序不记录标定对应的分辨率、裁剪、镜像和对齐状态；使用前应确认图像模式与标定匹配，缩放或裁剪后需相应调整内参。

## 相机内参理论

### 针孔成像与内参矩阵

针孔模型用相机坐标系中的三维点 `P = (X, Y, Z)` 描述投影。假设 `Z > 0`，归一化平面坐标为 `x = X/Z`、`y = Y/Z`。忽略畸变时，像素坐标满足：

```text
u = fx * X / Z + cx
v = fy * Y / Z + cy

s [u, v, 1]^T = K [X, Y, Z]^T
K = [ fx   0  cx ]
    [  0  fy  cy ]
    [  0   0   1 ]
```

其中 `fx`、`fy` 是以像素为单位的横向和纵向焦距，`cx`、`cy` 是主点的像素坐标；`s` 为齐次比例因子。项目的 `[fx, fy, cx, cy]` 假设像素轴无斜切，且像素坐标轴方向与使用的相机模型一致。内参描述三维方向如何投影到该相机的图像平面；两个相机之间的位置和朝向由外参描述。

### 镜头畸变

实际镜头会偏离理想针孔模型。本 SDK 输出的五项系数采用 `[k1, k2, p1, p2, k3]` 顺序。常见的五系数径向与切向畸变模型以归一化坐标 `x, y` 和 `r² = x² + y²` 表示：

```text
L  = 1 + k1*r² + k2*r⁴ + k3*r⁶
xd = x*L + 2*p1*x*y + p2*(r² + 2*x²)
yd = y*L + p1*(r² + 2*y²) + 2*p2*x*y
u  = fx*xd + cx
v  = fy*yd + cy
```

`k1`、`k2`、`k3` 控制径向畸变，`p1`、`p2` 控制切向畸变。公式是正向投影：理想归一化坐标到畸变图像坐标；从畸变像素反求理想坐标通常需使用去畸变函数迭代求解。SDK 字段顺序与这一常用模型一致，但具体设备的畸变模型及图像是否已经校正，使用前仍应结合 SDK 文档和实际图像验证，避免重复去畸变。

### 分辨率、裁剪与图像坐标

内参依赖图像坐标系。若将原图沿横纵方向分别缩放 `sx`、`sy`，随后从缩放后的图像左上角裁掉 `dx`、`dy` 像素，在直接按坐标缩放的约定下：

```text
fx_new = sx * fx       fy_new = sy * fy
cx_new = sx * cx - dx  cy_new = sy * cy - dy
```

实际缩放库的像素中心约定可能引入半像素偏移，需按所用接口验证。纯粹的缩放和裁剪不改变上述归一化畸变系数，但镜像、旋转、硬件裁剪或不同传感器模式还会改变坐标约定或成像过程，不应机械套用。标定值应与原始图像分辨率及处理链对应；已去畸变或已对齐的图像应使用处理后图像对应的内参与坐标系。

### 深度图反投影与 RGB 对齐

假设深度值 `Z` 表示深度相机光轴方向距离，且像素 `(u, v)` 已去畸变，深度相机坐标中的点为：

```text
X = (u - cx_depth) * Z / fx_depth
Y = (v - cy_depth) * Z / fy_depth
P_depth = [X, Y, Z]^T
```

若深度值表示沿视线的距离而非光轴深度，需要先转换，不能直接代入。使用 `P_rgb = R_depth_to_rgb * P_depth + t_depth_to_rgb` 变换到 RGB 坐标系，再按 RGB 内参及适当的畸变模型投影，可得到 RGB 图上的对应位置。平移和深度须采用相同的长度单位；遮挡、视场差异和离散像素会使部分点没有有效对应。已经配准到 RGB 的深度图应按其实际输出坐标系和内参处理，不应再次套用原始深度到 RGB 变换。

## 深度到 RGB 的外参

原始变换按 `p_left = R_r2l * p_right + t_r2l` 解释。假设左侧为深度/IR、右侧为 RGB，程序求逆得到：

```text
R_depth_to_rgb = transpose(R_r2l)
t_depth_to_rgb = -R_depth_to_rgb * t_r2l
p_rgb = R_depth_to_rgb * p_depth + t_depth_to_rgb
```

结果写入 `depth_to_rgb_R_row_major` 和 `depth_to_rgb_t_sdk_units`。项目按毫米处理平移，点坐标应使用相同单位；需要米时将平移除以 1000。实际应用应验证相机对应关系及投影效果。

## 编译和运行

在连接相机、已准备项目 OpenNI SDK 的 Linux ARM64 主机上，从项目根目录执行：

```bash
bash camera/read_camera_calibration.sh /tmp/camera_calibration.txt
cat /tmp/camera_calibration.txt
```

脚本使用 `g++` 编译 C++11 程序，链接 `libOpenNI2.so`，设置运行时库路径及 `OPENNI2_REDIST`。默认 SDK 位于 `camera/.sdk_cache/arm64_sdk/` 下脚本指定的目录，可用 `OPENNI2_SDK_DIR` 指定其他 SDK 根目录。省略输出参数时脚本会覆盖 `camera/camera_calibration.txt`；直接运行二进制时，默认路径相对于当前工作目录。输出目录须已存在且可写。

项目已有 `camera/camera_calibration.txt` 是一次设备读取结果，其中深度/IR 内参为 `[577.483825684, 577.483825684, 319.892303467, 230.340896606]`，RGB 内参为 `[544.159606934, 544.159606934, 319.315093994, 231.345520020]`。这些值仅用于说明格式，应以目标设备实际读取值为准。

初始化或打开失败时，检查 SDK 和驱动库路径、设备连接和访问权限；属性读取失败时，检查设备和驱动是否支持该扩展，并查看 OpenNI 扩展错误。已有文本不能证明本次设备读取成功。

## SDK 驱动中参数的来源

检查的文件为 `camera/.sdk_cache/arm64_sdk/OpenNI_2.3.0.86_202210111155_4c8f5aa4_beta6_a311d/sdk/libs/OpenNI2/Drivers/liborbbec.so`，该 AArch64 二进制保留了符号。通过 `nm -C` 和 `objdump -d -C` 检查可见：

- `XnOniDevice::OBExtension_GetProperty` 将属性编号 14 分派到读取分支；普通分支调用 `XnOniDevice::ReadFlash`，地址参数为 `0x70000`。另有设备类型分支，需要按具体机型确认。
- `XnSensor::GetCameraParam(OBCameraParams&)` 在未缓存时同样读取 Flash，成功后缓存 120 字节；后续可从内存缓存复制。某种设备类型还使用 I2C Flash 读取路径。
- 驱动包含 `get dual camera param failed`、`Read flash failed` 等日志；`orbbec.ini` 是驱动配置，未发现本次输出的完整标定数组。

因此，驱动负责读取并可能缓存标定值，证据支持参数来自设备侧 Flash，而不是项目把这组数值硬编码到 SDK 配置。以上为对该 SDK 二进制的静态分析；没有动态跟踪本机当前设备实际执行的具体分支，也不能单凭这些证据断定 Flash 芯片位置、出厂写入过程或所有机型的行为。地址是驱动内部协议参数，不应作为用户修改 Flash 的依据。
