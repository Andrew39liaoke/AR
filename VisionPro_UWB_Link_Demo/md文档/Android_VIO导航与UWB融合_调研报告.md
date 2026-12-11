# Android 手机 VIO 室内导航与 UWB 融合调研

调研日期：2026-11-11。面向现有 VisionArrowDemo 的单楼层箭头导航，以及后续可修改的视觉、IMU、UWB 紧耦合研究。

本文核查了官方 API、作者仓库及论文。文中“可用起点”表示已有公开实现或接口依据，本轮没有编译 Android 工程、安装 APK 或测试手机定位精度。

## 1. 结论与推荐选择

**Android 可以实现基于 VIO 的室内导航，也有适合继续加入 UWB 的开放代码起点。对于本项目，建议以 OpenVINS Mobile 为手机端 VIO 基线，以 UVIO 为 UWB 紧耦合复现基线。**

这次调研发现了两个会影响选型的重要事实：

1. **已有手机端 OpenVINS 示例。** `goldbattle/open_vins_mobile` 通过 Camera2、JNI、NDK 在 Android 本机运行 C++ 估计器，并提供数据录制和标定流程。可以从该工程验证手机端能力。[作者 README](https://github.com/goldbattle/open_vins_mobile/blob/restructure/ReadMe.md)
2. **现有串口 Tag 有机会直接连接 Android。** 支持 USB Host 的手机可以尝试 OTG 接入 USB 串口，从而省去独立电脑／树莓派和 Wi-Fi 网关。是否适用于当前板卡，仍须检查串口桥、供电和权限，并完成真机测试。[Android USB Host](https://developer.android.com/develop/connectivity/usb/host)、[串口驱动作者仓库](https://github.com/mik3y/usb-serial-for-android)

建议的研究顺序是：

```text
Android 能力检查与原始数据录制
        ↓
手机相机–IMU 标定，跑通 OpenVINS Mobile
        ↓
单楼层地图配准、路线点与箭头导航
        ↓
PC 复现 UVIO，验证真实 UWB 数据及紧耦合效果
        ↓
移植 UWB 更新模块到手机，验证实时性能与导航收益
```

如果近期只需要完成手机导航演示，ARCore 更便于起步；如果主要目标是修改融合算法、研究 UWB 对 VIO 的约束，应优先投入开放 VIO。下面的路线选择是针对当前研究目标的工程判断。

## 2. 三条开发路线

| 路线 | 手机端输入及计算 | 适合完成什么 | 本项目中的边界 |
|---|---|---|---|
| ARCore 导航 | SDK 输出位姿、跟踪状态和锚点，App 实现导航 | 较快完成路线箭头、转弯与到达演示 | 用 ARCore 位姿再与 UWB 融合，属于输出位姿层面的融合，不能据此声称改写其内部 VIO |
| OpenVINS Mobile | 手机图像和原始 IMU 进入本机 C++ 估计器 | 可修改的手机 VIO、数据采集、算法基线 | 仍需标定、导航模块及真机稳定性验证，当前示例不自带 UWB |
| UVIO 复现与移植 | 视觉、IMU、UWB 测距进入同一估计框架 | 研究紧耦合、测距偏差和基站初始化 | 作者代码主要面向研究平台，先 PC/ROS 复现，再处理 Android 接口和构建依赖 |

接口与实现依据：[ARCore Camera](https://developers.google.com/ar/reference/java/com/google/ar/core/Camera)、[OpenVINS Mobile](https://github.com/goldbattle/open_vins_mobile)、[UVIO 作者代码](https://github.com/aau-cns/uvio)、[UVIO 论文](https://doi.org/10.1109/IROS55552.2023.10342012)。

## 3. 最值得复现的代码

### 3.1 手机端首选：OpenVINS Mobile

仓库：<https://github.com/goldbattle/open_vins_mobile>，本次核查的默认分支为 `restructure`。

其链路为 Camera2 图像进入 JNI，由原生层传给 `VioManager`，手机本机完成估计。它可以作为“Android 能运行开放 VIO”的公开实现依据；本项目还需要实际构建和手机测试。[原生桥接代码](https://github.com/goldbattle/open_vins_mobile/blob/restructure/app/src/main/cpp/native-lib.cpp)

复现时应固定以下条件：

| 检查项 | 本次核实的情况 | 实施含义 |
|---|---|---|
| 子模块 | `rpng/open_vins`，gitlink 为 `6b4abfd2c9be2cdfbaf329efcb8d8cb219c6955f` | 保留原始提交，避免首次复现时直接换成上游最新代码 |
| 原生构建 | CMake 要求 3.18.1，关闭 ROS，未接入完整 Ceres 依赖 | 可本机运行，但不是把 PC 版所有模块原样打包 |
| 初始化 | Android 构建排除动态初始化，配置 `init_dyn_use: false` | 首次测试按静止初始化流程操作 |
| 工程版本 | 模块 `compileSdk/targetSdk=30`、`minSdk=21` | 这是仓库现有配置，不代表已经验证当前所有系统版本 |
| 配置下发 | `assemble`／`install` 依赖 `syncDeviceFiles`，脚本要求连接真机 | 构建阶段就需留意 ADB、配置路径和设备连接 |
| 许可证 | 仓库标注 GPL-3.0 | 在选型记录中保留该信息 |

上述细节来自：[子模块目录](https://github.com/goldbattle/open_vins_mobile/tree/restructure/app/src/main/cpp)、[`.gitmodules`](https://github.com/goldbattle/open_vins_mobile/blob/restructure/.gitmodules)、[Android CMake](https://github.com/goldbattle/open_vins_mobile/blob/restructure/app/src/main/cpp/CMakeLists.txt)、[默认估计器配置](https://github.com/goldbattle/open_vins_mobile/blob/restructure/app_device/config/estimator_config.yaml)、[模块 Gradle](https://github.com/goldbattle/open_vins_mobile/blob/restructure/app/build.gradle)。

作者提供 `app_kalibr` 工作流，包括标定板、采集文件导出、Kalibr 处理和配置回填。应针对实际手机及所用摄像头重做标定。仓库中的示例参数不能直接充当另一台手机的标定结果。[标定流程](https://github.com/goldbattle/open_vins_mobile/blob/restructure/app_kalibr/README.md)

### 3.2 UWB 紧耦合首选候选：UVIO

仓库：<https://github.com/aau-cns/uvio>，核查分支 `uvio`。它基于 OpenVINS 增加 UWB 功能。论文在视觉惯性估计中紧密整合测距与测距偏差，适合作为“同一估计器内加入 UWB”的复现对象。[论文](https://doi.org/10.1109/IROS55552.2023.10342012)

输入需要图像、IMU、UWB 距离，以及已知的基站坐标，或通过作者初始化方法求得坐标。仓库 README 指明配置位于 `config/iros_2023_uvio`，论文使用 MDEK1001 硬件。[UVIO 使用说明](https://github.com/aau-cns/uvio/blob/uvio/ReadMe.md)

**移植需要单独立项。** UVIO 的 UWB 模块使用 C++14、Ceres 和 ROS 构建脚本，而 OpenVINS Mobile 的原生构建关闭 ROS，且没有完整 Ceres 支持。不能仅替换手机工程的 OpenVINS 子模块就认为完成 UWB 接入。[UVIO CMake](https://github.com/aau-cns/uvio/blob/uvio/uvio/CMakeLists.txt)

建议先在 PC 上验证测距数据格式和算法效果，再分离 ROS 消息接口，将测距队列、状态扩展和更新逻辑接入 Android 原生层。手机端还需处理迟到观测、线程安全、运算耗时与温度导致的性能变化。这是建议的移植工作范围，尚未实施。

### 3.3 其他代码如何看待

| 项目 | 已核实的平台情况 | 建议用途 |
|---|---|---|
| [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion) | 官方说明以 Ubuntu、ROS、Ceres 为构建环境，提供视觉惯性与 GPS 示例 | 需要优化式方法或闭环对照时再研究，不作为 Android 首次部署入口 |
| [HKUST VINS-Mobile](https://github.com/HKUST-Aerial-Robotics/VINS-Mobile) | 原版为 iOS 工程 | 参考算法与移动端设计，不能把名称中的 Mobile 理解为 Android 成品 |
| [ARCore 官方示例](https://github.com/google-ar/arcore-android-sdk) | 提供 Kotlin／Java／NDK 示例 | 用于导航应用基线与跟踪行为对照 |

## 4. 从 VIO 到导航，还需要补什么

VIO 提供连续运动估计。完整室内导航还需要知道路线所在的地图、当前位姿如何对应地图，以及跟踪失效后如何恢复。

建议的手机软件结构如下。其中模块名称是本项目的设计建议。

```mermaid
flowchart LR
    A[Camera2 图像] --> C[开放 VIO / UWB 融合估计器]
    B[原始加速度与陀螺仪] --> C
    U[USB Tag 或手机原生 UWB] --> C
    C --> P[带时刻与有效状态的位姿]
    P --> M[地图配准与重定位]
    R[楼层地图与路线点] --> N[路线进度与到达判断]
    M --> N
    N --> V[屏幕指引与相机画面箭头]
```

对现有项目，第一版适合限定为：**单楼层、已知起点、固定路线点、手机手持导航**。先复用现有的路线段、转弯点、偏航与到达判断思路。需要多条可选路线时，再加入可通行路网与 A* 等路径规划。

应保持独立的地图坐标系 `M`、VIO 局部坐标系 `V` 和设备坐标系 `B`。约定 `T_AB` 把 B 系中的点变换到 A 系，则：

```text
T_MB(t) = T_MV(t) × T_VB(t)
```

`T_MV` 表示局部轨迹与地图之间的配准。导航路线保存于地图系，绘制箭头时再变换到当前渲染坐标。相机、IMU 和 UWB 天线并非同一物理原点，使用哪个位姿就需配套处理相应外参。

在 ARCore 路线中尤其需要这样处理：官方明确指出，环境估计调整时，相机和锚点的世界坐标数值可能变化。跨帧保存的裸坐标不能直接当成永久建筑地图。[ARCore Pose 世界坐标说明](https://developers.google.com/ar/reference/java/com/google/ar/core/Pose.html)

起点和重定位可先通过人工确认的位置与朝向，或地图位置已知的视觉标记实现。ARCore 的 Augmented Images 可识别已知图像并给出位姿；Cloud Anchors 和 Geospatial 各有服务与覆盖条件，不应默认具有任意室内楼层的完整定位能力。[Augmented Images](https://developers.google.com/ar/develop/augmented-images)、[Cloud Anchors](https://developers.google.com/ar/develop/cloud-anchors)、[Geospatial](https://developers.google.com/ar/develop/geospatial)

开放 VIO 首版建议使用 Camera2 预览配合自建渲染层。如果同时使用 ARCore，应按官方 Shared Camera 流程共享相机，并核对两套位姿、图像和时刻关系，避免两个模块各自打开同一摄像头。[Shared Camera](https://developers.google.com/ar/develop/java/camera-sharing)

## 5. 时间同步：Android 的优势和条件

“所有传感器在同一手机”有利于关联时刻，但必须区分 API 时基、测量发生时刻和回调到达时刻。

| 数据源 | 官方时间定义 | 实施注意 |
|---|---|---|
| IMU `SensorEvent.timestamp` | 与 `elapsedRealtimeNanos()` 相同时基 | 加速度计和陀螺仪仍可异步采样 |
| Camera2 `SENSOR_TIMESTAMP` | 图像首行开始曝光的时刻 | 仅在 `SENSOR_INFO_TIMESTAMP_SOURCE=REALTIME` 时可保证与上述时基比较，`UNKNOWN` 没有该保证 |
| Jetpack UWB `RangingPosition.elapsedRealtimeNanos` | 开机到本次位置测量的 elapsed realtime 纳秒 | 与同机 IMU、REALTIME 相机关联有 API 依据，仍须检查延迟和实际数据质量 |
| Android 16 统一 Ranging 时间戳 | `SystemClock.elapsedRealtime()` 时基，单位毫秒 | 转为纳秒并不会提高原始测量时间精度 |
| 外接 USB／网络 Tag | 由固件协议决定 | 手机接收时间不能直接代替 Tag 测距时间 |

官方依据：[IMU 时间戳](https://developer.android.com/reference/android/hardware/SensorEvent#timestamp)、[相机时间来源](https://developer.android.com/reference/android/hardware/camera2/CameraCharacteristics#SENSOR_INFO_TIMESTAMP_SOURCE)、[相机曝光时间戳](https://developer.android.com/reference/android/hardware/camera2/CaptureResult#SENSOR_TIMESTAMP)、[Jetpack UWB 时间戳](https://developer.android.com/reference/kotlin/androidx/core/uwb/RangingPosition#elapsedRealtimeNanos)、[统一 Ranging 时间戳](https://developer.android.com/reference/android/ranging/RangingData#getTimestampMillis())。

这也补充了此前汇报的概括：**若使用手机原生 UWB API，且相机声明 REALTIME，视觉、IMU、UWB 可以具有可关联的系统时间依据。** 它不等同于硬件同时触发，也不能保证当前外接 Tag 自动具有同样的同步条件。

外接 Tag 若提供设备时钟，通常需要估计其到手机时钟的映射，例如 `t_phone = α × t_tag + β`。应同时记录原始测量时刻和接收时刻。当前网关的 `gateway_time_ns` 是网关 Unix 时间，不能直接与手机开机纳秒相减，也不能当作精确 UWB 测量时间。该字段语义见现有 [链路开发文档](VisionPro_UWB_Link_Demo_开发文档.md)。

## 6. UWB 如何进入手机

### 6.1 优先验证现有硬件：Tag 通过 USB／OTG 直连

```text
固定基站与 Tag 测距
        ↓
Tag USB 串口
        ↓ OTG / USB Host
Android App 读取原始报文
        ↓
UWB3 适配、时间队列、原生融合估计器
```

`usb-serial-for-android` 提供无需 root 的用户态串口驱动，支持包括 CH340 等常见串口桥。若实际枚举为 `1A86:7523`，其作者源码将这一组合定义为 CH340。仍须以当前设备枚举和实测结果确认，不能由串口桥推断 UWB 芯片型号。[驱动仓库](https://github.com/mik3y/usb-serial-for-android)、[USB ID 定义](https://github.com/mik3y/usb-serial-for-android/blob/master/usbSerialForAndroid/src/main/java/com/hoho/android/usbserial/driver/UsbId.java)

先测试能否连续收到与现有电脑相同的 `$UWB3` 报文，再核查字段、单位、超时、序号和时刻。现有项目已记录 20 列 UWB3 报文，并将第 15 列暂按米解释；正式融合前必须确认这一假设。[当前适配说明](VisionPro_UWB_Link_Demo/README.md)

直连方案能否省去网关，取决于手机 USB Host、OTG 数据线、供电与权限。它可以缩短传输路径，但不会自动解决设备时钟映射和标签安装外参。[USB Host 要求](https://developer.android.com/develop/connectivity/usb/host)

### 6.2 手机内置 UWB：另一条需要硬件匹配的路线

具备兼容 UWB 硬件和系统支持的手机，可以通过原生 API 与兼容对端测距。官方指南要求检查能力，并交换地址、信道、会话密钥等参数。当前未知型号板卡不能仅因“也是 UWB”就认定可直接与手机空口互通。[Android UWB 指南](https://developer.android.com/develop/connectivity/uwb)

Android 16／API 36 增加统一 `RangingManager`，覆盖 UWB 等多种测距技术。因此当前调研不能继续概括为“Android UWB 只能使用 Jetpack”。若采用统一接口做实验，必须记录实际技术类型，确认数据来自 UWB，避免把其他测距方式的结果混入 UWB 数据。[统一 Ranging 指南](https://developer.android.com/develop/connectivity/ranging)

对当前项目，建议先验证 USB 直连和已有板卡，手机内置 UWB 作为后续选项。单纯验证开放 VIO 和 USB Tag 接入，并不要求手机本身具有 UWB 芯片。

## 7. 手机采集与标定的最小要求

| 检查项 | 第一轮需要做的事 |
|---|---|
| 相机能力 | 导出实际相机 ID、时间来源、支持的尺寸／帧率及曝光、对焦、防抖控制能力 |
| 图像记录 | 保存逐帧图像、测量时间、曝光、帧周期、滚动快门信息与实际裁剪尺寸，回调到达时间另存 |
| IMU 记录 | 分别保留加速度、陀螺仪原始事件及时间戳、单位、传感器信息，保留加速度中的重力项 |
| 频率 | 可从图像 20–30 Hz、IMU 约 200 Hz 起步，日志统计实际频率、重复时间戳和长间隔 |
| 相机标定 | 内参、畸变、使用分辨率和裁剪关系 |
| 视觉惯性标定 | 相机–IMU 旋转、平移和时间偏移，IMU 噪声与偏置随机游走 |
| Tag 安装 | 固定安装后测量天线相对 IMU 的偏移，避免手持两件设备且相对位置变化 |
| 基站 | 测定或初始化基站坐标、保持安装稳定，记录遮挡和无效测距 |

频率是建议的初测配置，最终应以手机实际能力和算法耗时为准。Android 对高频传感器有权限和速率条件，请求某个采样频率不等于必然以该频率交付数据。[传感器说明](https://developer.android.com/develop/sensors-and-location/sensors/sensors_overview)、[运动传感器](https://developer.android.com/develop/sensors-and-location/sensors/sensors_motion)

标定可使用 Kalibr 和作者现有工作流。要有充分的旋转和平移激励，检查时间戳抖动与运动模糊。改变摄像头、裁剪或安装条件后重新核查参数。在线估计部分标定量，也不能替代对采集质量和初始标定的检查。[Kalibr 相机–IMU 标定](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration)、[OpenVINS 标定说明](https://docs.openvins.com/gs-calibration.html)

UWB 在融合中的基本观测可写成：

```text
预测距离 = ‖设备位置 + 设备旋转 × 天线安装偏移 − 基站位置‖ + 距离偏差
```

该观测必须对应测量发生时刻的设备状态。单个基站只提供一个距离方向的约束；完整位置与航向能约束到什么程度，还取决于基站布局、运动和已有视觉惯性信息。不能仅由“收到了距离”推断全局定位和漂移已经解决。[UVIO 论文](https://doi.org/10.1109/IROS55552.2023.10342012)

## 8. 可执行的验证顺序

以下为后续计划，均不是已经完成的 Android 测试。

| 阶段 | 具体工作 | 通过后可以得出的结论 |
|---|---|---|
| A：能力与采集 | 确认手机型号、相机时基、IMU、USB Host；录制静止、旋转、直线和闭环数据 | 手机能提供适合进一步验证的数据 |
| B：纯 VIO | 固定 OpenVINS Mobile 版本和标定，运行并导出轨迹、耗时和丢帧日志 | 该手机上的开放 VIO 基线已跑通 |
| C：导航 | 已知起点配准，保存固定路线，实现路线进度、转弯、偏航与到达判断 | 形成单楼层导航原型 |
| D：UWB 数据 | USB 直连或内置 UWB，核实距离单位、时间、节点 ID、真实距离变化 | UWB 数据具备进入融合实验的条件 |
| E：离线紧耦合 | PC 复现 UVIO，接入本项目数据，与纯 VIO 对照 | 可以评价融合在本实验中的收益与失效情况 |
| F：手机实时化 | 迁移原生更新模块，检查时延、温度、功耗和连续运行 | 可以评价移动端部署是否满足导航需求 |

对本项目，B 与 UVIO 的 PC 基线可并行，C 与原始数据采集也可逐步推进。应先验证算法与数据，之后再集中解决完整手机实时移植。

建议的实验至少包含静止、原地旋转、直线往返、包含转弯的闭环，并在弱纹理、遮挡条件下单独记录失效。可先安排至少 5 分钟连续运行和多次重复。评价应覆盖：

- **定位**：独立参考点误差、相对运动误差、闭环回到起点的偏差，明确坐标对齐方法。
- **导航**：提前到达、转弯误触发、偏航判断、路线完成率。
- **恢复**：跟踪丢失次数、恢复时间、恢复后地图是否一致。
- **实时性**：图像／IMU／UWB 实际频率、排队时延、丢帧与持续运行性能。

原始 VIO 和融合版本使用相同路线、参考和评价方法。参考真值应独立于被融合的 UWB；不要用 UWB 自身输出证明其纠漂效果，也不要通过反复缩放或重新配准掩盖全局漂移。这些是本项目的实验设计建议。

## 9. 与当前工程如何衔接

当前 [RouteModel.swift](VisionArrowDemo/VisionArrowDemo/RouteModel.swift) 已把追踪输入和路线状态分开，并处理定位有效性、偏航、重新定位与路线进度。迁移 Android 时可复用这些设计和测试场景，但 SwiftUI／RealityKit 视图及世界锚点 API 需要重新实现。

建议 Android 保持四个清晰边界：

```text
SensorRecorder / UwbSource       采集原始测量及时间证据
PoseProvider                    输出带时刻、坐标定义和有效状态的位姿
MapAlignment / NavigationModel  地图配准、路线与导航判断
RouteRenderer                   手机画面中的箭头和界面
```

先使纯 VIO 和融合 VIO 都能通过同一 `PoseProvider` 接口驱动导航，便于替换和比较。ARCore 可作为独立对照实现。其位姿仅在 `TRACKING` 时用于导航，暂停跟踪时冻结到达判断并提示恢复。[ARCore TrackingState](https://developers.google.com/ar/reference/java/com/google/ar/core/TrackingState)

**下一步最有价值的实测是确认一台现有安卓手机的采集与 USB 能力，并复现 OpenVINS Mobile。** 在硬件、时间和标定通过后，再决定是否推进 UVIO 的手机端移植。这样可以先获得可验证的手机 VIO 基线，同时保留后续紧耦合模型修改的空间。
