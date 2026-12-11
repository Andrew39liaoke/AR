# Vision Pro 三维场景重建与 AR 行人导航后续开发参考

> **用途**：整理 Apple Vision Pro 实时三维场景重建（Scene Reconstruction / 三维障碍物网格）的核心概念、底层原理及 ARKit / RealityKit 工程接口，作为 `VisionArrowDemo` 在完成首版偏航回线与单层导航后的下一阶段开发参考。  
> **关联文档**：[偏航回线引导方案](偏航回线引导方案.md) · [楼梯导航失效分析](楼梯导航失效分析.md) · [阶段 1 实现记录](stage1-implementation-report.md)

---

## 1. 核心概念与专业术语对照

在计算机视觉与 XR 开发中，“三维场景重建”通常分为两类，本项目使用的是**第一类**：

1. **实时几何与语义网格重建（本项目所需）**
   - 只实时还原周围环境的**三维三角网格轮廓 + 语义类别**（墙、地面、桌面、门、座椅等），**不生成彩色照片贴图**。
   - 特点是低延迟、边走边更新、算力可控，专门服务于 AR 导航中的**真实遮挡、碰撞/隔墙检测、台阶贴地与局部避障**。
2. **高保真视觉三维重建（如 3D Gaussian Splatting、NeRF、摄影测量）**
   - 还原照片级色彩、材质与光影，主要用于离线数字孪生或虚拟漫游；因实时计算重且缺少干净的拓扑碰撞面，一般不直接用于头显端实时避障。

### 常用专业术语对照表（论文写作 vs 工程开发）

| 应用层级 | 学术论文常用术语（ISMAR / CHI / TVCG） | Apple visionOS 官方接口 / 名称 | 在 `VisionArrowDemo` 中的具体作用 |
| --- | --- | --- | --- |
| 环境三维感知 | Real-Time 3D Scene Reconstruction / Semantic Scene Meshing（实时三维语义网格重建） | `SceneReconstructionProvider`、`MeshAnchor`、`MeshClassification` | 获取人周围约 3.5～5 m 内的墙壁、地面、家具、台阶三角网格 |
| 视觉空间一致性 | Real-World Occlusion / Depth-Based Mesh Occlusion（真实环境深度遮挡） | `OcclusionMaterial` | 当箭头或回线圆环位于墙角、矮柜后方时自动隐去被挡部分，消除“透视穿墙”错觉 |
| 通视与阻挡检查 | Line-of-Sight / Obstacle Raycasting（视线与障碍射线检测） | `CollisionComponent` + `scene.raycast` | 偏航时检测人与回线点之间是否隔着墙、桌子或栏杆墩 |
| 地面与楼梯识别 | Walkable / Traversable Surface Extraction（可通行表面提取） | 面片法向量过滤 + 语义筛选 | 提取不规则坡道与每一级真实楼梯踏面的三维高度 |
| 局部绕障引导 | NavMesh Generation & Obstacle-Aware Wayfinding（导航网格与障碍感知寻路） | 2D/2.5D 占据栅格 + 轻量 `A*`（应用层实现） | 在近距离范围内绕开柱子或办公桌，生成安全的临时回线路径 |

---

## 2. 底层技术原理与 Vision Pro 的系统分工

### 2.1 底层是怎么算出来的？（四步标准流水线）

工业级头显（Vision Pro、HoloLens 等）的实时几何重建由以下四步组成：

1. **深度感知 + 6DoF 位姿跟踪（Depth Sensing + VIO）**：通过 **LiDAR（dToF 激光雷达）** 与多目摄像头获取逐帧深度图（Depth Map），同时用 **VIO（视觉惯性里程计，摄像头 + IMU）** 实时解算头显在世界坐标系中的 6DoF 位姿，把多帧深度对齐到同一空间。
2. **TSDF 体素融合去噪（Truncated Signed Distance Field）**：单帧深度存在噪点与边缘抖动。系统通过**体素哈希（Voxel Hashing）**在物体表面附近划分厘米级三维小格，融合多帧深度计算每个格子到真实表面的有向距离（正为外部、负为内部、`0` 为真实表面）。
3. **Marching Cubes 等值面提取（移动立方体算法）**：在 `TSDF = 0` 的过零位置提取连续三角网格，并对大块平整表面做网格简化（Mesh Decimation），输出轻量三角面片。
4. **三维语义分类融合（3D Semantic Labeling）**：用轻量神经网络识别地面、墙面、桌面、门、座椅等类别，将多帧分类结果融合到对应三角面上。

### 2.2 Vision Pro 上的开发边界（什么不用写、什么需要写）

在 Apple Vision Pro 上，**上述 LiDAR 测距、VIO、TSDF 融合、Marching Cubes 网格化和语义分类全部由 Apple R1 协处理器与 visionOS 在系统底层实时完成**，应用层不需要编写任何底层重建算法。

对比当前工程已接入的水平平面检测（[WorldTrackingService.swift](VisionArrowDemo/WorldTrackingService.swift#L25)）：

| 对比维度 | 现有方案：`PlaneDetectionProvider` | 后续扩展：`SceneReconstructionProvider` |
| --- | --- | --- |
| 系统输出形态 | 规则的水平矩形框（中心点 + 宽高 `FloorSurface`） | 贴合真实物体轮廓的 3D 三角网格分块（`MeshAnchor`） |
| 能否看见立体障碍 | **不能**（看不见墙壁、柱子、柜台、花坛） | **能**（完整包含竖直墙体、家具侧面、台阶立面） |
| 楼梯与坡道表现 | 台阶面积小或分类非 `.floor` 时极易漏检断显 | 可通过三角面位置与法向量直接拿到台阶与坡面几何 |
| 所需系统权限 | `NSWorldSensingUsageDescription`（工程已配置） | **同一权限**（无需新增额外隐私权限项） |
| 运行与维护开销 | 极低（仅几十个平面结构体） | 中高（数百个网格分块高频更新，需做异步与距离裁剪） |

---

## 3. 与 `VisionArrowDemo` 现有架构的融合原则

### 关键物理边界：为什么不能用场景网格替代 `WorldAnchor`？

Vision Pro 的 LiDAR 场景重建有效半径仅约 **3.5～5 米**，且在**室外强阳光、开阔水泥路、玻璃幕墙**环境下有效距离会进一步缩短。

因此，后续开发应严格保持**“全局路点骨架 + 局部环境网格”的双层架构**：

```text
┌───────────────────────────────────────────────────────────────────┐
│ 全局路线层（已有，保持不变）                                        │
│ WorldTrackingProvider + WorldAnchor 有序路点 + RouteStore 持久化   │
│ 职责：20~100m 跨房间/走廊路线定义、重定位、目标推进、偏航距离判定      │
└───────────────────────────────┬───────────────────────────────────┘
                                ↓ 提供当前活跃路段与回线目标点
┌───────────────────────────────────────────────────────────────────┐
│ 局部环境增强层（后续按阶段选装，可随时降级关闭）                      │
│ SceneReconstructionProvider (MeshAnchor)                          │
│ 职责：身前 5m 内的真实遮挡、偏航隔墙检测、楼梯踏面高度提取、局部绕障    │
└───────────────────────────────────────────────────────────────────┘
```

**降级安全准则**：局部环境网格只做“增强与拦截”，不改变 `RouteModel` 的主状态机。当室外阳光下网格稀疏或为空时，系统无缝回退到现有的“面板方位箭头 + 平面检测高度”逻辑，绝不因网格缺失而锁死导航。

---

## 4. 分阶段开发落地方案

建议按投入产出比分为三个独立阶段推进，每阶段均可单独验收：

### 阶段 A（优先推荐）：真实环境遮挡 + 偏航回线“隔墙检测”

直接服务于《[偏航回线引导方案](偏航回线引导方案.md)》，解决两个最直观的体验问题：① 转角预览箭头和回线圆环“透视浮在墙面上”；② 偏航时判断人与回线点之间是否隔着墙或高柜台。

#### 1. 接入 `SceneReconstructionProvider`（`WorldTrackingService.swift`）

在 `ARKitSession` 启动列表中按配置开关加入带语义分类的场景重建：

```swift
let reconstruction = SceneReconstructionProvider.isSupported
    ? SceneReconstructionProvider(modes: [.classification])
    : nil
```

订阅 `reconstruction.anchorUpdates`，处理 `.added`、`.updated`、`.removed` 三类事件（与现有 `generation` 令牌机制保持一致，防止旧会话回调污染新会话）。

#### 2. 挂载 `OcclusionMaterial` 实现真实遮挡（`RouteRenderer.swift`）

在 `RouteRenderer` 中维护 `[UUID: ModelEntity]` 字典管理网格实体：

- 将 `meshAnchor.geometry`（顶点 `vertices`、法线 `normals`、三角面索引 `faces`）转换为 `MeshDescriptor`，再通过 `try await MeshResource(from: [descriptor])` 异步生成网格资源；
- 赋予 `OcclusionMaterial()`，并设置 `entity.transform = Transform(matrix: meshAnchor.originFromAnchorTransform)`；
- `.removed` 或 `stopTracking()` / `invalidateCoordinates()` 时移除对应实体，保证跨 `coordinateEpoch` 不残留旧空间遮挡体。

#### 3. 射线检测判断回线通道遮挡（`CollisionComponent` + `scene.raycast`）

偏航状态下（`isOffRoute == true`），需要生成碰撞体的仅限**头显周围 5 米内**的网格分块：

- 异步生成静态碰撞形状：`try await ShapeResource.generateStaticMesh(from: meshAnchor)` 并挂载 `CollisionComponent`；
- 从用户胸口/腰部高度（如 `devicePos - [0, 0.35, 0]`，既避开地面误碰，又能扫到半高办公桌与栏杆）向回线点对应高度发射水平射线 `scene.raycast(from: origin, to: target)`：
  - **命中非地面网格（如 `.wall`、`.table` 等）**：面板提示切换为 `↖ 左前方 1.2 米 · 中间有遮挡，请沿通道绕行`，同时**不在中间绘制任何地面连线**；
  - **未命中网格**：仍保留“请确认周围通道”的轻提示（因为透明玻璃或细铁栏可能漏检），配合地面圆环引导回线。

---

### 阶段 B：基于环境网格的楼梯踏面与坡道贴合

直接衔接《[楼梯导航失效分析](楼梯导航失效分析.md)》：现有 `FloorSurface.supports` 依赖水平大平面且限制 `0.45 ~ 2.2 m` 高度差，导致楼梯中段箭头断显。

1. **限定触发范围**：仅在录制时标记为“楼梯/坡道段”的 `SegmentScope` 内启用网格高度查询，平地走廊仍优先使用轻量的 `PlaneDetectionProvider`。
2. **三角面法向量与范围筛选**：
   - 将 `MeshAnchor.geometry` 中的顶点与法向量变换到世界坐标；
   - 筛选出世界法向量朝上（`worldNormal.y >= 0.85`，兼容平缓坡道与水平踏面）且水平投影落在箭头候选点半径（如 `0.20 m`）内的三角面；
   - 取满足“位于头显录制轨迹下方 `0.45 ~ 2.4 m`”的局部面片中位高度，作为该采样点箭头的贴地高度。

---

### 阶段 C（进阶探索）：局部 2D 占据栅格与绕障回线

若后续需要在室内复杂展厅/办公区实现“偏航后自动绕开桌椅画回线引导点”：

1. **局部二维投影**：以头显为中心截取 `6 m × 6 m` 局部窗口，划分 `0.10 m` 分辨率的二维栅格（`60 × 60`，计算耗时 < 1 ms）。
2. **障碍膨胀**：将高度落在 `[地面高度 + 0.15 m, 头显高度 + 0.10 m]` 之间的网格顶点标为占据格，并按行人通行安全半径膨胀 `0.35 m`（3～4 格）。
3. **受限 `A*` 搜索与安全回退**：
   - 仅当回线距离 `<= 4.5 m`（处于 LiDAR 可靠感知圈内）且 `A*` 找到完整通路时，沿折线放置少量虚线/小圆点引导绕障；
   - 一旦回线点超出网格覆盖范围、处于室外弱网格环境或 `A*` 无解，立即回退到**阶段 A（面板方位箭头 + 终点单圆环）**，绝不绘制未经验证的穿障路径。

---

## 5. 工程实现与性能避坑清单

1. **严禁阻塞 10 Hz 导航主采样循环**
   - `SceneReconstructionProvider` 在用户走动时更新非常频繁。`MeshDescriptor -> MeshResource` 转换与 `ShapeResource.generateStaticMesh(from: meshAnchor)` 必须在后台异步构建，生成完毕后再回到 `@MainActor` 挂载到实体上，避免拖慢 [RouteModel.swift](VisionArrowDemo/RouteModel.swift#L654) 的 `samplePosition()` 与头部面板响应。
2. **碰撞体按需更新与距离裁剪**
   - 遮挡渲染（`OcclusionMaterial`）可较快跟随更新，但静态碰撞网格（`generateStaticMesh`）开销较高：建议对同一 `MeshAnchor.id` 的碰撞体更新做**时间节流（如间隔 `>= 0.4 s`）**，且只在 `isOffRoute == true` 时对距离头显 `<= 5.5 m` 的锚点生成碰撞体。
3. **测试可注入性（保持 XCTest 可测）**
   - 延续 [NavigationTypes.swift](VisionArrowDemo/NavigationTypes.swift#L92) 中 `TrackingSource` 协议的解耦方式：不要把 `MeshAnchor` 直接塞进 `RouteModel`，而是抽象为轻量值类型（例如 `ObstacleCheckResult` 或局部高度查询闭包），确保现有的 54 项模拟器单元测试无需真机 LiDAR 即可继续运行。
4. **明确物理传感器盲区**
   - 全透明落地玻璃、镜面、细金属护栏、强阳光直射深色路面以及悬空拉线均可能无法生成 `MeshAnchor`。因此无论是否接入场景重建，“射线未命中障碍”都不能在 UI 上表述为“前方绝对安全可盲走”，仍需保留混合透视（`.mixed`）下人眼对真实通道的最终确认。
