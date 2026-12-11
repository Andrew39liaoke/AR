# Apple Vision Pro（visionOS 27）养老院跨楼层自主导航技术实现方案

> **文档性质**：研发落地级架构与详细设计文档（全新独立项目方案）  
> **目标平台**：Apple Vision Pro · **visionOS 27+** · Swift / SwiftUI / ARKit / RealityKit  
> **核心场景**：单台设备在 2～3 层养老院室内环境（走楼梯/无障碍坡道，排除电梯）先步行熟悉一遍环境并完成持久化建图；之后在任意楼层、任意位置启动，通过一键随机选点或 POI 列表选择室内任意目标，自动生成跨楼层 3D 避障导航路径并完成适老化安全引导。

---

## 1. 设计契约与边界约束（Design Contract）

在进入架构设计前，先明确本方案已确认的产品边界与工程取舍，避免研发过程中需求蔓延。

### 1.1 已对齐的核心决策

| 决策维度 | 最终选定方案 | 明确不做（本期排除） |
| --- | --- | --- |
| **工程基线** | 全新独立 Xcode 项目，直接以 **visionOS 27** 为最低部署版本，全面采用原生 3D 导航网格体系 | 不背负旧版 `visionOS 2.0` 兼容性，不改造既有固定路线工程 |
| **空间规模与跨层方式** | 2～3 层养老院中小型建筑（建议总面积 `≤ 800 m²`），仅通过**楼梯 / 无障碍坡道**连续步行跨楼层 | **排除电梯**（不处理封闭轿厢 SLAM 断连）；不针对 >1000 m² 大型商场/超长白墙走廊做多机商用方案 |
| **部署模式与硬件依赖** | **单台 Vision Pro 自扫自用**，纯消费级原生 SDK，**零墙面贴码、零企业级权限、零外部硬件** | 不引入 `BarcodeDetectionProvider` 企业权限、不贴二维码/海报、不接 UWB/蓝牙硬件 |
| **建图交互范式** | **全自动步行建图** + 沿途**可选随手打 POI 标签** + 楼梯网格断连时提供**手动补标楼梯口兜底** | 不强迫用户在每个拐角或房间门口停顿打点 |
| **跨楼层寻路内核** | **混合双层架构**：全局使用 visionOS 27 原生 `NavigationMeshResource`（含语义清洗、平面补洞与 `OffMeshConnection` 兜底）负责全楼跨层算路；行走期叠加身前 5 m 实时网格做**局部动态避障与重规划** | 不完全依赖纯自研 2.5D 栅格替代原生 NavMesh，也不每帧重烘焙整栋楼 NavMesh |
| **持久化与重定位** | **完整本地存盘**（支持跨 App 重启、跨天复用）+ **局部 `WorldAnchor` 锚点链**重定位与行走期动态平滑纠偏 | 不依赖导出系统底层 `ARWorldMap`（visionOS 不提供该接口） |
| **终点选择方式** | ① **一键随机选点**（支持全楼 / 仅跨楼层 / 仅本层筛选）；② **已标注 POI 大字体分楼层卡片列表** | 本期不做 3D 悬浮迷你楼宇沙盘点选、不做语音识别选点 |
| **视觉引导与适老化安全** | **分场景安全引导**：平地贴地半透明光带/箭头 + 真实墙体遮挡；**楼梯段自动切换为扶手侧边光带 + 腰胸高度悬浮箭头**（不遮挡台阶边缘）；配适老化大字 HUD + 中文语音播报 | 禁止在楼梯踏面上铺设不透明贴片或强光块遮挡台阶前缘 |

### 1.2 系统运行前提与隐私权限

1. **沉浸模式强制要求**：所有建图与导航均运行在 `ImmersiveSpace` 的 **`.mixed`（混合现实透视）** 模式下，确保用户可在多层建筑内自由走动且不受 `.full` 沉浸模式的 `1.5 m` 系统安全边界淡出限制。
2. **Info.plist 权限配置**：仅需配置一项消费级世界感知权限：
   - `NSWorldSensingUsageDescription`：说明应用用于扫描室内空间结构与提供跨楼层步行导航。
3. **运行与测试环境**：
   - ARKit 世界追踪、持久化 `WorldAnchor` 与 `SceneReconstructionProvider` **必须使用 Vision Pro 真机运行**；
   - Mac 端 Xcode 模拟器仅用于 UI 调试与基于协议注入的离线算法/仿真单测（详见第 8 节）。

---

## 2. 系统总体架构与状态机设计

### 2.1 五层解耦架构

整个应用按**感知 → 建图与持久化 → 混合寻路 → 定位与状态控制 → 适老化渲染交互**五层解耦，所有 ARKit/RealityKit 硬件依赖均通过协议封装，确保状态机与核心算法可脱离真机做单元测试。

```mermaid
flowchart TB
    subgraph L1["1. 空间感知层 (Spatial Sensing)"]
        WT["WorldTrackingProvider - 6DoF 位姿与持久化 WorldAnchor"]
        SR["SceneReconstructionProvider - 语义 3D 网格 MeshAnchor"]
        PD["PlaneDetectionProvider - 水平地面与楼梯平面 PlaneAnchor"]
        RT["RoomTrackingProvider (可选) - RoomAnchor 房间边界分组"]
    end

    subgraph L2["2. 建图与持久化层 (Mapping & Storage)"]
        REC["BuildingMapRecorder - 反裁剪全楼网格拼接与锚点链布设"]
        CLN["MeshCleaner & StairBridge - 去天花板 / 平面补洞 / 楼梯连通校验"]
        STO["BuildingMapStore - JSON 元数据与二进制紧凑网格持久化"]
    end

    subgraph L3["3. 混合双层寻路层 (Hybrid Pathfinding)"]
        GNM["GlobalNavMeshEngine (visionOS 27 原生) - NavigationMeshResource + NavigationController"]
        LDO["LocalDynamicObstacleEngine (身前 5m) - 局部 6m×6m 占据栅格 A* 与阻挡判定"]
        RND["TargetSelector - 随机跨层/同层合法采样与 POI 管理"]
    end

    subgraph L4["4. 定位对齐与主控状态机 (Coordinator)"]
        REL["AnchorChainRelocalizer - 最近锚点矩阵对齐与行走期 SLERP 平滑纠偏"]
        FSM["NavigationCoordinator - 全局生命周期状态机与偏航重算调度"]
    end

    subgraph L5["5. 安全渲染与适老化交互层 (UI & Rendering)"]
        REN["NavigationPathRenderer - 平地光带 / 楼梯侧边与腰胸箭头 / OcclusionMaterial"]
        HUD["SeniorFriendlyHUD & VoiceGuide - 大字高对比面板 / POI 列表 / 中文语音"]
    end

    WT --> REC
    SR --> REC
    PD --> REC
    RT --> REC
    REC --> CLN --> STO
    STO --> GNM
    STO --> RND
    WT --> REL
    SR --> LDO
    REL --> FSM
    GNM --> FSM
    LDO --> FSM
    RND --> FSM
    FSM --> REN
    FSM --> HUD
```

### 2.2 全生命周期核心状态机

```mermaid
stateDiagram-v2
    [*] --> Idle: 启动 App / 检查本地地图

    Idle --> Scanning: 新建地图（开始走一遍熟悉环境）
    Idle --> Relocalizing: 加载已有地图（任意楼层启动）

    state Scanning {
        [*] --> Capturing
        Capturing --> TaggingPOI: 点击“标记当前位置”
        TaggingPOI --> Capturing: 保存标签继续走
    }

    Scanning --> BakingNavMesh: 点击“结束扫描并生成地图”
    BakingNavMesh --> StairFallbackFix: 检测到楼层间 NavMesh 断连
    StairFallbackFix --> BakingNavMesh: 手动确认/自动补齐楼梯 OffMeshConnection
    BakingNavMesh --> ReadyToSelect: 烘焙成功并存盘（同会话已天然对齐）

    Relocalizing --> ReadyToSelect: 命中任意持久化 WorldAnchor（2~5s）
    Relocalizing --> RelocalizeTimeout: 超过 12s 未命中任何锚点
    RelocalizeTimeout --> Relocalizing: 提示走近楼梯口/亮处继续环视
    RelocalizeTimeout --> Scanning: 用户选择重新建图

    ReadyToSelect --> Navigating: 一键随机选点 / 点击 POI 卡片

    state Navigating {
        [*] --> ComputingRoute
        ComputingRoute --> FlatGuidance: 当前段为平地走廊
        ComputingRoute --> StairGuidance: 当前段为楼梯/坡道
        FlatGuidance --> StairGuidance: 进入楼梯缓冲区
        StairGuidance --> FlatGuidance: 离开楼梯进入目标楼层
        FlatGuidance --> LocalAvoidance: 身前 5m 网格检测到新增临时障碍
        LocalAvoidance --> FlatGuidance: 绕过障碍回到主路径
        FlatGuidance --> ComputingRoute: 偏离主路径 > 1.2m（自动重算）
        StairGuidance --> ComputingRoute: 走错楼梯/偏离 > 1.5m
    }

    Navigating --> TrackingPaused: DeviceAnchor.isTracked == false
    TrackingPaused --> Navigating: 追踪恢复并重新对齐锚点
    Navigating --> Arrived: 距终点水平 <= 0.8m 且高差 <= 0.6m
    Arrived --> ReadyToSelect: 语音播报到达 / 选择下一个地点
```

### 2.3 推荐 Xcode 工程目录结构

```text
NursingHomeNav/
├── App/
│   ├── NursingHomeNavApp.swift          // WindowGroup 主控面板 + .mixed ImmersiveSpace 入口
│   └── AppCoordinator.swift             // 顶层 @Observable 状态协调器
├── Sensing/
│   ├── SpatialTrackingProtocol.swift    // 感知层协议抽象（便于 Mac 端仿真与单元测试注入）
│   ├── ARKitSensingService.swift        // 封装 WorldTracking / SceneReconstruction / PlaneDetection
│   └── SimulatedBuildingSensing.swift   // 离线合成 2~3 层双跑楼梯仿真数据源（仅 DEBUG）
├── Mapping/
│   ├── BuildingMapModels.swift          // 持久化数据结构（SavedBuildingMap / AnchorNode / MeshChunk / POI）
│   ├── BuildingMapRecorder.swift        // 增量网格拼接、反裁剪缓存、锚点链自动布设、楼层聚类
│   ├── MeshCleaner.swift                // 语义过滤、PlaneAnchor 补洞、网格合并与 MeshDescriptor 导出
│   └── BuildingMapStore.swift           // JSON + 二进制网格文件原子读写管理
├── Localization/
│   ├── AnchorChainRelocalizer.swift     // 多锚点匹配、worldFromMap 求解、最近锚点平滑纠偏
│   └── FloorProjector.swift             // 头显眼高 -> 脚下地面高度投影（Raycast 优先 + 楼层高度兜底）
├── Navigation/
│   ├── GlobalNavMeshEngine.swift        // visionOS 27 NavigationMeshResource 烘焙与 NavigationController 封装
│   ├── StairConnectivityChecker.swift   // 楼层连通性校验与 OffMeshConnection 自动/手动生成
│   ├── LocalDynamicObstacleEngine.swift // 身前 5m 实时网格投影 6m×6m 占据栅格 + 局部 A* 绕障
│   ├── RandomDestinationSampler.swift   // 全楼 / 跨层 / 同层合法随机目标采样器
│   └── PathPostProcessor.swift          // 路径平滑、平地/楼梯分段标注、偏航判定与进度裁剪
├── Rendering/
│   ├── NavigationPathRenderer.swift     // 路径节点排布、平地/楼梯切换与渲染调度（不耦合具体外观）
│   ├── VisualAssetProtocol.swift        // 视觉资产与动效扩展协议（RCP / 箭头 / USDZ / 到达效果统一插槽）
│   ├── CustomVisuals/                   // 【预留自研】自定义箭头、RCP/USDZ 装配与到达特效实现目录
│   │   ├── CustomArrowEffect.swift      // [TODO] 自研平地/楼梯箭头材质、ShaderGraph 参数驱动与流动动画
│   │   ├── CustomAssetLoader.swift      // [TODO] RealityKitContent(.rkassets) 与独立 .usdz 预加载和对象池
│   │   └── CustomArrivalEffect.swift    // [TODO] 自研终点到达特效、RCP Timeline/粒子触发与音效联动
│   ├── OcclusionMeshBuilder.swift       // 基于建筑墙体/楼板网格的 OcclusionMaterial 遮挡实体
│   └── VoiceGuideService.swift          // AVSpeechSynthesizer 中文适老化语音队列与防刷屏节流
├── Packages/
│   └── RealityKitContent/               // 【预留自研】Reality Composer Pro 专属工程包
│       └── Sources/RealityKitContent/
│           └── RealityKitContent.rkassets/
│               ├── Prefabs/             // [TODO] 平地箭头 / 楼梯箭头 / 终点标示 / 到达特效 .usda 预制体
│               ├── Materials/           // [TODO] ShaderGraph 发光流动材质、波纹渐变与半透明材质
│               ├── Particles/           // [TODO] 终点到达粒子特效（ParticleEmitterComponent）
│               └── Audio/               // [TODO] 到达与提示空间音效资源
├── Resources/
│   └── VisualAssets/                    // 【预留自研】存放独立外部 .usdz 3D 模型（未合入 RCP 包时使用）
└── UI/
    ├── ControlPanelView.swift           // 大字体高对比主窗口（建图 / POI 列表 / 一键随机导航）
    ├── HeadFollowingHUD.swift           // 导航期轻量化舒适视野提示卡片（方向、距离、楼层、安全警告）
    └── DebugOverlayView.swift           // 开发者调试开关（显示 NavMesh、WorldAnchor 链、实时偏移量）
```

---

## 3. 空间坐标系与“局部锚点链”持久化设计

### 3.1 三个核心坐标系定义

在多楼层、跨重启场景中，**绝对不能把地图直接存成 ARKit 启动瞬间的世界坐标**（重启后世界原点会重置，用户长按数码表冠也会导致世界原点跳变）。系统严格维护三套坐标系：

1. **实时世界坐标系（World Space, $W$）**：当前 `ARKitSession` 的实时坐标系，`DeviceAnchor`、`MeshAnchor` 和在线 `WorldAnchor` 的 `originFromAnchorTransform` 均定义在此空间。
2. **建筑地图坐标系（Map Space, $M$）**：以建图启动时落下的第一个持久化 `WorldAnchor`（记作 $A_0$）为初始原点建立的**固定不变**的建筑内部坐标系。整栋楼的网格、NavMesh、POI、采样点均保存在 $M$ 中。
3. **锚点局部坐标系（Anchor Space, $A_k$）**：每个持久化 `WorldAnchor` 自身的局部坐标系。

### 3.2 局部 `WorldAnchor` 锚点链（Anchor Chain）布设规则

单靠 1 楼起点的 $A_0$ 在 2～3 层楼内重定位既慢又容易受累计偏航误差影响。建图期自动按以下规则布设持久化 `WorldAnchor` 链：

1. **距离触发**：距离上一个已落锚点水平距离 `>= 8.0 m` 或高度差 `>= 1.5 m`，且当前 `DeviceAnchor.isTracked == true`、移动速度 `< 0.8 m/s`（避免快速甩头时落点模糊），自动调用 `worldTracking.addAnchor(...)` 落下一个锚点。
2. **关键拓扑强制落点**：
   - 建图起点必落 1 个锚点；
   - 检测到视野内新出现 `.stairs` 网格或高度开始连续变化时，在**楼梯底部入口、转角休息平台、楼梯顶部出口**各强制落 1 个锚点；
   - 用户手动标记重要 POI 时，若距离最近锚点 `> 3.0 m`，同步落 1 个锚点。
3. **锚点预算控制**：2～3 层共 `600～800 m²` 建筑大约产生 **25～45 个 `WorldAnchor`**，远低于系统负担上限，且覆盖所有走廊与楼梯转角。

### 3.3 跨重启任意楼层重定位与防漂移数学模型

#### A. 首次快速重定位（任意楼层启动）
当用户下次在 2 楼或 3 楼任意房间打开 App 并加载 `SavedBuildingMap`：
1. 订阅 `worldTracking.anchorUpdates`，过滤出 `anchor.id` 存在于 `map.anchorNodes` 且 `anchor.isTracked == true` 的锚点。
2. 若当前未命中任何锚点，HUD 提示：**“正在确认您所在的楼层和位置，请原地缓慢环视四周 2～5 秒”**。
3. 一旦命中任意一个（或多个）已追踪的锚点 $A_k$，选距离头显最近的 $A_k$，立即求解建筑根节点 `buildingRoot` 在实时世界空间中的变换矩阵：

$$T_{W \leftarrow M} = T_{W \leftarrow A_k}^{\text{live}} \cdot \left(T_{M \leftarrow A_k}^{\text{saved}}\right)^{-1}$$

将 `buildingRoot.transform = Transform(matrix: T_W_from_M)` 后，整栋 2～3 层的地图、NavMesh 和所有 POI 瞬间与真实物理空间对齐。

#### B. 行走期局部动态纠偏（抵消长走廊与跨层漂移）
当用户从 1 楼走到 2 楼，离 $A_0$ 越来越远、离 2 楼楼梯口锚点 $A_7$ 越来越近时：
1. 每 `0.25 s` 从所有 `isTracked == true` 的已知 `AnchorNode` 中，挑选距当前头显欧氏距离最近的锚点 $A_{\text{best}}$（施加 `1.5 m` 滞回阈值防止在两锚点中点反复横跳）。
2. 计算基于 $A_{\text{best}}$ 的目标矩阵 $T_{W \leftarrow M}^{\text{target}}$。
3. 对比当前 `buildingRoot` 矩阵与目标矩阵的平移差 $\Delta p$ 和偏航角差 $\Delta \psi$：
   - **微小纠偏（$\Delta p \le 0.5\text{ m}$ 且 $\Delta \psi \le 10^\circ$）**：每帧按平滑因子 $\alpha = 0.15$ 对平移做线性插值（LERP）、对旋转做球面线性插值（SLERP），用户肉眼无跳变感，同时走廊箭头始终紧贴真实地面中央。
   - **大幅跃变（$\Delta p > 0.5\text{ m}$ 或 $\Delta \psi > 10^\circ$，常见于系统回环校正或用户长按数码表冠重置视角）**：直接硬切对齐到 $T_{W \leftarrow M}^{\text{target}}$，并立即触发一次路径重算。

### 3.4 持久化数据模型与混合存储格式

> **性能注意**：2～3 层建筑的合并网格通常包含 `10 万～30 万` 个顶点、`20 万～50 万` 个三角面。若全部以 JSON 文本数组存储，文件体积会超过 `50 MB` 且解码耗时数秒。  
> **推荐采用“目录包（Bundle Directory）”结构**：轻量元数据用 JSON，稠密几何数据用连续二进制文件（`Data` / 内存映射读取），加载耗时可压到 `< 100 ms`。

```text
Documents/SavedMaps/<mapUUID>/
├── manifest.json          // 元数据：锚点链、楼层高度定义、POI、楼梯 OffMeshConnection、随机采样点
├── geometry.bin           // 紧凑二进制：所有 MeshChunk 的顶点 (Float32×3)、索引 (UInt32)、分类 (UInt8)
└── navmesh_config.json    // 上次成功烘焙的 NavigationMeshResource.Configuration 参数记录
```

核心 Swift 数据结构定义（`BuildingMapModels.swift`）：

```swift
import Foundation
import simd

struct BuildingMapManifest: Codable {
    let schemaVersion: Int                 // 初始为 1，方便后续结构迁移
    let mapID: UUID
    let displayName: String                // 如 "康乐养老院 1-3层"
    let createdAt: Date
    let updatedAt: Date

    /// 自动聚类识别出的各楼层基准高度（单位：米，Map Space Y 轴）
    var floors: [FloorMetadata]

    /// 局部持久化 WorldAnchor 链
    var anchorNodes: [AnchorNode]

    /// 用户沿途标记的具名地点
    var pois: [NamedPOI]

    /// 预筛选的合法可行走地面采样点（用于一键随机选点，按楼层索引归类）
    var walkableSamples: [WalkableSample]

    /// 楼梯兜底连接（当自动烘焙在某段楼梯断连时启用）
    var stairOffMeshLinks: [StairOffMeshLink]

    /// geometry.bin 中各网格块的字节偏移索引表
    var chunkTable: [MeshChunkRecord]
}

struct FloorMetadata: Codable, Identifiable {
    let id: Int                            // 1, 2, 3...
    var label: String                      // "1楼", "2楼", "3楼"
    var baseElevationY: Float              // 该楼层地面中位高度 Y
    var minY: Float                        // 该层归属下界
    var maxY: Float                        // 该层归属上界
}

struct AnchorNode: Codable, Identifiable {
    var id: UUID { worldAnchorID }
    let worldAnchorID: UUID                // 对应 ARKit 持久化 WorldAnchor.id
    let mapFromAnchor: [Float]             // 列主序 16 个 Float 表示 simd_float4x4
    let floorID: Int
    let kind: AnchorKind                   // .corridor / .stairBottom / .stairLanding / .stairTop / .poi
}

enum AnchorKind: String, Codable {
    case origin, corridor, stairBottom, stairLanding, stairTop, poi
}

struct NamedPOI: Codable, Identifiable {
    let id: UUID
    var name: String                       // 如 "208 房间"、"二楼护理站"
    let floorID: Int
    let positionInMap: SIMD3<Float>        // 已投影至地面高度的 Map Space 坐标
    let nearestAnchorID: UUID
}

struct WalkableSample: Codable {
    let floorID: Int
    let positionInMap: SIMD3<Float>
}

struct StairOffMeshLink: Codable, Identifiable {
    let id: UUID
    let fromFloorID: Int
    let toFloorID: Int
    let startPointInMap: SIMD3<Float>      // 楼梯下口平地落点
    let endPointInMap: SIMD3<Float>        // 楼梯上口平地落点
    let midWaypointsInMap: [SIMD3<Float>]  // 扫描轨迹记录的楼梯/休息平台中间引导点（用于安全渲染）
    let isBidirectional: Bool              // 默认 true（可上可下）
    let source: LinkSource                 // .autoDetected / .manualFallback
}

struct MeshChunkRecord: Codable {
    let meshAnchorID: UUID
    let nearestWorldAnchorID: UUID
    let vertexByteOffset: Int
    let vertexCount: Int
    let indexByteOffset: Int
    let indexCount: Int
    let classificationByteOffset: Int
    let faceCount: Int
    let boundsMin: SIMD3<Float>            // 真实三角面包围盒最小点（绝不用 anchor.translation）
    let boundsMax: SIMD3<Float>            // 真实三角面包围盒最大点
}
```

---

## 4. 模块一：全自动多楼层建图流水线（`BuildingMapRecorder`）

### 4.1 ARKit 数据源组合与启动

```swift
let worldTracking = WorldTrackingProvider()
let sceneReconstruction = SceneReconstructionProvider(modes: [.classification])
let planeDetection = PlaneDetectionProvider(alignments: [.horizontal])

// 可选：叠加 RoomTrackingProvider 辅助房间归属与楼层切分
let roomTracking = RoomTrackingProvider()

try await session.run([worldTracking, sceneReconstruction, planeDetection, roomTracking])
```

### 4.2 全楼网格拼接与反裁剪机制（核心防坑）

Vision Pro 的 `SceneReconstructionProvider` 默认只维护人周围约 `3.5～5 m` 内的活跃网格，走远即触发 `.removed`，且静态区域二次经过时 `anchorUpdates` 未必重发。建图期必须遵循四条铁律：

1. **永不响应 `.removed` 删除建图缓存**：收到 `.added` / `.updated` 时按 `meshAnchor.id` 覆写缓存块；收到 `.removed` 时**完全忽略**，保留已走过楼层的全部几何。
2. **用局部最近 `WorldAnchor` 映射入库**：入库每个 `MeshAnchor` 时，优先使用当前距它最近的已追踪 `AnchorNode` 计算当前帧的 `mapFromWorld` 矩阵，将顶点坐标转换到 Map Space 后再存入缓存。这样即便建图走到 3 楼，局部网格与 3 楼锚点的相对关系仍然精确。
3. **建图收尾主动补扫 `allAnchors`**：点击“结束扫描”前，主动遍历一次 `sceneReconstruction.allAnchors`，把增量流可能遗漏的当前存量静态网格全部合并进缓存。
4. **以真实三角面包围盒（AABB）替代锚点原点**：绝不使用 `meshAnchor.originFromAnchorTransform.translation` 作为块中心做空间索引或距离裁剪，而是基于变换后的真实顶点计算 `boundsMin / boundsMax`。

### 4.3 网格清洗、平面补洞与语义预处理（`MeshCleaner`）

实测经验表明，暗光石阶或光滑地砖下，`SceneReconstructionProvider` 容易出现**局部地面空洞、台阶圆滑倒角、把紧闭房门判为墙面**等问题。在将网格交给 `NavigationMeshResource` 烘焙前，执行 4 步自动化清洗：

1. **剔除干扰类别**：过滤掉 `MeshAnchor.MeshClassification == .ceiling`（天花板）以及高度高于当前楼层地面 `+2.3 m` 的悬浮噪点三角面（大幅降低体素化开销）。
2. **门洞处理策略**：
   - 扫描前界面提示用户：**“请尽量将需要导航进入的房门保持敞开”**；
   - 清洗阶段对明确分类为 `.door` 的竖直面片默认**剔除**（防止虚掩或关闭的门把房间 NavMesh 彻底封死成孤岛）。
3. **用 `PlaneDetectionProvider` 补洞**：
   - 将扫描期间收集到的、分类为 `.floor` 和 `.stairs` 的水平 `PlaneAnchor` 几何多边形，三角化后一并合入最终 `MeshDescriptor`；
   - 这能有效修补深色反光地板或暗光石阶上的局部 LiDAR 网格缺失。
4. **楼层自动聚类与可行走点采样**：
   - 统计所有法线朝上（`normal.y >= 0.88`）且分类为 `.floor`（或水平平面）的三角面高度 $Y$ 直方图（桶宽 `0.25 m`）；
   - 取面积最大的局部峰值（要求相邻峰值间距 `>= 2.2 m`）作为各楼层基准高度 `baseElevationY`，按从低到高自动编号为 `1楼、2楼、3楼`；
   - 对每一层，按 `0.5 m × 0.5 m` 水平体素网格对 `.floor` 面片中心去重抽样，剔除距离 `.wall`/家具面片 `< 0.45 m` 的贴边点，得到高质量的 `walkableSamples` 候选池。

### 4.4 沿途 POI 标注与楼梯断连兜底流程

* **沿途可选打标签**：建图期 HUD 侧边常驻一个超大按钮 **`+ 标记当前地点`**。用户走到 208 房门口或护理站时点一下，从预设高频养老院快捷词（`房间`、`护理站`、`餐厅`、`活动室`、`卫生间`、`医务室` + 数字键盘）一键保存，记录当前地面投影坐标与自动归属楼层，全程不超过 3 秒；不标任何点也不影响后续随机选点。
* **扫描轨迹自动提取楼梯线索**：建图期后台以 `5 Hz` 悄悄记录头显轨迹点 `(posInMap, timestamp)`。当轨迹连续出现竖直爬升/下降（`Δy >= 1.8 m` 且水平位移 `1.5～8.0 m`），自动记录该段楼梯的**下口位置、转角休息平台拐点、上口位置**作为候选 `StairOffMeshLink`。

---

## 5. 模块二：混合双层跨楼层寻路引擎（`MultiFloorNavigator`）

### 5.1 全局层：visionOS 27 原生 `NavigationMeshResource` 运行时烘焙

建图结束（或加载本地存盘地图）后，在后台异步任务中合并清洗后的全楼 `MeshDescriptor` 并烘焙原生 3D 导航网格：

```swift
import RealityKit

@MainActor
final class GlobalNavMeshEngine {
    let buildingRoot = Entity()
    private let agentEntity = Entity()
    private var controller: NavigationController?

    /// 针对养老院步行 + 走楼梯/无障碍坡道调优的体素参数
    static let nursingHomeConfig = NavigationMeshResource.Configuration(
        cellSize: 0.10,           // 水平体素精度 10 cm（平衡走廊窄门通过率与烘焙耗时）
        cellHeight: 0.08,         // 垂直体素精度 8 cm（精准分辨 15~18 cm 楼梯踏步与坡道）
        walkableSlopeAngle: 48.0, // 允许 48° 以内斜面（兼容 TSDF 圆滑后的 25°~40° 真实楼梯网格）
        characterHeight: 1.85,    // 人体净空高度 1.85 m
        walkableClimb: 0.35,      // 最大可跨高差 35 cm（覆盖标准楼梯台阶与微错差，同时拦截 70cm+ 桌椅）
        characterRadius: 0.42     // 人体肩宽安全膨胀半径 42 cm（防蹭墙、防擦碰扶手与餐桌角）
    )

    func bake(
        meshDescriptor: MeshDescriptor,
        offMeshConnections: [NavigationMeshResource.OffMeshConnection]
    ) async throws {
        let navMesh = await NavigationMeshResource(
            meshDescriptor: meshDescriptor,
            offMeshConnections: offMeshConnections,
            configuration: Self.nursingHomeConfig
        )

        buildingRoot.components.set(NavigationMeshComponent(navigationMeshes: [navMesh]))
        if agentEntity.parent == nil {
            agentEntity.components.set(NavigationComponent())
            buildingRoot.addChild(agentEntity)
        }
        controller = NavigationController(entity: agentEntity)
    }

    func computePath(
        from startInMap: SIMD3<Float>,
        to targetInMap: SIMD3<Float>
    ) async -> [NavigationMeshResource.PathNode]? {
        guard let controller else { return nil }
        return await controller.computePath(from: startInMap, to: targetInMap)
    }
}
```

> **为什么这套参数能解决真实 Vision Pro 楼梯问题？**
> 结合团队既有真机实测结论，Vision Pro 在暗光石阶上会把踏面圆滑成 `20°～36°` 的连续波浪斜面。`walkableSlopeAngle: 48.0` + `walkableClimb: 0.35` 让 RealityKit 底层体素化器**无论楼梯被重建成台阶状还是波浪斜面，都能连续成片纳入可行走区域**，彻底告别苛刻的水平法线门限（如 `normal.y >= 0.97`）导致的断连。

### 5.2 楼梯跨层连通性校验与 `OffMeshConnection` 兜底（`StairConnectivityChecker`）

烘焙完成后、宣布“建图成功”之前，系统自动执行**跨楼层连通性自检**：

1. 对每一对相邻楼层 `(floor_i, floor_{i+1})`，各取 3 个距离楼梯线索最近的 `walkableSamples` 试调 `computePath(from:to:)`。
2. **全部连通**：说明原生 3D NavMesh 已经靠真实楼梯网格自然打通上下楼，直接存盘进入就绪态。
3. **某两层之间返回 `nil`（断连）**：
   - **一级自动兜底**：取出建图轨迹自动提取的候选 `StairOffMeshLink`（楼梯下口 ↔ 上口），构造 `NavigationMeshResource.OffMeshConnection` 注入后重新烘焙并复测；
   - **二级手动兜底**：若因扫描漏走楼梯导致自动提取也失败，弹窗清晰提示用户：“检测到 1 楼与 2 楼楼梯通道未接通，请走到 1 楼楼梯口点击【标下口】，再上至 2 楼楼梯口点击【标上口】”，采集两个端点后生成 `OffMeshConnection` 并完成烘焙。

### 5.3 起点地面投影算法（`FloorProjector`）

`WorldTrackingProvider.queryDeviceAnchor(atTimestamp:)` 返回的是**用户眼睛高度**（离地约 `1.45～1.75 m`），直接拿眼高去查 NavMesh 会导致起点悬空失败。每次算路前必须执行两级地面投影：

1. **一级（物理 Raycast，最准确）**：将眼部坐标转到 Map Space 后，在 `buildingRoot` 下的静态建筑碰撞网格中沿 `(0, -1, 0)` 向下发射 `2.4 m` 射线，取距离眼部 `0.8～2.2 m` 之间的第一个命中点高度作为 `startInMap.y`。
2. **二级（楼层基准兜底）**：若向下射线恰好落入网格空洞未命中，则匹配 `manifest.floors` 中满足 `eyeY - floor.baseElevationY ∈ [0.8, 2.2]` 的楼层，取 `floor.baseElevationY` 作为 `startInMap.y`（若正在楼梯中段，则取 `eyeY - 1.55`）。

### 5.4 一键随机选点算法（`RandomDestinationSampler`）

支持三种筛选模式，均保证**选出来的点一定能走到、不会原地打转**：

| 模式 | 候选集筛选规则 | 距离与校验规则 |
| --- | --- | --- |
| **全楼随机** | 全部 `manifest.walkableSamples` | 与起点欧氏距离 `>= 4.0 m` |
| **仅跨楼层随机** | `sample.floorID != currentFloorID` | 自动排除当前所在楼层 |
| **仅本层随机** | `sample.floorID == currentFloorID` | 与起点水平距离 `>= 3.5 m` |

**连通性保障重试逻辑**：从筛选后的候选池洗牌抽样，最多尝试 `8` 次调用 `computePath(from: startInMap, to: candidate)`；只要返回非空且节点数 `>= 2`，立即锁定该目标并开启导航（同时计算目标楼层号及预计步行米数显示在 HUD 上）。

### 5.5 局部 5 m 动态避障与偏航重算层（`LocalDynamicObstacleEngine`）

原生 `NavigationMeshResource` 表达的是**静态建筑地图**；真实养老院走廊行走时，随时可能出现扫描时不在场的**轮椅、送餐车、护理推车或迎面行人**。采用**三层递进策略**处理动态障碍与偏航，避免昂贵的整楼重烘焙：

1. **实时动态障碍检测（每 `0.3 s` 执行，仅限身前 `5.0 m`）**：
   - 将当前全局规划路径前方 `0.5～4.5 m` 内的采样点映射到实时世界空间；
   - 检查最新的实时 `MeshAnchor`（剔除高度 `< 地面 + 0.15 m` 和 `> 地面 + 1.9 m` 的面片，以及已属于静态建筑的地面/天花板）是否侵入当前路径半径 `0.38 m` 圆柱通道内。
2. **局部 6 m × 6 m 占据栅格 A* 绕行（耗时 `< 1 ms`）**：
   - 一旦前方平地走廊路径被临时障碍占据，且障碍后方 `1.5～4.5 m` 处存在未受阻的**主路径重连点（Rejoin Point）**；
   - 以用户当前脚下为中心构建 `6 m × 6 m`、`0.10 m` 分辨率（`60 × 60`）局部二维占据栅格，将静态墙体 + 实时新障碍按 `0.42 m` 膨胀，运行轻量 A* 算出绕行折线并平滑拼接回全局主路径。
   - **安全约束**：楼梯段**禁止自动横向绕障**（楼梯窄且危险），楼梯上遇到行人/障碍物时直接语音+文字提示：“楼梯前方有障碍，请暂停让行”。
3. **通道完全阻断与偏航重算**：
   - 若局部 A* 无解（例如整条走廊被大型护理车彻底堵死）：暂停前方被堵路段光带，HUD 与语音提示“前方通道受阻，请确认通行或换路”，若用户绕行其他通道导致偏离原路径超过 `1.2 m`（持续 `0.8 s` 防抖），自动以当前新位置调用 `GlobalNavMeshEngine.computePath` 重新规划到达终点的最优全局路径（若有另一侧楼梯/走廊会自动切过去）。

### 5.6 跨楼层路径后处理与分段标注（`PathPostProcessor`）

拿到 `NavigationController.computePath` 返回的 `[NavigationMeshResource.PathNode]` 后，不直接生硬连折线，先做三步后处理：

1. **折线重采样与平滑**：对平地拐角做轻量圆角平滑（或受约束 Catmull-Rom 样条，确保平滑后的新点不会切进墙角碰撞体），按 `0.35 m` 间距均匀重采样路径点。
2. **平地 / 楼梯段自动打标**：
   - 若该段源自 `node.category == .offMeshConnection`，展开对应的 `StairOffMeshLink.midWaypointsInMap` 并整段标为 `.stairsUp` 或 `.stairsDown`；
   - 否则计算连续 `0.8 m` 窗口内的竖直坡度 `|Δy / Δxz|`：大于 `0.20`（或穿过 `.stairs` 网格包围盒）即标为 `.stairsUp` / `.stairsDown`，其余标为 `.flat`。
3. **拐点事件提取**：提前提取所有转向角 `> 40°` 的走廊拐点、楼梯入口点与楼梯出口点，用于驱动语音提前播报（如“前方 3 米右转进入楼梯，请上行至 2 楼”）。

---

## 6. 模块三：分场景安全 AR 渲染与适老化交互

### 6.1 真实空间遮挡层（消除跨楼层“穿墙透视”）

跨楼层导航最致命的视觉错乱是：**人在 1 楼，但 2 楼的发光路线透过天花板悬在头顶**，或者**墙后面的路线浮在眼前白墙上**。

* **实现方式**：在加载地图时，用缓存的 `.wall` 和 `.floor` 网格生成一份低多边形简化版实体，挂在 `buildingRoot` 下并赋予 **`OcclusionMaterial()`**（visionOS 26/27 亦支持结合 `EnvironmentBlendingComponent` 增强深度混合）。
* **距离与楼层双重裁剪**：除物理遮挡外，渲染器只绘制**沿路径前方 `12 m` 以内**以及**当前楼层与即将进入的相邻楼梯段**的引导元素，既避免视觉过载，又节省 GPU 渲染开销。

### 6.2 分场景路径视觉规范（`NavigationPathRenderer`）

| 行进场景 | 视觉形态 | 高度与位置 | 色彩与动态效果 | 安全考量 |
| --- | --- | --- | --- | --- |
| **平地走廊（`.flat`）** | 贴地半透明发光引导带 + 等距流动方向箭头（间距 `0.8 m`） | 悬浮于地面上方 `0.08 m` | 高对比青蓝色 / 暖绿色（透明度 `0.55～0.70`），沿前进方向缓速流动 | 保持半透明，绝不遮挡地面积水、门槛或地上小物件 |
| **楼梯段（`.stairsUp` / `.stairsDown`）** | **自动隐藏踏面地面线**，切换为：① 贴近扶手一侧的细长流动光带；② 腰胸高度悬浮指向箭头（上行微仰、下行微俯） | 光带距踏面外侧扶手方向偏移并抬高 `0.85 m`；悬浮箭头距踏面 `+1.0 m` | 醒目琥珀黄 / 柔和橙色，流动速度放缓 | **绝对不覆盖脚下每一级台阶前缘**，保证佩戴者通过透视画面清晰落脚 |
| **局部绕障段（`.localDetour`）** | 虚线光点 + 柔和警示环 | 地面上方 `0.08 m` | 浅橙黄色虚线 | 视觉区分“临时绕行”与“常规主路径” |
| **终点标识（`target`）** | 地面呼吸光环 + 悬浮大字楼层/名称浮标（高度 `+1.5 m`） | 锚定在终点位置 | 翠绿色呼吸灯效 | 距终点 `<= 0.8 m` 且高差 `<= 0.6 m` 触发到达反馈 |

### 6.3 适老化 HUD 面板与中文语音播报（`VoiceGuideService`）

针对养老院环境，UI 与语音设计遵循**“大字、高对比、低操作层级、单屏不超过 3 项信息”**原则：

1. **主控窗口（建图 & 选点）**：
   - 超大圆角卡片按钮（最小点击热区 `>= 80 pt`），深底亮字高对比配色；
   - 导航首页直接呈现两个核心区：顶部 **【一键随机导航】**（带 `全楼 / 跨楼层 / 本层` 三选一分段开关）+ 下方 **按楼层 Tab 分组的 POI 大字卡片列表**。
2. **导航期舒适视野 HUD（轻量化弱跟随）**：
   - 固定在视野偏上方或偏下沿边缘（不挡正前方路面），实时仅展示：
     - **大号方向箭头 + 关键动作**（如 `↑ 前方直行 8 米` / `↗ 前方 3 米上楼梯至 2 楼`）；
     - **目标名称与剩余总距离**（如 `前往：2楼 208房间 · 约 24 米`）；
     - **醒目安全提醒条**（仅在楼梯、障碍或追踪受限时出现，如 `请扶好扶手，留意脚下台阶`）。
3. **中文语音播报（`AVSpeechSynthesizer`）**：
   - 语速略放慢（`rate = 0.45`），清晰温和，支持**按节点 ID 去重 + 最短 `4 s` 播报冷却防刷屏**；
   - 关键触发时机：开始导航（播报起点楼层与目标楼层）、转弯前 `3 m`、进楼梯前 `3 m`、登上新楼层确认、偏航重算、前方遇障暂停、抵达目的地。

### 6.4 自定义视觉资产与动效扩展预留（箭头效果 / USDZ 模型 / 终点到达效果）

为方便后续独立迭代视觉美术与交互动效而不改动底层寻路与状态机，渲染层通过**统一视觉资产协议**将“路径排布与触发时机”与“具体视觉表现”彻底解耦：`NavigationPathRenderer` 只负责算出每个引导点的 3D 坐标、前进方向、路段类型（平地 / 上楼 / 下楼 / 绕障）以及到达信号；**箭头动效、`.usdz` 3D 模型和终点到达特效均在下方预留插槽中自由替换实现**。

#### 6.4.1 预留扩展协议接口（`VisualAssetProtocol.swift`）

```swift
import RealityKit
import simd

enum PathVisualKind {
    case flatCorridor     // 平地走廊
    case stairsUp         // 上楼梯段
    case stairsDown       // 下楼梯段
    case localDetour      // 局部动态绕障段
}

/// 自定义视觉资产与动效统一插槽协议（默认可先用简易几何体占位，后续直接替换为自研实现）
@MainActor
protocol NavigationVisualAssetProvider: AnyObject {
    /// 启动阶段异步预加载所有 .usdz 模板模型，避免导航中动态加载导致掉帧
    func preloadAssets() async throws

    /// 1. 获取单个引导箭头实体（建议内部从预加载的 USDZ 模板 clone 复用）
    func makeArrowEntity(for kind: PathVisualKind) -> Entity

    /// 2. 每帧/定时驱动箭头动效（如逐个波浪高亮、发光脉冲、轻浮动、着色器相位推进）
    func updateArrowAnimation(
        entity: Entity,
        indexInPath: Int,
        totalCount: Int,
        elapsedTime: TimeInterval,
        kind: PathVisualKind
    )

    /// 3. 创建终点常驻标示实体（导航途中即可在终点处看到的 3D 模型/浮标）
    func makeDestinationMarkerEntity(targetName: String, floorLabel: String) -> Entity

    /// 4. 触发终点到达效果（由 NavigationCoordinator 在进入 Arrived 状态瞬间回调）
    /// - Parameters:
    ///   - positionInMap: 终点在 buildingRoot 局部坐标系中的地面落点
    ///   - parent: buildingRoot 实体容器
    ///   - targetName: 目标名称（如 "2楼 208房间"）
    func playArrivalEffect(at positionInMap: SIMD3<Float>, in parent: Entity, targetName: String)

    /// 5. 清理/重置到达特效（开始下一次导航或取消导航时调用）
    func clearArrivalEffect()
}
```

#### 6.4.2 Reality Composer Pro（`.rkassets`）资产与动效联调预留

相比单纯导入静态 `.usdz`，推荐将**发光流动材质、粒子系统、时间轴到达动画与空间音效**直接在 **Reality Composer Pro（RCP 3）** 中可视化制作，统一放入 `Packages/RealityKitContent/.../RealityKitContent.rkassets/`，再通过 `realityKitContentBundle` 接入 `NavigationVisualAssetProvider`：

1. **Prefab 场景加载与复用**：
   - 在 RCP 中将平地箭头、楼梯箭头、终点地标、到达特效分别做成独立 `.usda` 场景/预制体，在 `preloadAssets()` 中通过 `try await Entity(named: "Prefabs/FlatArrow", in: realityKitContentBundle)` 预加载为模板，运行时 `clone(recursive: true)` 复用。
2. **ShaderGraph 材质参数驱动（免手写 Metal）**：
   - 在 RCP ShaderGraph 中为箭头材质暴露自定义输入参数（如 `FlowPhase: Float`、`HighlightWeight: Float`、`TintColor: Color3f`、`Opacity: Float`）；
   - Swift 端在 `updateArrowAnimation(...)` 中只需读取实体的 `ShaderGraphMaterial`，调用 `try material.setParameter(name: "FlowPhase", value: .float(phase))` 即可驱动整条路径的波浪流动发光。
3. **Timeline / Behaviors / Script Graph 到达触发**：
   - 在 RCP 中直接编排终点到达时间轴（如光环扩散 + 标志旋转上浮 + `ParticleEmitterComponent` 粒子礼花 + 空间音效播放），并绑定一个 `Notification` 触发器（约定标识符例如 `"OnNavigationArrived"`）；
   - Swift 端在 `playArrivalEffect(...)` 中向对应 Scene 发送 `RealityKit.NotificationTrigger`（或直接播放 `entity.availableAnimations` / 切换 RCP 3 Animation Graph 状态），即可零手写动画曲线完成复杂到达演出。

#### 6.4.3 自定义 `.usdz` 模型导入与制作规范（防朝向错乱与掉帧）

无论是在 Reality Composer Pro 中装配还是从 Blender / Cinema 4D 导出 `.usdz`，建议统一遵循以下基准，确保放进去即可严丝合缝对齐路径：

* **统一朝向**：模型正前方（箭头尖端）统一指向 **`-Z` 轴**（与 RealityKit `look(at:from:relativeTo:)` 默认前向一致），正上方为 **`+Y` 轴**。
* **锚点（Pivot）基准**：
  * 平地箭头、终点底座模型：Pivot 设在**底部几何中心 `(0, 0, 0)`**，便于直接按地面高度 `y + offset` 贴合放置；
  * 楼梯腰胸悬浮箭头：Pivot 设在**模型中心**，便于按坡度俯仰旋转。
* **真实物理比例**：严格按 `1 unit = 1 meter` 导出（建议平地箭头长 `0.35～0.45 m`、宽 `0.25～0.35 m`；终点标志整体高度 `0.8～1.6 m`）。
* **性能与楼梯安全红线**：
  * 路径箭头会被高频复用（同时显示约 `10～20` 个），单个箭头模型建议控制在 **`<= 2,000` 三角面**，在 `preloadAssets()` 中一次性异步加载后缓存模板，再通过 `template.clone(recursive: true)` 配合对象池复用；
  * 楼梯段使用的模型材质应保持柔和半透明，避免强高光或厚重实底挡住脚下台阶边缘。

#### 6.4.4 后续自研设计填写区（TODO 占位）

> 以下四个模块预留给你后续直接补充具体的视觉设计方案、RCP 配置、参数与资产路径，核心文档其他章节无需改动。

##### `[预留位 A]` 箭头效果设计（`CustomArrowEffect.swift`）
- **视觉形态与材质**：`<!-- TODO: 填写平地箭头 / 楼梯箭头 / 绕障箭头的自定义材质、ShaderGraph 发光、颜色渐变或半透明方案 -->`
- **动态引导效果**：`<!-- TODO: 填写流动波浪频率、依次点亮相位差、接近用户自动淡出距离、转向处过渡动效等 -->`
- **自定义参数表**：`<!-- TODO: 间距、抬升高度、缩放比例、流动速度等可调参数 -->`

##### `[预留位 B]` USDZ 模型资产清单（`Resources/VisualAssets/` 或导入 RCP）

| 逻辑槽位 | 建议文件名（待替换） | 适用场景 | 目标物理尺寸 | 内置动画 / 备注 |
| --- | --- | --- | --- | --- |
| 平地导航箭头 | `flat_arrow.usdz`（TODO） | `.flatCorridor` | `待定（如 0.4m × 0.3m）` | `<!-- TODO: 填写模型来源、材质/骨骼动画说明 -->` |
| 楼梯导航箭头 | `stair_arrow.usdz`（TODO） | `.stairsUp` / `.stairsDown` | `待定` | `<!-- TODO: 填写上下楼差异化表现或侧边光带模型 -->` |
| 绕障提示标记 | `detour_marker.usdz`（TODO） | `.localDetour` | `待定` | `<!-- TODO: 填写临时绕行路径造型 -->` |
| 终点常驻地标 | `destination_marker.usdz`（TODO） | `Navigating` 终点位置 | `待定（如高 1.2m）` | `<!-- TODO: 填写终点旋转/悬浮模型或门牌浮标 -->` |
| 到达特效模型 | `arrival_effect.usdz`（TODO） | `Arrived` 状态触发 | `待定` | `<!-- TODO: 填写到达瞬间的 3D 动效资产（可选） -->` |

##### `[预留位 C]` 终点到达效果设计（`CustomArrivalEffect.swift`）
- **触发条件**（已由主状态机接入）：默认距终点水平 `<= 0.8 m` 且垂直高差 `<= 0.6 m` 时回调 `playArrivalEffect(...)`（阈值可在 `NavigationCoordinator` 中调整）。
- **3D 视觉与动画效果**：`<!-- TODO: 填写到达后的地面扩散波纹 / USDZ 展开动画 / ParticleEmitterComponent 粒子礼花 / 光柱消散等设计 -->`
- **音效与多模态联动**：`<!-- TODO: 填写自定义空间提示音（AudioFileResource）、语音结束语及到达卡片弹出节奏 -->`
- **停留与清理时机**：`<!-- TODO: 填写特效持续时长（如 3~5 秒自动淡出，或等用户点击“选择下一地点”时调用 clearArrivalEffect()） -->`

##### `[预留位 D]` Reality Composer Pro 专属配置清单（`RealityKitContent.rkassets`）

| RCP 资产类型 | 场景 / 资产路径（待替换） | 暴露给 Swift 的参数 / 触发器名 | 用途说明 |
| --- | --- | --- | --- |
| Prefab 预制体 | `Prefabs/FlatArrow.usda`（TODO） | 根节点名 / `ShaderGraphMaterial` | `<!-- TODO: 平地箭头预制体结构与节点层级说明 -->` |
| Prefab 预制体 | `Prefabs/StairArrow.usda`（TODO） | 根节点名 / `ShaderGraphMaterial` | `<!-- TODO: 楼梯段安全悬浮箭头/侧边光带预制体说明 -->` |
| ShaderGraph 材质 | `Materials/ArrowFlowMat`（TODO） | `FlowPhase` / `TintColor` / `Opacity`（待定） | `<!-- TODO: 填写 ShaderGraph 节点思路与公开输入参数名 -->` |
| 到达时间轴 / Behavior | `Prefabs/ArrivalEffect.usda`（TODO） | Notification: `OnNavigationArrived`（待定） | `<!-- TODO: 填写 Timeline 轨道内容、粒子发射器与动画时长 -->` |
| 粒子与空间音效 | `Particles/...` · `Audio/...`（TODO） | `ParticleEmitterComponent` / `AudioFileResource` | `<!-- TODO: 填写粒子发射参数与空间音效配置 -->` |

---

## 7. 真机已知高危坑点与专项防护清单

结合 Apple Vision Pro 物理传感器特性与跨楼梯真机实测经验，研发阶段必须重点防住以下 **8 个高危坑点**：

| 序号 | 已知坑点 | 根因分析 | 本方案的专项工程对策 |
| --- | --- | --- | --- |
| **1** | **暗光石阶 LiDAR 网格圆滑成斜面，楼梯断路** | TSDF 体素（3～5 cm）+ 网格简化会把深色反光台阶圆滑成 `20°～36°` 斜面，若做严苛水平过滤会导致楼梯全空 | ① 原生 NavMesh 配置 `walkableSlopeAngle: 48°`、`walkableClimb: 0.35m` 直接兼容斜面；② 合并 `PlaneDetectionProvider` 的 `.stairs` 平面补洞；③ 连通校验不通过时启用 `OffMeshConnection` 自动/手动兜底 |
| **2** | **走上 2 楼后，1 楼已扫网格全部消失** | `SceneReconstructionProvider` 会对远离用户 >5 m 的 `MeshAnchor` 触发 `.removed` 自动释放 | 建图期**忽略 `.removed`** 持久化缓存全楼 `MeshChunk`；收尾前额外遍历 `allAnchors` 补齐存量静态块 |
| **3** | **按 `MeshAnchor` 原点判距离误删脚下网格** | `MeshAnchor.originFromAnchorTransform.translation` 经常偏离实际三角面质心数米 | 空间索引与包围盒一律基于变换后的**真实三角面顶点**计算 `boundsMin/boundsMax` |
| **4** | **紧闭的房间门把 NavMesh 封成死胡同** | 扫描时关着门会被建成竖直实墙 | 扫描提示保持房门敞开；清洗器自动过滤明确分类为 `.door` 的三角面 |
| **5** | **跨重启后重定位慢或走廊末端偏移穿墙** | 养老院走廊纹理重复、单原点累计偏航误差（偏 `2°` 走 `40 m` 即偏 `1.4 m`） | 采用 **8～10 m 间距 + 楼梯口密集 `WorldAnchor` 锚点链**；导航期按最近已追踪锚点持续 SLERP 平滑对齐 |
| **6** | **起点直接用 `DeviceAnchor` 导致算路失败** | `DeviceAnchor` 位于眼高（离地 `~1.6 m`），不在 NavMesh 表面上 | 算路前强制经过 `FloorProjector` 向下 Raycast 投影到脚下地面，失败时回退楼层基准高度 |
| **7** | **烘焙或网格转换阻塞 90 Hz 主渲染线程** | 数十万三角面合并、NavMesh 烘焙及 `OcclusionMaterial` 生成耗时较重 | 全程置于 Swift Concurrency 后台 `Task.detached` 执行；动态障碍检测节流在 `3 Hz`，绝不阻塞主线程 |
| **8** | **透明玻璃门、细金属拐杖、反光积水漏检** | LiDAR 物理传感器固有盲区，无法为全透明/极细物体稳定生成网格 | 永不在 UI 中宣称“前方绝对安全可盲走”；保持 `.mixed` 透视清晰、楼梯绝不遮挡台阶边缘，并保留安全语音提醒 |

---

## 8. 离线可测性、分阶段开发里程碑与真机验收标准

### 8.1 离线仿真与单元测试策略（无需每次上真机）

延续高工程可测性原则，通过 `SpatialTrackingProtocol` 隔离 ARKit 硬件接口，在 Mac 端用 XCTest 即可覆盖 80% 核心逻辑：

* **合成测试场景（`SimulatedBuildingSensing`）**：代码构造一个标准的 **3 层双跑折返楼梯养老院几何场景**（含走廊、房间门口、桌椅障碍、圆滑成 `32°` 斜面的楼梯以及人为注入的 `15 cm` 走廊漂移和随机临时推车障碍）。
* **自动化测试矩阵**：
  1. `MeshCleanerTests`：验证 `.ceiling`/`.door` 剔除、平面补洞、3 层高度自动聚类准确性；
  2. `AnchorChainRelocalizerTests`：验证从 1F/2F/3F 任意锚点启动时的矩阵还原误差 `< 1 mm`，以及两锚点切换时的平滑插值与滞回防抖；
  3. `RandomDestinationSamplerTests`：验证全楼 / 仅跨层 / 仅本层随机选点的 100% 合法性与连通性；
  4. `LocalDynamicObstacleTests`：验证走廊突然出现障碍物时的局部 6m×6m 绕行路径生成与楼梯段禁止绕行拦截；
  5. `PathPostProcessorTests`：验证平地段与楼梯段自动切分准确率及转弯语音触发距离。

### 8.2 分阶段研发里程碑

| 阶段 | 核心交付目标 | 关键验证动作 |
| --- | --- | --- |
| **M1：单层建图与原生 NavMesh 跑通**（第 1 周） | 跑通 `ARKitSession` 网格反裁剪采集、`MeshCleaner` 清洗、visionOS 27 `NavigationMeshResource` 烘焙、单层随机选点 + 平地发光箭头渲染与墙体遮挡 | 在单个楼层（含多个房间与桌椅）走一遍后，原地随机选 5 次目标均能绕开家具正确导航 |
| **M2：跨 2～3 层楼梯连续建图与安全引导**（第 2 周） | 加入楼层高度聚类、楼梯连通性自检与 `OffMeshConnection` 兜底、平地/楼梯分段安全渲染切换（扶手侧边光带 + 腰胸悬浮箭头）及中文语音播报 | 连续走完 2～3 层楼梯后，1F 随机选 3F 点、3F 随机选 1F 点均能生成连贯跨层路径，上下楼梯台阶边缘清晰无遮挡 |
| **M3：锚点链持久化与跨重启任意位置重定位**（第 3 周） | 完成 `BuildingMapStore` 二进制+JSON 存盘、局部 `WorldAnchor` 锚点链布设、跨重启任意楼层环视重定位、行走期平滑纠偏、POI 沿途标注与大字体卡片 UI | 扫完杀掉 App（甚至隔天）在 2 楼或 3 楼任意位置重新打开，5 秒内成功对齐地图并直接发起跨层导航 |
| **M4：身前 5 m 动态避障与适老化打磨**（第 4 周） | 接入 `LocalDynamicObstacleEngine` 局部动态绕行、偏航自动重算、重定位超时兜底引导、调试覆盖层与真机全量回归 | 导航中人为在走廊放置轮椅/椅子能自动局部绕开；主动走错方向 1.5 m 能平滑重规划新路线 |

### 8.3 真机量化验收指标（2～3 层养老院实测）

| 验收维度 | 目标验收指标 |
| --- | --- |
| **建图覆盖与存盘速度** | 2～3 层（约 `500～800 m²`）正常步速步行一次完成扫描；结束建图到 NavMesh 烘焙 + 存盘完成总耗时 `<= 8 s` |
| **跨重启加载与重定位** | 冷启动加载本地地图 `< 0.5 s`；在已扫描任意楼层轻缓环视后，`<= 5 s` 内命中局部 `WorldAnchor` 完成对齐（成功率 `>= 90%`） |
| **跨楼层空间精度** | 从 1 楼走楼梯至 2～3 楼并折返，平地走廊引导带横向偏移 `<= 25 cm`，无明显穿墙或跨层透视错位 |
| **算路与重规划响应** | 一键随机选点 / POI 选点单次 `computePath` 延迟 `< 150 ms`；偏航 `> 1.2 m` 后 `<= 1.0 s` 内完成重规划更新 |
| **楼梯与运行安全** | 全程稳定维持高帧率无明显掉帧；所有楼梯段 100% 切换为非踏面遮挡引导模式；语音播报清晰无重复刷屏 |

---

## 9. 二期架构演进预留（本期仅留接口，不实现）

为了确保本原型验证成功后，能平滑升级到更大型的商业化养老院场景，在数据结构和协议层预留以下 3 个扩展插槽：

1. **大空间防漂移 & 多机共享插槽**：在 `AnchorNode` 中预留可选的 `visualLandmarkID: String?` 字段。未来若扩展至 4～6 层超长白墙走廊或“一台建图、多台 Vision Pro 共享”，只需在每层楼梯口增加楼层导视牌（`ImageTrackingProvider`）或企业级二维码（`BarcodeDetectionProvider`），将其接入 `AnchorChainRelocalizer` 作为高优先级基准锚点即可，寻路与渲染层零改动。
2. **电梯跨层扩展插槽**：`StairOffMeshLink` 的拓扑抽象未来可泛化为 `VerticalPortalLink`（增加 `.elevator` 枚举），只需在 `NavigationCoordinator` 中增加“进入电梯挂起 SLAM → 出电梯重新对齐楼层”过渡状态即可接入电梯场景。
3. **无障碍轮椅模式切换**：在 `GlobalNavMeshEngine` 中只需预烘焙或按需切换 `characterRadius = 0.65` + 坡道优先权重，即可支持轮椅/护理推车宽通道导航。
