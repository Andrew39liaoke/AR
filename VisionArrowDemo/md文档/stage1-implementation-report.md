# 阶段 1 实现与验证记录

日期：2026-11-07。依据根目录《VisionArrowDemo 阶段 1》开发文档 v2.1。

本次实现了双入口、路线定义持久化、ARKit 恢复事件接入、局部导航和地面降级、日志及自动化测试。真实空间恢复仍待 Vision Pro 验收；不能以保存文件或合成测试替代真实跨进程恢复。

## 工作区与基线

- 开发分支：`fix/stage1-route-persistence`。
- 开始时工作区已有 Swift 改动，基于这些内容继续开发，没有重置用户改动。
- 修改前六个 Swift 文件、工程、scheme 和 README 的副本保留在 `/private/tmp/visionarrow-stage1-before/`。
- 阶段 1 首轮实现没有修改 `App.swift`，已与上述副本逐字比较并保留其已有改动。后续构建号 8 为“返回主页”入口添加了可复用的主页窗口标识，见后面的追加记录。
- 未采集原版真机 20–30 米走廊基线，未把静态推断描述为已复现故障；待在现场补做。

## 逐文件实现

| 文件 | 主要改动、目的及影响 |
|---|---|
| `RouteModel.swift` | 注入 `TrackingSource`、时钟和存储。实现 `chooseMode/loadRoute/saveRoute/relocalize`；将 `stopTracking/clearRoute/deleteSavedRoute` 分离。以 `candidatePosition/segment` 检查当前批次、追踪状态、段长；统一坐标失效、试走生命周期、10 Hz 位置刷新与约 5 Hz 日志。设备短暂失追也会中止当前试走，属于明确的保守策略。重新定位重置目标至起始段。 |
| `WorldTrackingService.swift` | 每次启动创建新 session/provider，先订阅再运行，接收系统恢复的 UUID 与位姿；将 ARKit 更新转换为值类型，拒绝旧任务回调。单次设备查询返回位置及原因。停止不删除世界锚点。首次授权未决定不按拒绝处理。 |
| `NavigationTypes.swift` | 提取状态、可注入协议、配置、平面范围、备用参考和纯布局计算。固定采样身份由端点 UUID 与下标构成。默认只处理当前段和下一段；每个位置优先检测地面，再使用限定范围备用高度。 |
| `RouteStore.swift` | actor 串行读写、原子保存 `route.json`；仅持久化路线语义、锚点 UUID、段长和次数。添加锚点前记录草稿归属，永久删除前落盘删除意图，失败后重试；已保存锚点有独立保护。文件损坏明确报错，当前采用整库读取失败策略，不悄悄忽略损坏路线。 |
| `NavigationTestRecorder.swift` | actor 写 JSONL、原子摘要、历史读取及导出。摘要含应用/系统/构建版本，commit 未注入时为 `unknown`。导出固定当前进程事件序号截止点；文件名含路线与试走编号。异常退出的 running 摘要在下次读取时标为 interrupted。 |
| `RouteRenderer.swift` | 消费与测试共用的布局结果，复用实体，按可用箭头逐个启用；标记仅显示当前及下一段附近。停止、失效或到达后关闭相应实体。可见计数代表程序启用的箭头，不代表用户视野内无遮挡的像素数量。 |
| `ControlWindow.swift` | 并列双入口、空列表/读取错误、名称保存、列表加载、缺失起始点提示、重新定位、永久删除确认、草稿切换决策；新增范围校准、调试、历史及导出分享。主窗口和空间面板共用模型。 |
| `NavigationImmersiveView.swift` | 保留 `.mixed`/RealityView/头部面板，读取 `renderTick` 使设备移动触发更新；重复停止幂等。 |
| `App.swift` | 首轮实现未修改；构建号 8 为主页窗口添加固定标识与值，供面板打开或聚焦主页，保留窗口与混合沉浸空间结构。 |
| `VisionArrowDemoTests.swift` | hosted XCTest target，假设备、事件、时钟及临时目录，生产和测试共用状态处理、存储、布局与渲染器。 |
| `project.pbxproj` / scheme | 注册新增源文件与测试 target，启用 Debug testability；构建号从 3 调整为 4。 |
| `README.md` | 更新实际入口、持久化与退出行为、数据目录、测试命令和能力限制。 |

## 验证环境与结果

- Xcode 26.3（17C529），visionOS / Simulator SDK 26.2，最低部署版本保留 2.0。
- 首轮 34 项、第二轮 39 项 XCTest 均通过，0 失败。
- 最终全量 **42 项 XCTest 通过，0 失败**（2026-11-07 19:16，执行约 1.6 秒，不含构建和模拟器启动）；最终 visionOS 真机目标 **BUILD SUCCEEDED**（无签名，仅编译链接），模拟器测试目标 **TEST SUCCEEDED**。
- 测试使用 Apple Vision Pro / visionOS 26.2 模拟器宿主，ARKit 输入全部由假来源注入。
- AppIntents 元数据工具提示未依赖 AppIntents，属于本项目未使用该功能的构建提示。
- 2026-11-07 完成代码验证时尚未安装真机；2026-11-08 已完成以下真机部署。真实跨进程恢复、现场漂移/地面精度、头显内视觉与手势操作仍未验收。

可重复命令见 README。当前机器的最终测试结果包为 `/private/tmp/visionarrow-tests-final.xcresult`，日志为 `/private/tmp/visionarrow-tests-final.log`；设备构建日志为 `/private/tmp/visionarrow-device-final.log`。这些位于临时目录，不纳入项目源码。

## 与 T01–T50 的对应关系

下表的“覆盖”均指合成输入/文件测试，不等于相同真机场景已经通过。测试名称为 `VisionArrowDemoTests` 中 `test` 后的名称，部分行概括多个函数。

| 文档用例 | 自动化证据及尚待补充的验证 |
|---|---|
| T01 / T11 / T12 | `RemoteAnchorSilenceUntrackedAndRemovedDoNotGateLocalSegment`：三个独立 P5→P6 基线分别注入无更新、明确失追、移除。T01 单独不能证明原全局耦合问题已修复。 |
| T02 / T13 / T14 | `EitherCurrentEndpointRemovalStopsArrowsAndProgress`、`LocalUntrackedRecoveryUsesNewValidObservation`、`PendingAnchorCannotStart`，另测 NaN 位姿。 |
| T03 | `DeviceLossLatchesUntilExplicitRelocalization`、`DeviceLossInvalidatesMarkingReturningAndArrivedPhases`、`StartupNilDoesNotRepeatedlyInvalidateEpoch`，覆盖导航及其他活动阶段。 |
| T04 / T05 / T15 / T23 / T24 / T31 | 限定备用范围、无地面启动与恢复、12 个候选显示 10 个、混合真实/备用/缺失计数；实际平面识别精度待真机。 |
| T06 / T27 / T28 | `LongSegmentWindowFollowsMovementWithoutAnchorChanges`（100 米合成段移动到 60 米）、`CornerPreviewAndFixedSampling`（距转点 0.2 米、身份与位置固定）。 |
| T07 / T09 | `OffRouteHysteresisAndRecovery`、`ProviderAndAuthorizationFailuresPause`；现场偏航提示和权限交互待真机。 |
| T08 / T17 / T40 | 草稿撤销/清空、保存锚点保护、`DuplicateStopHasOneAbortedSummary`、渲染器失效后实体关闭。系统窗口关闭与反复进入空间的 UI 流程待现场。 |
| T10 / T22 / T26 / T32 | `FallbackGeometryAndCoordinateInvalidation`、来源移除、高度冲突测试；人工异常触发有效。没有自动重新定心事件识别。 |
| T16 / T18 / T42 | `RepeatAndCrossSessionTrialNumbers`：完成 5 次合成试走，新模型/新 appRunID 读同一存储后第 6 次；每次有不同 runID。这不是结束真实应用进程的证据。 |
| T19 | 位姿更新、不同 epoch 失效和 JSONL 导出测试覆盖核心路径；原始更新的完整事件顺序与接收延迟仍需现场日志检查。 |
| T20 | 导出解析、固定截止点、不可写目录、running→interrupted、`BoundedLogOverflowIsReportedWithoutBlockingNavigation`；丢弃计数写入摘要，不伪装空间错误。 |
| T21 | `OldTaskCallbackCannotPolluteNewSession`；生产 adapter 同时检查 generation 和任务取消。反复启动/停止的 ARKit 实际调度仍需真机压力测试。 |
| T25 | 无地面/未确认禁止校准、`CalibrationRejectsUnstableSourceAndClearRemovesReference` 检查高度不稳定与清空；稳定窗口默认 1 秒，合成测试可缩短。 |
| T29 / T30 | `NextSegmentUnavailableDoesNotHideCurrentOrSkipTarget`、`NoCandidatesDistinctFromMissingFloorAndNotEvaluated`。 |
| T33 / T34 | 保存文件、正常退出不删锚点、`NewSessionRestoresIDsUsingChangedWorldOrigin` 注入整体平移/旋转。T33 的真实退出进程与系统锚点恢复未执行。 |
| T35 / T36 / T37 / T38 / T39 | 无匹配、仅恢复首段、早到事件缓存、只恢复起点超时、错误场景不创建替代锚点；超时不删除路线。 |
| T41 / T44 | `DeletionRetrySurvivesRestartAndProtectsOtherRoute`、失效后新观测恢复、旧回调拒绝；真正系统锚点缺失时的 SDK 删除错误需真机检查。 |
| T43 | 文件损坏、不可写位置、锚点添加失败不能保存。原子写与归属日志已实现；写入瞬间杀进程尚未专门故障注入。 |
| T45 / T46 | 双入口与空列表/读取错误已实现；读取失败有文件测试。首页视觉、手势和空列表切换尚未运行 UI 自动化。 |
| T47 / T48 / T49 | `ModeSwitchRequiresDraftDecisionAndDoesNotOverwriteSavedRoute`、`TemporaryRouteIsNotInSavedLibrary`；模式与数据隔离有单元测试，保存/放弃/取消对话框交互仍需 UI 验收。 |
| T50 | `SaveFileContainsNoWorldPoseAndLogsContainNoRouteCopy`：只有路线库有 `route.json`，日志目录无完整路线副本，导出可解析。 |

## 日志解释与默认参数

事件使用 `appRunID / routeID / testRunID / sessionGeneration / coordinateEpoch` 关联。`anchor.updated` 记录原始矩阵、追踪标志、SDK 时间；`deviceSample` 记录查询时间、设备矩阵、当前端点状态与布局数量。接收时间由事件的 `date / monotonicTime` 表示。不同 epoch 的矩阵不能直接相减解释为真实位移。

备用参考日志 `fallbackCalibrated` 包含来源平面 UUID、当前高度、端点 UUID 和段内距离范围；移除、冲突、几何变化分别产生失效原因。校准失败产生 `fallbackCalibrationFailed`。这些是诊断事件，不构成可加载路线初始坐标文件。

默认参数集中在 `NavigationConfiguration`：起点 0.8 m，到达 0.55 m，偏航 1 m / 恢复 0.75 m / 持续 0.5 s，前方 10 m，箭头间距 0.65 m，重定位提示 30 s，校准 1 s / 高度范围 0.03 m，参考冲突 0.08 m，端点几何容差 0.10 m。保存路线恢复段长容差为 `max(0.20 m, 录制段长 × 5%)`。这些阈值不是定位精度保证，需依据现场日志调整。

## 尚需真机完成的验收

1. 用修改前备份在安全平坦的 20–30 米走廊采集基线，保留箭头缺失位置、偏航、设备和地面事件，确认原问题实际触发条件。
2. 安装本版本并保持 Bundle Identifier。自己设定并命名保存路线 A，退出空间并真正结束进程；在原起点重开，从列表选择 A，不重录、不预先重走完整路线，等起始两点恢复后导航。
3. 重复上一步至少 5 次，逐次记录成功/失败、等待时间、缺失 UUID、实际箭头与物理参考的偏差，导出日志；再扩展到 50–100 米。
4. 覆盖真实地面缺口、局部备用校准、转弯、设备失追、权限变化；受控重新定心必须先人工标记异常。不要把人工触发结果报告成自动原点检测。
5. 检查双入口、未保存草稿三种选择、卸载/退出保留 A、新建 B 不覆盖 A、永久删除及失败重试。测试系统直接关闭窗口和重复开关空间。

恢复可能因场景改变、必要锚点尚未出现、系统空间数据丢失、应用重装、设备变化或权限/追踪不可用而失败。失败时保留定义并显示等待/重试，不使用旧矩阵补点。当前不提供自研全局重定位、跨设备迁移、自动原点变化检测或 VIO 漂移修正。


## 2026-11-08 真机部署

- 目标：已配对的 Apple Vision Pro 真机，设备报告 visionOS 27.0，开发者模式已启用。
- 使用项目既有团队、自动签名与 `com.lixinyao.VisionArrowDemo`，构建号 4，签名构建成功。
- 通过 `devicectl device install app` 更新安装成功，再通过 `device process launch` 启动成功。
- 更新安装未卸载旧应用。此次结果验证构建、签名、安装与启动；未进行真实路线录制或空间重定位验收。


## 2026-11-08 前方操作面板修复（构建号 5）

用户反馈直接触碰“记录起点”时面板滚动。与修改前副本比较，面板偏移仍为 `(0.22, -0.22, -0.55)` 米：向前深度 0.55 米，到中心直线距离约 0.63 米，没有改变距离。界面回归为新增 ScrollView 且遗漏原 `.controlSize(.large)`。

`MarkerPanel` 改为不滚动的固定布局，恢复大号、整行按钮，状态区和动作区保留固定高度，避免提示变化挤动触碰位置。保存、校准与调试仍在主窗口中操作。路线状态机与位置参数未调整。

签名真机构建通过。首次安装因设备连接中断失败，重试后 `devicectl` 确认安装成功。触碰手感与点击命中仍需用户戴头显复测，不能仅根据编译和安装宣称已完成实机交互验收。本次为界面修复，没有重复运行导航状态机的 42 项测试。


## 2026-11-08 紧凑前方面板（构建号 6）

根据现场反馈，将 `MarkerPanel` 的按钮改为 small，移除 72/200/36 点固定高度、空消息占位和底部说明；宽度从 320 点缩为标记时 248 点、导航时 220 点。内容按需收紧，标记中的添加路点/记录终点并排显示，保留不滚动布局。动作放在变化的状态与消息上方。面板位置不变，详细设置继续在主窗口操作。

签名真机构建通过，devicectl 确认构建号 6 已更新安装到真机。本次只调整界面，没有重跑导航状态机测试；行走时的遮挡与触碰手感需现场确认。


## 2026-11-08 无边框长方形面板（构建号 7）

按用户反馈略微放大面板：标记时 280 点、导航时 260 点。按钮使用 regular 尺寸和无描边矩形底色，面板以浅透明矩形背景取代玻璃边缘，继续自适应高度且不滚动。导航标题明确显示“前往第 N 个路点”。记录终点、开始导航和按顺序推进目标路点的逻辑均保留，仍按当前阶段显示相应按钮。

签名真机构建通过，devicectl 确认构建号 7 已更新安装到真机。仅界面尺寸、样式和提示文字调整，未重跑导航状态机测试；实机显示与操作由用户现场确认。


## 2026-11-08 导航面板返回主页与保存（构建号 8）

- `MarkerPanel` 底部增加并排小按钮“返回主页”和“保存路线”。它们使用 caption 字号及 28 点高的触碰区域，小于主要记录/导航按钮；仍是无描边矩形。路线完成后可直接命名保存，成功后显示禁用的“已保存”。记录终点、开始导航、当前目标提示保留。
- 复用 `SaveRouteSheet`。单独保存不会退出导航或重置 runID、目标路点；未保存时返回提供保存后返回、明确放弃、取消三种行为。保存失败保留界面与路线，不直接退出。
- `RouteModel.returnToRouteSelection` 统一检查未保存决策、卸载当前路线、结束试走和停止追踪。已保存定义/锚点保留，明确放弃才清理草稿。
- `App.swift` 为主页 `WindowGroup` 添加固定标识与默认值。返回时按同一个值打开主页，主页曾关闭也可重新打开，随后关闭混合空间，显示两个路线入口。按值复用窗口的语义依据 [Apple WindowGroup 文档](https://developer.apple.com/documentation/swiftui/windowgroup)。
- 签名真机构建 **BUILD SUCCEEDED**。新增 4 项测试，完整 **46 项 XCTest 通过，0 失败**：导航中保存再返回保留锚点与计数；未决草稿不能直接返回；放弃草稿只删除自己的锚点；保存失败不能绕过返回检查。
- 测试结果包 `/private/tmp/visionarrow-home-save-tests.xcresult`；构建日志 `/private/tmp/visionarrow-home-save-build.log`。测试使用合成追踪源，两个按钮及保存/返回弹窗的头显交互仍需现场验证。

- 部署：devicectl 已确认构建号 8 更新安装到连接的 Apple Vision Pro 真机。


## 2026-11-08 按钮无响应修复实现（构建号 9）

本轮依据《导航面板按钮失效修复说明》v1.2，仅处理面板保存与返回操作。

### 排查边界

旧代码的两个按钮依赖 Attachment 中的局部 sheet/confirmationDialog 状态，未记录真实点击或呈现事件；底部按钮最小高度 28 点。用户已反馈导航中无响应，但尚不能从旧日志区分未命中、禁用、呈现或后续操作问题。

[Apple 的 WWDC25 说明](https://developer.apple.com/videos/play/wwdc2025/290/)明确 visionOS 26 支持 Attachment 呈现界面，因此不能笼统声称系统不支持这类呈现。本轮改由普通主窗口承接输入和决策，移除前方面板对局部弹层和窗口环境动作的依赖，并增加可追溯事件；具体真机故障点仍需复测日志确认。

### 实际改动

- `RouteModel.swift`：增加带 UUID、路线 ID 和阶段的临时操作请求。点击、窗口请求、实际呈现、提交、取消、成功和失败关联同一编号；防重复提交、拒绝过期回调或跨路线误提交。等待窗口不占用文件操作的 busy 状态。
- `ControlWindow.swift`：主窗口按请求直接显示名称输入或保存／放弃／取消界面，不依赖跟随面板呈现弹层。底部保留 caption 小号外观，命中高度从 28 增至 38 点，增加悬停反馈。等待时提供重开窗口及取消；保存／返回时显示进度。保存失败保留请求并可重试，单独保存不重置导航。
- `NavigationImmersiveView.swift`：在空间场景的环境中消费窗口打开请求，打开或聚焦同一个主页窗口。3 秒未收到呈现回执时显示重试提示；请求继续保留，可由晚到的窗口承接。
- `VisionArrowDemoTests.swift`：新增 8 项测试，覆盖窗口未开／关闭后重开、重复／过期请求、提交去重、事件顺序、取消、保存失败再重试并返回、删除归属及正常禁用。
- 工程构建号调整为 9；App.swift、存储格式与锚点归属规则未调整。

与 `/private/tmp/visionarrow-button-fix-before/` 副本对比，RouteRenderer.swift、NavigationTypes.swift、WorldTrackingService.swift、RouteStore.swift 逐字一致；RouteModel 中采样、偏航、路点推进和布局函数逐字一致。

### 验证记录

- 最终完整 **54 项 XCTest 通过，0 失败**（2026-11-08 14:09），签名真机构建通过；真机交互验收仍待复测。
- 第一轮及最终签名真机构建均已通过。
- 自动化测试验证请求和业务流程，不代表已验证真实手指触碰、注视捏合、主窗口呈现及物理空间交互。文档 B01–B07 的真机交互部分仍待用户复测。
- 最终构建日志：`/private/tmp/visionarrow-button-fix-final-build.log`；最终测试结果包：`/private/tmp/visionarrow-button-fix-final-tests.xcresult`。

- 部署：devicectl 已确认构建号 9 更新安装到连接的 Apple Vision Pro 真机。直接触碰、注视捏合与主窗口操作结果尚待用户复测。
