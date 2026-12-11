# Vision Pro × UWB 测距通信链路验证 Demo 开发文档

> 版本：v1.0｜日期：2026-11-11  
> 适用方向：VisionArrowDemo 阶段 2 的**传感器接入预研**  
> 核心目标：验证 **UWB 测距 → USB/UART → 电脑/树莓派 → Wi-Fi → visionOS App** 数据链路。  
> 本文**不实现** UWB 定位解算、ARKit/UWB 坐标系对齐、EKF/因子图、路线重规划或跨楼层定位。

---

## 1. 项目目标与成功判据

### 1.1 要解决的唯一核心问题

Vision Pro 通过公开 ARKit API 可以获取自己的局部 6DoF 位姿，但 visionOS 应用**不能依赖 Nearby Interaction API 来直接操作内置 UWB 测距**。因此本 Demo 使用外部 UWB 硬件，通过网络将测距结果传入 App。

**实际数据链路：**

```text
                 UWB 双向无线测距（TWR）
   Anchor A ─┐
   Anchor B ─┼──↔ [移动 Tag，固定在 Vision Pro 上]
   Anchor C ─┘                 │
                       USB / UART（测距结果）
                              │
                     [电脑 / Raspberry Pi]
                         Python 网关
                              │
                       Wi-Fi / TCP 数据
                              ▼
                        [Vision Pro]
                 visionOS App / SwiftUI
                 显示 A、B、C 的距离
```

**强调：** 本架构图中的网关→Vision Pro 是**数据发送方向**；Tag↔基站是真正进行 UWB 测距的无线链路。USB 连接的是 Tag 和网关，**不是**连接 Vision Pro。

### 1.2 三个递进验收关卡

| 关卡 | 输入 | 必须看到的结果 | 此时不能证明什么 |
|---|---|---|---|
| Gate 0：模拟网络数据 | Python 生成 A/B/C 模拟距离 | 真机 Vision Pro 可以连接、实时显示距离和包序号 | 不能证明 UWB 硬件已工作 |
| Gate 1：真实单基站 | Tag ↔ Anchor A 的真实 TWR | App 能显示真实 A 的测距变化，移动时数值合理变化 | 不能证明多基站定位和坐标对齐 |
| Gate 2：真实三基站 | Tag ↔ Anchor A/B/C 的真实 TWR | App 可分别显示 A、B、C 的有效距离并连续记录 | 不能证明三维位置或导航精度 |

**交付标准：** 至少提供真机演示视频、网关控制台记录、Vision Pro 截图、通信日志和一次持续运行记录（建议至少 5 分钟）。对网络测试记录断连、接收计数与序号缺口。**不要把数据包到达率当成 UWB 距离精度。**

---

## 2. 开发边界、前提和硬件

### 2.1 硬件表

| 项目 | 数量 | 作用 | 备注 |
|---|---:|---|---|
| Apple Vision Pro | 1 | 运行 visionOS 测距显示 App | 使用真机验证局域网权限 |
| Qorvo DWM3001CDK | 2 → 4 | 1 个移动 Tag + 1 → 3 个固定 Anchor | 先两块验证，再增加基站 |
| 电脑（Mac/Linux/Windows） | 1 | 串口读取、Python TCP 服务 | MVP 优先使用现有电脑 |
| USB 数据线 | 至少 1 根 | Tag 与电脑通信，或刷写固件 | 检查开发板 J-Link/设备 USB 端口区别 |
| UWB 板供电/电池 | 随部署配置 | 固定基站及 Tag 稳定供电 | 佩戴测试前解决线缆固定与安全 |
| 局域网 Wi-Fi | 1 | 网关与 Vision Pro 互访 | 应允许客户端相互访问，避免访客网隔离 |
| Raspberry Pi（可选） | 1 | 在真实行走时替代电脑 | 先不买也能完成 Gate 0/1/2 |

DWM3001CDK 官方资料表明：开发板用于 TWR/TDoA Tag/Anchor 开发；具有 J-Link 调试接口、USB/UART 和 Raspberry Pi 兼容排针；但它是**开发板**，不是即插即用的、已经统一定义输出协议的室内定位系统。

官方硬件页面：https://www.qorvo.com/products/ek/DWM3001CDK

### 2.2 为什么不直接用 Vision Pro 内置 UWB

Apple 的 Nearby Interaction 官方文档说明：在 visionOS 上运行的兼容 iPhone/iPad App，Nearby Interaction 框架功能不可用；不能把 Apple U1/U2 兼容性宣传解读为 visionOS 对第三方基站开放了直接测距接口。本 Demo 坚持使用外接 Tag + 网关。

官方文档：https://developer.apple.com/documentation/NearbyInteraction

### 2.3 本 Demo 不要求三基站坐标

此阶段只验证距离是否成功进入 App。**基站坐标、三边定位、UWB–ARKit 外参、时间同步和滤波**将在 Gate 2 完成后单独开发。为了以后的融合使用，应尽早记录基站 ID、测量序号、网关接收时间、原始报文与测距质量字段（如固件能提供）。

---

## 3. 推荐目录结构

```text
VisionPro_UWB_Link_Demo/
├── gateway/
│   └── uwb_gateway.py               # Python 网关，mock / serial 两种模式
├── visionOS/
│   ├── UWBLinkDemoView.swift        # SwiftUI 页面、TCP 客户端、JSON 解析
│   └── UWBLinkStandaloneApp.swift   # 可选：新建独立工程时的 App 入口
└── README.md                        # 可由本文作为 README
```

开发时**优先单独建一个 visionOS 测试 App**。验证完成后只将 `UWBLinkClient`/`UWBService` 的网络接收逻辑移入 `VisionArrowDemo`，**不要修改你已有的 `WorldTrackingService.swift`、`RouteModel.swift`、`RouteRenderer.swift` 等文件名**。

---

## 4. 通信协议：网关到 visionOS

### 4.1 为什么用 TCP + NDJSON

- TCP：开发阶段容易调试，不需要自己处理 UDP 丢包和乱序。
- NDJSON：**每条 JSON 消息后接一个 `\n` 换行符**；可处理 TCP 一次收包包含半条或多条消息的情况。
- 此阶段用 IP 地址直连，例如 `192.168.1.20:8765`，不依赖 Bonjour 自动发现。
- 数据从**网关发往 Vision Pro**，并不需要 Vision Pro 通过 TCP 去控制 UWB 硬件。

### 4.2 统一消息示例（示例数值，不是真实测距）

```json
{"schema_version":1,"type":"uwb_range","source":"mock","tag_id":"T01","anchor_id":"A","distance_m":3.42,"seq":128,"gateway_time_ns":1794375000000000000}
```

| 字段 | 说明 |
|---|---|
| `schema_version` | 当前 Demo 协议版本，固定 1 |
| `type` | 固定 `uwb_range` |
| `source` | `mock`：模拟；`serial_normalized`：经过网关规范化的串口数据 |
| `tag_id` | 移动标签 ID，例如 `T01` |
| `anchor_id` | 固定基站 ID，先使用 A / B / C |
| `distance_m` | 距离（米），严格使用数值类型 |
| `seq` | 网关递增包序号，用于排查传输间断 |
| `gateway_time_ns` | **网关生成消息的本地 Unix 纳秒时间**；不是 UWB 底层精确测量时间 |

未来用于 EKF 时，须增加或单独维护：设备原始测量时刻、接收时间戳、时钟映射/同步信息、测距质量指标、Anchor 实际坐标、Tag 天线相对于 Vision Pro 追踪原点的固定外参。

---

## 5. Gate 0：完全不接 UWB，先验证 Wi-Fi → Vision Pro

### 5.1 电脑运行 Python 网关

准备 Python 3 环境，将随文提供的 `gateway/uwb_gateway.py` 放在电脑上。

```bash
python3 gateway/uwb_gateway.py --mode mock --bind 0.0.0.0 --tcp-port 8765 --hz 10
```

`--hz 10` 表示模拟源**总共每秒生成约 10 条单基站测距消息**，而不是每个基站 10 Hz。A/B/C 轮流输出。程序启动后等待客户端连接。

在网关电脑的另一个终端验证（Linux/macOS 有 `nc` 时）：

```bash
nc 127.0.0.1 8765
```

应该看到一行一个 JSON、`seq` 不断增加、`anchor_id` 在 A/B/C 之间轮换。退出 `nc` 用 Ctrl+C。

### 5.2 取得网关电脑的局域网 IP

macOS 常见 Wi-Fi 网卡：

```bash
ipconfig getifaddr en0
```

Linux（检查具体网卡）：

```bash
ip -4 addr
```

假设电脑得到 `192.168.1.20`，Vision Pro App 就连接 `192.168.1.20:8765`。**不要填 `127.0.0.1` 或 `localhost`**，因为在 Vision Pro 上它们指的是 Vision Pro 自身。

### 5.3 创建 visionOS 工程

1. 在 Xcode 新建一个 **visionOS App / SwiftUI** 测试项目；保持一个普通 Window 即可，不需要 Immersive Space 或 ARKit 权限。
2. 将附带的 `UWBLinkDemoView.swift` 放入工程。
3. 如果是全新独立工程，可使用 `UWBLinkStandaloneApp.swift` 作为唯一的 `@main` 入口；若工程自动生成了另一个 `@main`，**保留其中一个即可**。
4. `Info.plist` 中添加 `NSLocalNetworkUsageDescription`，说明为“连接本地 UWB 测距网关并显示实时距离”。首次访问局域网时按系统提示授权。
5. 使用真机运行 App，输入网关电脑 IP，点击“连接网关”。

Apple 官方文档：https://developer.apple.com/documentation/bundleresources/information-property-list/nslocalnetworkusagedescription

### 5.4 预期界面

```text
UWB ↔ Vision Pro 链路验证

网关 IP：192.168.1.20        [连接网关]  [断开连接]
状态：已连接
数据来源：mock
数据包总数：327
最近序号：327
解析错误数：0

基站 A：3.4xx m
基站 B：5.2xx m
基站 C：4.6xx m
```

**判定 Gate 0 成功：** Vision Pro 真机能在同一 Wi-Fi 下建立 TCP 连接、持续解析 NDJSON、更新三个基站数据显示；关闭网关后 App 显示断开或接收结束而不崩溃。

---

## 6. Gate 1：真实 Tag ↔ Anchor A 的 TWR 测距

### 6.1 接入真实硬件之前先确认固件

这里不能把“DWM3001CDK 具有 TWR 功能”理解成“串口一定会直接输出 `A,3.42`”。实际输出格式取决于固件（Qorvo 官方 CLI / UCI / 自编固件），可能是带消息前缀的日志，也可能是二进制 UCI 事件。

参考资料：
- Qorvo DWM3001CDK 产品及 SDK：https://www.qorvo.com/products/ek/DWM3001CDK
- Qorvo 官方论坛多节点 CLI 配置：https://forum.qorvo.com/t/how-can-i-measure-distance-using-multible-tags-and-anchors/17727
- Qorvo 官方论坛原始测距日志与 `JSxxxx` 帧格式：https://forum.qorvo.com/t/how-to-check-distance-data-in-the-cli-of-dwm3001cdk/23549
- Qorvo 官方论坛 UCI/工具链：https://forum.qorvo.com/t/how-to-acquire-cir-data-with-dwm3001cdk/23236

### 6.2 最小硬件测试步骤

1. 给两块 DWM3001CDK 稳定供电，按对应官方 SDK/Quick Start 刷入支持 TWR 的固件。
2. 一块配置为 **Initiator/Tag**，一块配置为 **Responder/Anchor A**。具体 CLI 命令随所刷固件版本核对。
3. 使用串口终端连接 Tag 输出口，确认电脑能看到随距离变化的**真实测距结果**。
4. 用卷尺做 1 m、2 m、4 m 的静态测试，核对数值是否随实际距离变化；先关注合理性和稳定性，不在此阶段宣称绝对精度。
5. 记录至少 30 秒真实串口原始日志，并保存固件版本、串口设备名、波特率和样例消息。

**不要在 Tag 与网关之间插线并佩戴行走，直到线缆固定、供电和绊倒风险都评估完成。** 初期可将 Tag 与网关都放桌上，先通过移动 Tag 测试。

### 6.3 串口数据解析适配

本 Demo 提供的网关 `--mode serial` 当前期望**规范化后的文本**：

```text
A,3.42
A,3.38
A,3.51
```

可使用串口程序或自定义固件将真实 Tag 测距规范化成上述文本。如果你使用 Qorvo 原始 CLI/UCI 日志，**必须根据那份固件真实产生的报文实现 `parse_qorvo_log()` 等解析适配**，不能直接将 `JSxxxx...` 当作 CSV 读取，也不能自行猜测 UCI 字节含义。

安装 Python 串口依赖：

```bash
python3 -m pip install pyserial
```

Linux 串口名示例 `/dev/ttyACM0`；macOS 可能是 `/dev/cu.usbmodem...`；Windows 是 `COM3` 等。查阅实际设备枚举结果，并且不要让串口终端和网关程序同时占用同一串口。

网关读取已经规范化的串口输出并转发：

```bash
python3 gateway/uwb_gateway.py \
  --mode serial \
  --serial-port /dev/ttyACM0 \
  --baudrate 115200 \
  --bind 0.0.0.0 \
  --tcp-port 8765
```

对应串口设备名和 `115200` 仅为示例，必须按你实际固件配置替换。

### 6.4 Gate 1 验收

- Tag 与 A 在桌面上能够完成真实测距；网关没有依赖模拟生成器。
- `source` 在 App 显示为 `serial_normalized`（表示**来自适配串口**，不是自动验证 UWB 物理真实性）。
- 将 Tag 与 A 的距离从约 1 m 移至约 3 m，App 显示的 A 距离跟着变化。
- 保留 UWB 原始日志和网络转发日志，可追踪其中一笔数据从硬件到 App 的对应关系。

---

## 7. Gate 2：三 Anchor、一个移动 Tag

### 7.1 网络角色和配置原则

- 固定基站 A、B、C：在 UWB 测距协议中作为 **Responder**。
- 头显上的 Tag：作为 **Initiator**，向多个 Responder 发起 TWR 会话。
- 基站 ID 必须互不相同。所有节点的射频频道、网络/会话参数必须匹配。
- **单个 Initiator 与多个 Responder 的官方 CLI 方案可用作参考**。不要把单基站固件“多复制两块”就认为已经有了自动调度和独立测距输出。

Qorvo 官方技术论坛给出的**一对二**示例（仅适用于对应 CLI 固件和参数定义；使用前逐项核对）：

```text
Initiator:
INITF 4 2400 200 25 2 42 01:02:03:04:05:06:07:08 1 0 0 1 2

Responder 1:
RESPF 4 2400 200 25 2 42 01:02:03:04:05:06:07:08 1 0 0 1

Responder 2:
RESPF 4 2400 200 25 2 42 01:02:03:04:05:06:07:08 1 0 0 2
```

把它扩展到三个 Responder 前，应先根据**实际固件所支持的多节点指令语法**确认增加第三个节点的方法。官方论坛另有说明：CLI 固件的单个 Initiator 可以处理多个 Responder，实际数目与固件版本、空口调度有关。

参考：https://forum.qorvo.com/t/anchor-number-limit/23071

### 7.2 三基站测试

1. **先做 1 对 2**：确认 A/B 独立测距都能更新。
2. **再做 1 对 3**：新增 C，检查其 ID 与距离输出。
3. Tag 保持静止，三基站逐个移动少量距离，观察只有对应基站的距离发生合理变化。
4. 故意断开 C 供电，检查系统是否仍持续显示 A/B；注意 UI 可能保留 C 的**上一次**数值，应在下一版加入“数据过期”标识。
5. 连续运行建议 5 分钟，记录各基站的更新次数、断连和解析失败事件。

**此阶段不应只看“三个数值同时出现在屏幕上”。** 还应确认 ID→基站映射正确、不是旧数据、不是模拟数据、不是把同一个距离复制了三次。

---

## 8. visionOS 客户端实现说明

### 8.1 使用 Network Framework

客户端通过 `NWConnection(host:port:using:.tcp)` 建立连接，通过 `receive(minimumIncompleteLength:maximumLength:completion:)` 持续接收数据。

**关键点：TCP 没有消息边界。** 即使 Python 每次发送一条带换行的 JSON，Vision Pro 也可能一次收到半条或多条。因此 `UWBLinkDemoView.swift` 使用 `Data` 缓冲区，按换行切分，逐条 `JSONDecoder` 解码，并对异常消息计数。

Apple 官方 API：
- https://developer.apple.com/documentation/network/nwconnection
- https://developer.apple.com/documentation/network/nwconnection/receive(minimumincompletelength:maximumlength:completion:)
- https://developer.apple.com/documentation/visionos/connecting-ipados-and-visionos-apps-over-the-local-network

### 8.2 客户端建议显示的信息

- Wi-Fi 链接状态：未连接 / 连接中 / 已连接 / 断开 / 错误原因。
- 数据来源：`mock` 或 `serial_normalized`。
- 每个 Anchor 的最新距离（单位：m）。
- 包序号、累计接收数、JSON 解析错误数。
- 最后一次接收的本地时间。

下一版建议增加：基站各自的更新时间、距离质量、网络重连、掉包统计、日志落盘。

### 8.3 与原 VisionArrowDemo 如何整合

在**独立 Demo 已验证通过之后**，可新建一个 `UWBService.swift`（或保留客户端实现到独立文件），让 `ControlWindow.swift` 显示测距数据。`WorldTrackingService.swift` 继续负责 ARKit 位姿；**此时两者并排工作，但不混合、不校正箭头**。

后续阶段才将 `UWBService.swift` 与 `WorldTrackingService.swift` 的历史记录交给融合模块，并估计 `T_{U←A}`，实现 EKF 等更新算法。

---

## 9. 常见故障与排查顺序

| 症状 | 优先检查 | 处理建议 |
|---|---|---|
| Vision Pro 无法连接网关 | 电脑 IP、TCP 端口、防火墙、Wi-Fi 设备隔离 | 在电脑 `nc 127.0.0.1 8765` 自测后，再用同 LAN 设备测试网关 IP |
| visionOS 提示本地网络访问失败 | `NSLocalNetworkUsageDescription`、系统授权 | 检查 Info.plist 和设备隐私设置 |
| TCP 已连接却没数据显示 | Python 是否开始发数据，JSON 有没有 `\n` | 在网关电脑用 `nc` 检查完整一行 JSON |
| 模拟模式成功、串口模式没数据 | 串口名、权限、波特率、端口占用、固件输出格式 | 先保存 30 秒原始串口日志再写适配解析器 |
| 串口出现 `JSxxxx` 或二进制内容 | 实际固件不是规范化 `A,3.42` | 对照 SDK 的 UCI/CLI 日志格式解析，不盲目截取数字 |
| 三基站只有一个有距离 | Anchor IDs、角色配置、射频会话参数、固件多节点能力 | 先退回 1 对 1，再 1 对 2，再 1 对 3 |
| 数值跳变大 | NLOS、多径、人体遮挡、供电和天线安装方向 | 室内视距静态实验，保留原始测距以供分析 |
| 关闭网关后仍显示旧数值 | UI 只保存 last-known-value | 增加每个基站数据的过期状态，不把历史值当当前值 |
| Vision Pro 可以连接但 AR 箭头不变 | 预期行为 | 该 Demo 仅测距传输，未接定位融合和路线渲染 |

---

## 10. 验收清单与测试记录表

### 10.1 验收清单

- [ ] Python `--mode mock` 能持续输出 A/B/C 的 JSON。
- [ ] `nc`/本机 socket 客户端能连上网关并收到换行分隔的完整消息。
- [ ] Vision Pro 真机通过局域网连接电脑网关。
- [ ] App 能更新 A/B/C 距离、序号、状态、接收数，并处理断开连接。
- [ ] 两块 UWB 板真实完成 Tag–Anchor A TWR 测距。
- [ ] 原始测距经串口**解析适配**后能进入 App；不是模拟数据。
- [ ] 三块 Anchor 时，A/B/C 分别更新，基站 ID 不混淆。
- [ ] 留存至少一段持续运行记录、原始串口记录和真机截图。

### 10.2 测试结果填写模板

| 测试 | 日期/场地 | 条件与固件版本 | 是否通过 | 证据位置 | 问题 |
|---|---|---|---|---|---|
| Gate 0 模拟 Wi-Fi | 待填写 | 网关 IP / visionOS 版本 | □ | 日志、截图 | 待填写 |
| Gate 1 单基站 | 待填写 | Tag/Anchor 固件 / 串口格式 | □ | 原始串口、App 截图 | 待填写 |
| Gate 2 三基站 | 待填写 | 三基站参数 / 数据速率 | □ | 三基站同步演示 | 待填写 |

---

## 11. 开发顺序建议

**优先级 P0：先验通网络，不买新硬件也能做。** 运行 Python 模拟器、创建 visionOS SwiftUI 窗口并连接。  
**优先级 P1：先买/借两块 UWB 板，验证真实 TWR + UART 日志。** 先不要绑在 Vision Pro 上。  
**优先级 P2：编写真实固件日志解析器，将串口数据改写为统一 NDJSON。** 电脑网关与 Vision Pro 不需要因硬件厂商变化而重写。  
**优先级 P3：增加两个 Anchor，完成一对三数据验证。** 记录失联、旧值、测距波动。  
**优先级 P4（下一阶段，不在本 Demo）：** 记录同步 ARKit 位姿和 UWB 原始测距，标定 Tag 外参，再开始坐标对齐与 EKF。

---

## 12. 官方与研究参考链接

1. **Qorvo DWM3001CDK 产品 / Quick Start / SDK**：https://www.qorvo.com/products/ek/DWM3001CDK  
   用途：开发板接口、固件资料、TWR/TDoA 能力核对。
2. **Qorvo：多个 Tag/Anchor 的配置讨论**：https://forum.qorvo.com/t/how-can-i-measure-distance-using-multible-tags-and-anchors/17727  
   用途：Initiator / Responder 多节点模式与示例命令。
3. **Qorvo：单 Initiator 的 Responder 数量讨论**：https://forum.qorvo.com/t/anchor-number-limit/23071  
   用途：核对固件版本和多节点数目限制。
4. **Qorvo：CLI 测距输出与 JS 帧说明**：https://forum.qorvo.com/t/how-to-check-distance-data-in-the-cli-of-dwm3001cdk/23549  
   用途：不要把日志前缀误当测距数字。
5. **Qorvo：通过 UQT / UCI 获取 TWR 数据**：https://forum.qorvo.com/t/how-to-acquire-cir-data-with-dwm3001cdk/23236  
   用途：替代固件数据读取路线，具体命令需要匹配固件版本。
6. **Apple：Nearby Interaction 平台限制**：https://developer.apple.com/documentation/NearbyInteraction  
   用途：证明不能以 visionOS 的 Nearby Interaction 作为这条链路的前提。
7. **Apple：本地网络权限**：https://developer.apple.com/documentation/bundleresources/information-property-list/nslocalnetworkusagedescription  
   用途：visionOS App 的本地网络隐私描述。
8. **Apple：NWConnection**：https://developer.apple.com/documentation/network/nwconnection  
   用途：Swift TCP 客户端。
9. **Apple：iPadOS 与 visionOS 局域网通信示例**：https://developer.apple.com/documentation/visionos/connecting-ipados-and-visionos-apps-over-the-local-network  
   用途：更完整的网络连接、消息格式、授权和安全设计。

---

## 13. 重要说明

- 示例代码中 `mock` 模式数据是**人为生成**的；不能用于测距精度评价。
- `serial` 模式只读取**被适配成 `A,3.42` 格式的串口文本**。Qorvo 原厂日志字段必须实测后解码，不能默认已支持。
- 本 Demo 的 TCP 直连没有 TLS、认证和加密，只应在**可信、隔离的实验网络**中使用；后续部署应加强安全。
- `gateway_time_ns` 不等于 UWB 硬件测量时间；做 EKF 前需要解决测量时刻、网络延迟和设备时钟同步。
- 作者提供的 Python 网关已完成本机 socket 端到端自测；**Swift/visionOS 端尚未在实际 Vision Pro 硬件上编译运行验证**。若 Xcode 的 Swift 严格并发检查提示问题，应按当前 Xcode/visionOS SDK 调整线程隔离实现。
- 当前 Demo 只解决**传感器数据接入**。路线是否漂移、跨会话是否能复位、导航箭头是否稳定，是下一阶段独立验证的目标。
