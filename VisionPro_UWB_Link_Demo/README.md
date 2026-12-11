# Vision Pro × UWB 链路 Demo

根据 [开发文档](../VisionPro_UWB_Link_Demo_开发文档.md) 实现独立的测距数据接入 Demo：

```text
外部 UWB Tag ↔ Anchor A/B/C
       │ USB / UART（已适配的测距文本）
       ▼
Python 网关 ── Wi-Fi / TCP / NDJSON ──► visionOS SwiftUI App
```

代码与 `VisionArrowDemo` 分开，可以独立打开和编译。范围为链路验证；没有定位解算、ARKit 坐标对齐和导航融合。`mock` 数据仅验证通信。`serial` 默认读取规范化 CSV，也可显式使用已观察到的 `$UWB3` 文本进行流程测试；不包含通用 Qorvo CLI/UCI 解码器。

## 文件结构

```text
VisionPro_UWB_Link_Demo/
├── UWBLinkDemo.xcodeproj/            # 独立 visionOS App，唯一 @main 已配置
├── visionOS/
│   ├── UWBLinkStandaloneApp.swift    # App 入口
│   ├── UWBLinkDemoView.swift         # 连接、状态、距离、统计、日志导出
│   ├── UWBLinkClient.swift           # Network Framework TCP 客户端
│   └── UWBProtocol.swift             # 协议校验、流式分帧、统计、过期判断
├── gateway/
│   ├── uwb_gateway.py               # mock / serial 网关
│   └── requirements.txt             # serial 模式使用 pyserial
├── tests/                           # Python 网关与 Swift 协议/链路测试
├── Package.swift                    # macOS 上测试 App 共用的协议及 TCP 客户端
└── verification.md                  # 本次验证结果、现场验收项
```

## Gate 0：先运行模拟链路

需要 Python 3.9+；模拟模式不需要安装依赖。在工作区根目录执行：

```sh
cd VisionPro_UWB_Link_Demo
python3 gateway/uwb_gateway.py --mode mock --bind 0.0.0.0 --tcp-port 8765 --hz 10
```

`--hz 10` 是 A/B/C **合计**约 10 条/秒，每个基站约 3.33 条/秒。网关持续产生数据，即使尚未有客户端；客户端连接后接收新消息，不回放历史。序号为网关进程内全局递增序号，首包不一定是 1。多个客户端接收同一条消息时序号一致。

另一个终端确认输出：

```sh
nc 127.0.0.1 8765
```

每行应为完整 JSON。用 Ctrl+C 退出 `nc`。macOS 可查看 Wi-Fi 地址：

```sh
ipconfig getifaddr en0
```

若没有输出，检查实际 Wi-Fi 网卡名。保持 Vision Pro 和网关电脑在允许设备互访的同一局域网，并允许电脑防火墙的 TCP 8765 入站访问。

打开本目录的 `UWBLinkDemo.xcodeproj`，选择 `UWBLinkDemo` scheme：

1. 在 Signing & Capabilities 选择自己的开发团队；需要时修改 Bundle Identifier。
2. 选择 Vision Pro 运行。最低部署版本为 visionOS 2.0；本次使用 Xcode 26.3 编译。
3. 网关地址默认预填 `10.73.225.234`，端口为 `8765`；确认与电脑当前局域网地址一致后点击“连接网关”，允许局域网访问。地址可手动修改并保存；构建号 2 首次启动会将已有安装的地址更新为此默认值，此后保留手动修改。
4. 确认来源为 `mock`，A/B/C 分别更新，接收数与序号递增。
5. 关闭网关，确认 App 显示接收结束或连接错误，距离标记为历史值。

`127.0.0.1` 在头显上指向头显自身。visionOS 模拟器有时可用它连接同一 Mac，但不能据此判定真机局域网验收通过。

工程已经生成 `NSLocalNetworkUsageDescription`：“连接本地 UWB 测距网关并显示实时距离”。使用普通窗口，不需要 ARKit 或世界感知权限。[Apple 局域网权限说明](https://developer.apple.com/documentation/bundleresources/information-property-list/nslocalnetworkusagedescription)

## Gate 1 / Gate 2：接入规范化串口

先在硬件端验证真实 TWR 测距和实际串口格式。网关期望 UTF-8 文本，一行一笔，距离单位为米：

```text
A,3.42
B,5.21
C,4.63
```

基站 ID 支持 1–64 个 ASCII 字母、数字及 `_.:-`，并不限于 A/B/C；距离必须为有限、非负数值。空行、负值、NaN、未知日志和超过 4096 字节的行会记录解析错误并跳过。半行会等待后续串口字节，超长行会丢弃到下一换行后恢复。

在此目录创建独立 Python 环境：

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r gateway/requirements.txt
python gateway/uwb_gateway.py --mode serial --serial-port /dev/cu.usbmodemXXXX --baudrate 115200 --bind 0.0.0.0 --tcp-port 8765
```

替换为实际串口和波特率。Linux 常见 `/dev/ttyACM0`，Windows 常见 `COM3`；Windows 环境激活命令为 `.venv\Scripts\activate`。不要同时用串口终端占用该端口。

来源显示为 `serial_normalized` 只表示来自适配串口，不能单独证明真实 UWB 测距成立。真实硬件产生的 `JSxxxx`、CLI 日志或二进制 UCI 帧需要按照具体固件文档和真实样例，先在 `parse_serial_line()` 上游实现解析适配。当前版本遇到这些格式会拒绝解析。

串口打开失败、设备拔出或读取异常会记录 `fatal_error`，关闭 TCP 服务与客户端，以非零状态退出，避免继续显示为正常运行。

建议先两块板完成 A 的真实距离变化，再逐步增加 B/C；基站身份、射频参数与多节点调度依照对应固件配置。具体步骤见原开发文档。

### 当前标签的 UWB3 流程测试

2026-11-11 已从 `/dev/cu.usbserial-1110` 读到版本字段为 1、含 20 列的 `$UWB3` 文本。按用户要求，实验适配器将第 15 列（从 1 开始，含 `$UWB3` 首列）暂按米解释；这是本次流程测试的约定，不是已核实的固件字段定义或精度结论。

确认旧模拟网关已退出后，在本目录运行：

```sh
.venv/bin/python gateway/uwb_gateway.py --mode serial --serial-format uwb3 --serial-port /dev/cu.usbserial-1110 --baudrate 115200 --bind 0.0.0.0 --tcp-port 8765
```

节点 `1/2/3` 分别作为显示标签 A/B/C。仅观察格式中状态为 `OK`、两个有效标志均为 `1`、距离有限且非负的报文进入 TCP。`RESP_TIMEOUT` 等状态写入 `device_status` 事件，不生成零距离，也不刷新相应基站的历史值。`$UWB3INFO` 写入 `device_info` 事件；已观察到的重复 `$UWB3$UWB3` 前缀可恢复解析。

TCP 核心协议保持不变，来源为 `serial_normalized`。网关的每条转发记录附加 `serial` 对象，保存设备序号、会话字段、节点字段、原始行、接收时间及 `distance_unit_assumed: "m"`。校验后缀只检查四位十六进制格式；算法未知，明确记录 `checksum_validated: false`。App 当前只解析和导出核心协议字段，补充串口信息通过网关日志的 `seq` 对应查阅。

构建号 3 支持开发工具显式传入 `--uwb-autoconnect`，用于本次真机流程测试。正常打开 App 仍需点击“连接网关”。

## 协议与客户端行为

```json
{"schema_version":1,"type":"uwb_range","source":"mock","tag_id":"T01","anchor_id":"A","distance_m":3.42,"seq":128,"gateway_time_ns":1794375000000000000}
```

每条 JSON 后必须有 `\n`；CRLF 也可解码。时间为网关生成消息时的 Unix 纳秒，按 64 位整数保留；它不是 UWB 硬件测量时刻，也不能在未同步时直接与头显时钟相减计算网络延迟。

客户端通过 [Apple NWConnection](https://developer.apple.com/documentation/network/nwconnection) 接收 TCP 流，支持半包、多条合包和错误后的恢复。每行最大 4096 字节；JSON、字段类型、协议版本、来源、ID、距离、序号或时间非法时累计解析错误。EOF 前未结束的半行计一次错误。

界面显示：

- 当前连接状态、最后有效接收时间、来源和模拟数据提示。
- 有效接收数、最高序号、解析错误、序号缺口及重复/旧序号数。
- 按 Tag + Anchor 分开显示的距离、更新次数和序号。
- 每个基站 3 秒无更新或连接断开后显示“已过期 / 历史值”。
- 本次启动的会话结束数，包括主动断开、连接失败和远端断开。

首包建立序号基线，不将连接前的数据计为缺口。重复/旧序号计入有效接收数，但不覆盖最新距离。序号缺口是网络流诊断指标，不代表测距精度，也不是完整的丢包率估计。

连接超时为 10 秒；输入和网络错误可在界面看到。重连采用手动按钮，重新连接会重置本次统计并创建新日志。App 进入后台时断开。旧连接回调由会话 ID 隔离，不会改写新连接。网络回调固定在主队列，界面状态与分帧由 MainActor 管理，Swift 6 完整并发检查已开启。

网关为每个客户端维护最多 256 条的独立发送队列；队列满或发送阻塞超时会断开该客户端，其他客户端继续接收。

## 日志和现场证据

网关启动时打印本次日志目录；默认写到当前目录的 `logs/<UTC时间>-<会话ID>/`：

| 文件 | 内容 |
| --- | --- |
| `events.ndjson` | 启动参数、客户端连接/断开、串口解析错误、致命错误、退出总数 |
| `forwarded.ndjson` | 每一笔生成的协议消息，包含没有客户端时生成的消息；不等同于客户端已收到 |
| `serial_raw.ndjson` | serial 模式读取的原始字节块，含接收时间和 Base64；按顺序解码拼接可恢复原始串口字节 |

可用 `--log-dir /目标目录` 指定位置，`--tag-id T02` 指定 Tag ID。Ctrl+C 正常退出时打印 `stopped` 事件与生成条数。控制台仅打印连接和错误事件，数据流保存在文件中。

App 在沙盒 `Application Support/UWBLinkLogs/` 为每次连接创建独立 `.ndjson` 文件，包含连接事件、接收到的完整消息、本地毫秒时间、解析错误以及结束时的统计。点击“导出本次连接日志”保存该文件的当前快照；需要完整结束统计时先断开再导出。旧文件保留在沙盒，可用 Xcode 下载 App Container 提取。日志创建或写入失败会在窗口显示。

原始串口日志、网关日志与客户端日志可通过顺序、Tag/Anchor、距离和 `seq` 核对。当前不做设备时钟同步，不推导 UWB 精度。测试完成后手动归档或清理日志，当前没有自动轮转。

现场验收建议持续至少 5 分钟，保存网关日志、App 导出日志、真机截图/视频以及固件版本。Gate 1/2 还需保留硬件原始报文和基站 ID 对应关系。此 TCP 实验协议不包含认证或 TLS，应使用可信实验网络。

## 构建和测试

以下命令均在本目录执行：

```sh
python3 -m unittest discover -s tests -p 'test_*.py' -v
swift test --scratch-path /tmp/uwblink-swift-tests
xcodebuild -project UWBLinkDemo.xcodeproj -scheme UWBLinkDemo -sdk xros -destination 'generic/platform=visionOS' -derivedDataPath /tmp/uwblink-device-build CODE_SIGNING_ALLOWED=NO build
```

`swift test` 在 macOS 上运行，使用 `/usr/bin/python3` 启动真实 Python 网关，并用 App 的同一份 `UWBLinkClient` 验证本机 TCP 接收、日志和远端关闭。Python 串口测试使用注入的串口字节源；不要求安装 pyserial，也不代表物理 UART 已验证。测试需要允许本机回环 TCP 监听和访问。

无签名编译通过仅确认源码及 SDK 兼容，安装真机仍需开发者签名。当前验证与待办见 [verification.md](verification.md)。
