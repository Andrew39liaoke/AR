import SwiftUI
import UniformTypeIdentifiers

struct UWBLogDocument: FileDocument {
    static var readableContentTypes: [UTType] { [.plainText] }
    var data: Data
    init(data: Data = Data()) { self.data = data }
    init(configuration: ReadConfiguration) throws { data = configuration.file.regularFileContents ?? Data() }
    func fileWrapper(configuration: WriteConfiguration) throws -> FileWrapper {
        FileWrapper(regularFileWithContents: data)
    }
}

struct UWBLinkDemoView: View {
    @StateObject private var client = UWBLinkClient()
    @AppStorage("uwb.gateway.host") private var host = "10.73.225.234"
    @AppStorage("uwb.gateway.port") private var port = "8765"
    @Environment(\.scenePhase) private var scenePhase
    @State private var exporting = false
    @State private var exportDocument = UWBLogDocument()
    @State private var exportError: String?

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 22) {
                Text("UWB ↔ Vision Pro 链路验证").font(.largeTitle.bold())
                Text("外部 Tag → USB/UART → 网关 → Wi-Fi → Vision Pro")
                    .foregroundStyle(.secondary)
                HStack {
                    TextField("网关 IP / 主机名", text: $host)
                        .textInputAutocapitalization(.never).autocorrectionDisabled()
                    TextField("端口", text: $port).frame(width: 95)
                    Button("连接网关") { client.connect(host: host, port: port) }
                        .disabled(client.isActive)
                    Button("断开") { client.disconnect() }.disabled(!client.isActive)
                }
                .textFieldStyle(.roundedBorder)
                Text("真机请填写电脑的局域网 IP；127.0.0.1 指向头显自身。")
                    .font(.caption).foregroundStyle(.secondary)

                Label(client.status, systemImage: client.isConnected ? "wifi" : "wifi.slash")
                    .foregroundStyle(client.isConnected ? .green : .secondary)
                let stats = client.statistics
                Grid(alignment: .leading, horizontalSpacing: 36, verticalSpacing: 10) {
                    GridRow { metric("有效接收", "\(stats.receivedCount)"); metric("最近序号", stats.latestSequence.map(String.init) ?? "—") }
                    GridRow { metric("解析错误", "\(stats.parseErrorCount)"); metric("序号缺口", "\(stats.sequenceGaps)") }
                    GridRow { metric("重复 / 旧序号", "\(stats.duplicateOrOldCount)"); metric("本次启动断连数", "\(client.disconnectCount)") }
                    GridRow { metric("数据来源", stats.sources.sorted().joined(separator: ", ").isEmpty ? "—" : stats.sources.sorted().joined(separator: ", ")); metric("最后接收", stats.lastReceivedAt?.formatted(date: .omitted, time: .standard) ?? "—") }
                }
                if stats.sources.contains("mock") {
                    Label("包含模拟数据，仅验证通信链路", systemImage: "testtube.2")
                        .foregroundStyle(.orange)
                }
                TimelineView(.periodic(from: .now, by: 0.5)) { context in
                    VStack(spacing: 12) {
                        if stats.anchors.isEmpty {
                            ForEach(["A", "B", "C"], id: \.self) { anchor in
                                HStack { Text("基站 \(anchor)"); Spacer(); Text("等待数据").foregroundStyle(.secondary) }
                            }
                        }
                        ForEach(stats.anchors.values.sorted { $0.id < $1.id }) { reading in
                            let stale = reading.isStale(at: context.date, connected: client.isConnected)
                            HStack {
                                VStack(alignment: .leading, spacing: 5) {
                                    Text("\(reading.message.tag_id) · 基站 \(reading.message.anchor_id)").font(.headline)
                                    Text("\(reading.message.source) · 更新 \(reading.updateCount) 次 · 序号 \(reading.message.seq)")
                                        .font(.caption).foregroundStyle(.secondary)
                                }
                                Spacer()
                                VStack(alignment: .trailing, spacing: 5) {
                                    Text(String(format: "%.3f m", reading.message.distance_m))
                                        .font(.title2.monospacedDigit())
                                    Text(stale ? "已过期 / 历史值" : "\(max(0, context.date.timeIntervalSince(reading.receivedAt)), specifier: "%.1f") 秒前")
                                        .font(.caption).foregroundStyle(stale ? .orange : .secondary)
                                }
                            }
                            .padding().background(.white.opacity(0.06), in: RoundedRectangle(cornerRadius: 12))
                        }
                    }
                }
                Text("3 秒无更新或连接已断开时，距离标记为历史值。序号缺口仅统计本次连接内观察到的间断，不代表 UWB 测距精度。")
                    .font(.caption).foregroundStyle(.secondary)
                HStack {
                    Button("导出本次连接日志") {
                        do {
                            guard let url = client.logURL else { return }
                            exportDocument = UWBLogDocument(data: try Data(contentsOf: url))
                            exporting = true
                        } catch { exportError = error.localizedDescription }
                    }.disabled(client.logURL == nil)
                    Text("重新连接将开始新的统计与日志文件。旧文件保留在 App 沙盒。")
                        .font(.caption).foregroundStyle(.secondary)
                }
                if let error = client.loggingError { Text(error).foregroundStyle(.orange) }
                if let error = exportError { Text("日志导出：\(error)").foregroundStyle(.orange) }
            }
            .padding(32)
        }
        .frame(minWidth: 760, minHeight: 650)
        .fileExporter(isPresented: $exporting, document: exportDocument, contentType: .plainText,
                      defaultFilename: "uwb-client-log.ndjson") { result in
            if case .failure(let error) = result { exportError = error.localizedDescription }
        }
        .onChange(of: scenePhase) { _, phase in
            if phase == .background { client.disconnect() }
        }
        .onAppear {
            // Explicit launch option for device link verification; normal launches stay manual.
            if ProcessInfo.processInfo.arguments.contains("--uwb-autoconnect"), !client.isActive {
                client.connect(host: host, port: port)
            }
        }
    }

    private func metric(_ title: String, _ value: String) -> some View {
        HStack { Text(title).foregroundStyle(.secondary); Spacer(); Text(value).monospacedDigit() }
    }
}
