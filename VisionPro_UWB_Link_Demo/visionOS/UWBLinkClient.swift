import Combine
import Foundation
import Network

/// Network callbacks run on DispatchQueue.main. All published state and framing
/// stay on MainActor; session IDs reject callbacks from cancelled connections.
@MainActor
final class UWBLinkClient: ObservableObject {
    @Published private(set) var status = "未连接"
    @Published private(set) var isActive = false
    @Published private(set) var isConnected = false
    @Published private(set) var statistics = UWBStatistics()
    @Published private(set) var disconnectCount = 0
    @Published private(set) var logURL: URL?
    @Published private(set) var loggingError: String?

    private var connection: NWConnection?
    private var sessionID = UUID()
    private var decoder = UWBNDJSONDecoder()
    private var timeoutTask: Task<Void, Never>?
    private var logHandle: FileHandle?

    deinit {
        connection?.cancel()
        timeoutTask?.cancel()
        try? logHandle?.close()
    }

    func connect(host: String, port: String) {
        let host = host.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !host.isEmpty, !host.contains(where: { $0.isWhitespace }),
              let number = UInt16(port), number > 0,
              let endpointPort = NWEndpoint.Port(rawValue: number) else {
            if !isActive { status = "请输入网关主机地址和 1–65535 的端口" }
            return
        }
        disconnect()
        statistics = UWBStatistics()
        decoder = UWBNDJSONDecoder()
        startLog()
        let id = UUID()
        sessionID = id
        isActive = true
        status = "连接中"
        log("connecting", fields: ["host": host, "port": Int(number)])
        let current = NWConnection(host: NWEndpoint.Host(host), port: endpointPort, using: .tcp)
        connection = current
        current.stateUpdateHandler = { [weak self] state in
            MainActor.assumeIsolated {
                guard let self, self.sessionID == id else { return }
                switch state {
                case .ready:
                    self.timeoutTask?.cancel()
                    self.isConnected = true
                    self.status = "已连接"
                    self.log("connected")
                case .waiting(let error):
                    self.status = "等待网络：\(error.localizedDescription)"
                    self.log("waiting", fields: ["error": error.localizedDescription])
                case .failed(let error):
                    self.endSession(reason: "连接错误：\(error.localizedDescription)")
                case .cancelled:
                    self.endSession(reason: "已断开")
                default: break
                }
            }
        }
        current.start(queue: .main)
        receive(current, session: id)
        timeoutTask = Task { [weak self] in
            do { try await Task.sleep(for: .seconds(10)) } catch { return }
            guard let self, self.sessionID == id, !self.isConnected else { return }
            self.endSession(reason: "连接超时，请检查地址、Wi-Fi 和局域网权限")
        }
    }

    func disconnect() {
        guard isActive else { return }
        endSession(reason: "已主动断开")
    }

    private func receive(_ current: NWConnection, session id: UUID) {
        current.receive(minimumIncompleteLength: 1, maximumLength: 16_384) { [weak self] data, _, complete, error in
            MainActor.assumeIsolated {
                guard let self, self.sessionID == id else { return }
                if let data, !data.isEmpty { self.consume(data) }
                if let error {
                    self.endSession(reason: "接收错误：\(error.localizedDescription)")
                } else if complete {
                    self.endSession(reason: "网关已结束连接")
                } else {
                    self.receive(current, session: id)
                }
            }
        }
    }

    private func consume(_ data: Data) {
        for result in decoder.append(data) {
            switch result {
            case .success(let message):
                let now = Date()
                statistics.record(message, at: now)
                // Keep the original schema and nanosecond Int64 without floating-point conversion.
                do {
                    let object = try JSONSerialization.jsonObject(with: JSONEncoder().encode(message))
                    log("range", fields: ["message": object])
                } catch {
                    loggingError = error.localizedDescription
                }
            case .failure(let error):
                statistics.recordError()
                log("parse_error", fields: ["reason": String(describing: error)])
            }
        }
    }

    private func endSession(reason: String) {
        guard isActive else { return }
        sessionID = UUID() // Invalidate queued callbacks before cancelling.
        timeoutTask?.cancel()
        timeoutTask = nil
        connection?.stateUpdateHandler = nil
        connection?.cancel()
        connection = nil
        if let error = decoder.finish() {
            statistics.recordError()
            log("parse_error", fields: ["reason": String(describing: error)])
        }
        isActive = false
        isConnected = false
        disconnectCount += 1
        status = reason
        log("disconnected", fields: ["reason": reason, "received": statistics.receivedCount,
                                    "parse_errors": statistics.parseErrorCount,
                                    "sequence_gaps": statistics.sequenceGaps,
                                    "duplicate_or_old": statistics.duplicateOrOldCount])
        do { try logHandle?.close() } catch { loggingError = error.localizedDescription }
        logHandle = nil
    }

    private func startLog() {
        try? logHandle?.close()
        logHandle = nil
        logURL = nil
        loggingError = nil
        do {
            let root = try FileManager.default.url(for: .applicationSupportDirectory, in: .userDomainMask,
                                                    appropriateFor: nil, create: true)
                .appendingPathComponent("UWBLinkLogs", isDirectory: true)
            try FileManager.default.createDirectory(at: root, withIntermediateDirectories: true)
            let url = root.appendingPathComponent("uwb-\(UUID().uuidString).ndjson")
            guard FileManager.default.createFile(atPath: url.path, contents: nil) else {
                throw CocoaError(.fileWriteUnknown)
            }
            logHandle = try FileHandle(forWritingTo: url)
            logURL = url
        } catch {
            loggingError = "日志创建失败：\(error.localizedDescription)"
        }
    }

    private func log(_ event: String, fields: [String: Any] = [:]) {
        guard let logHandle else { return }
        var value = fields
        value["event"] = event
        value["client_time_unix_ms"] = Int64(Date().timeIntervalSince1970 * 1000)
        do {
            var data = try JSONSerialization.data(withJSONObject: value, options: [.sortedKeys])
            data.append(10)
            try logHandle.write(contentsOf: data)
        } catch {
            loggingError = "日志写入失败：\(error.localizedDescription)"
        }
    }
}
