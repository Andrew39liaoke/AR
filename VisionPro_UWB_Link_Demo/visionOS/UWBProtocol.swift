import Foundation

struct UWBRangeMessage: Codable, Equatable, Sendable {
    let schema_version: Int
    let type: String
    let source: String
    let tag_id: String
    let anchor_id: String
    let distance_m: Double
    let seq: Int64
    let gateway_time_ns: Int64

    var key: String { tag_id + "/" + anchor_id }

    func validate() throws {
        guard schema_version == 1, type == "uwb_range",
              ["mock", "serial_normalized"].contains(source),
              Self.validID(tag_id), Self.validID(anchor_id),
              distance_m.isFinite, distance_m >= 0, seq > 0, gateway_time_ns > 0 else {
            throw UWBProtocolError.invalidMessage
        }
    }

    private static func validID(_ value: String) -> Bool {
        let allowed = Set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.:-".utf8)
        return (1...64).contains(value.utf8.count) && value.utf8.allSatisfy { allowed.contains($0) }
    }
}

enum UWBProtocolError: Error, Equatable, Sendable {
    case invalidMessage
    case lineTooLong
    case incompleteLine
}

struct UWBNDJSONDecoder {
    static let maximumLineBytes = 4096
    private var buffer = Data()
    private var discarding = false

    mutating func append(_ data: Data) -> [Result<UWBRangeMessage, UWBProtocolError>] {
        var results: [Result<UWBRangeMessage, UWBProtocolError>] = []
        for byte in data {
            if byte == 10 {
                if !discarding {
                    do {
                        let message = try JSONDecoder().decode(UWBRangeMessage.self, from: buffer)
                        try message.validate()
                        results.append(.success(message))
                    } catch {
                        results.append(.failure(.invalidMessage))
                    }
                }
                buffer.removeAll(keepingCapacity: true)
                discarding = false
            } else if !discarding {
                buffer.append(byte)
                if buffer.count > Self.maximumLineBytes {
                    buffer.removeAll(keepingCapacity: true)
                    discarding = true
                    results.append(.failure(.lineTooLong))
                }
            }
        }
        return results
    }

    mutating func finish() -> UWBProtocolError? {
        let error: UWBProtocolError? = !buffer.isEmpty ? .incompleteLine : nil
        buffer.removeAll(keepingCapacity: true)
        discarding = false
        return error
    }
}

struct UWBAnchorReading: Identifiable, Sendable {
    let message: UWBRangeMessage
    let receivedAt: Date
    let updateCount: Int
    var id: String { message.key }

    func isStale(at date: Date, connected: Bool, timeout: TimeInterval = 3) -> Bool {
        !connected || date.timeIntervalSince(receivedAt) >= timeout
    }
}

struct UWBStatistics: Sendable {
    private(set) var receivedCount = 0
    private(set) var parseErrorCount = 0
    private(set) var sequenceGaps: Int64 = 0
    private(set) var duplicateOrOldCount = 0
    private(set) var latestSequence: Int64?
    private(set) var lastReceivedAt: Date?
    private(set) var sources: Set<String> = []
    private(set) var anchors: [String: UWBAnchorReading] = [:]

    mutating func recordError() { parseErrorCount += 1 }

    mutating func record(_ message: UWBRangeMessage, at date: Date) {
        receivedCount += 1
        lastReceivedAt = date
        sources.insert(message.source)
        if let previous = latestSequence {
            guard message.seq > previous else {
                duplicateOrOldCount += 1
                return // Never replace fresh distances with old/duplicate messages.
            }
            sequenceGaps += message.seq - previous - 1
        }
        latestSequence = message.seq
        anchors[message.key] = UWBAnchorReading(message: message, receivedAt: date,
                                               updateCount: (anchors[message.key]?.updateCount ?? 0) + 1)
    }
}
