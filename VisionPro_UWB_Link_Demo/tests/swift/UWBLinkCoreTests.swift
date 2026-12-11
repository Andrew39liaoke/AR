import Foundation
import XCTest
@testable import UWBLinkCore

final class UWBProtocolTests: XCTestCase {
    private func message(seq: Int64 = 1, anchor: String = "A", tag: String = "T01", distance: Double = 3.42) -> UWBRangeMessage {
        UWBRangeMessage(schema_version: 1, type: "uwb_range", source: "mock", tag_id: tag,
                        anchor_id: anchor, distance_m: distance, seq: seq, gateway_time_ns: 1_794_375_000_000_000_001)
    }

    private func line(_ message: UWBRangeMessage) throws -> Data {
        var data = try JSONEncoder().encode(message)
        data.append(10)
        return data
    }

    func testFragmentedAndCoalescedMessagesPreserveNanoseconds() throws {
        let first = try line(message())
        var decoder = UWBNDJSONDecoder()
        XCTAssertTrue(decoder.append(first.prefix(11)).isEmpty)
        let results = decoder.append(first.dropFirst(11) + (try line(message(seq: 2, anchor: "B"))))
        XCTAssertEqual(try results.map { try $0.get() }, [message(), message(seq: 2, anchor: "B")])
        XCTAssertNil(decoder.finish())
    }

    func testMalformedLineDoesNotPoisonFollowingMessage() throws {
        var decoder = UWBNDJSONDecoder()
        let results = decoder.append(Data("broken\n\n".utf8) + (try line(message())))
        XCTAssertEqual(results.count, 3)
        XCTAssertThrowsError(try results[0].get())
        XCTAssertEqual(try results[2].get(), message())
    }

    func testOverlongPartialLineIsBoundedAndRecoversAtNewline() throws {
        var decoder = UWBNDJSONDecoder()
        let result = decoder.append(Data(repeating: 120, count: UWBNDJSONDecoder.maximumLineBytes + 1))
        XCTAssertEqual(result.count, 1)
        XCTAssertThrowsError(try result[0].get()) { XCTAssertEqual($0 as? UWBProtocolError, .lineTooLong) }
        XCTAssertTrue(decoder.append(Data("remainder".utf8)).isEmpty)
        let valid = decoder.append(Data([10]) + (try line(message())))
        XCTAssertEqual(try valid[0].get(), message())
    }

    func testEOFCountsUnterminatedMessageOnlyOnce() {
        var decoder = UWBNDJSONDecoder()
        _ = decoder.append(Data("{\"partial\":".utf8))
        XCTAssertEqual(decoder.finish(), .incompleteLine)
        XCTAssertNil(decoder.finish())
    }

    func testRejectsWrongSchemaTypesAndInvalidDistances() throws {
        let base = try JSONEncoder().encode(message())
        let object = try XCTUnwrap(JSONSerialization.jsonObject(with: base) as? [String: Any])
        let replacements: [(String, Any)] = [("schema_version", 2), ("type", "other"),
            ("source", "qorvo_guessed"), ("tag_id", "a/b"), ("anchor_id", ""),
            ("distance_m", -1), ("distance_m", "3.42"), ("distance_m", true),
            ("seq", 0), ("gateway_time_ns", 0)]
        for (key, value) in replacements {
            var changed = object
            changed[key] = value
            var decoder = UWBNDJSONDecoder()
            let results = decoder.append(try JSONSerialization.data(withJSONObject: changed) + Data([10]))
            XCTAssertThrowsError(try results[0].get(), "Accepted invalid field: \(key)=\(value)")
        }
    }

    func testSequenceGapsIgnoreInitialBaselineAndOldPacketsCannotReplaceDistance() {
        var stats = UWBStatistics()
        stats.record(message(seq: 100), at: Date(timeIntervalSince1970: 100))
        stats.record(message(seq: 103, distance: 5), at: Date(timeIntervalSince1970: 101))
        stats.record(message(seq: 102, distance: 99), at: Date(timeIntervalSince1970: 102))
        stats.record(message(seq: 103, distance: 99), at: Date(timeIntervalSince1970: 103))
        XCTAssertEqual(stats.sequenceGaps, 2)
        XCTAssertEqual(stats.latestSequence, 103)
        XCTAssertEqual(stats.receivedCount, 4)
        XCTAssertEqual(stats.duplicateOrOldCount, 2)
        XCTAssertEqual(stats.anchors["T01/A"]?.message.distance_m, 5)
        XCTAssertEqual(stats.anchors["T01/A"]?.updateCount, 2)
    }

    func testTagAnchorIdentityAndExpiry() throws {
        var stats = UWBStatistics()
        let date = Date(timeIntervalSince1970: 100)
        stats.record(message(seq: 1), at: date)
        stats.record(message(seq: 2, tag: "T02"), at: date)
        XCTAssertEqual(stats.anchors.count, 2)
        let anchor = try XCTUnwrap(stats.anchors["T01/A"])
        XCTAssertFalse(anchor.isStale(at: date.addingTimeInterval(2.9), connected: true))
        XCTAssertTrue(anchor.isStale(at: date.addingTimeInterval(3), connected: true))
        XCTAssertTrue(anchor.isStale(at: date, connected: false))
    }
}

final class UWBClientTests: XCTestCase {
    @MainActor
    func testRealPythonGatewayToNWConnectionAndEOF() async throws {
        let root = URL(fileURLWithPath: #filePath).deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
        let process = Process()
        let pipe = Pipe()
        process.executableURL = URL(fileURLWithPath: "/usr/bin/python3")
        process.arguments = [root.appendingPathComponent("tests/gateway_fixture.py").path]
        process.standardOutput = pipe
        process.standardError = FileHandle.standardError
        try process.run()
        defer {
            if process.isRunning { process.terminate() }
            process.waitUntilExit()
        }
        let initial = pipe.fileHandleForReading.availableData
        let port = try XCTUnwrap(String(data: initial, encoding: .utf8)?.split(separator: "\n").first.map(String.init))
        XCTAssertNotNil(UInt16(port))
        let client = UWBLinkClient()
        defer { client.disconnect() }
        client.connect(host: "127.0.0.1", port: port)
        let deadline = Date().addingTimeInterval(6)
        while client.isActive && Date() < deadline {
            try await Task.sleep(for: .milliseconds(25))
        }
        XCTAssertFalse(client.isActive, "EOF should close the session")
        XCTAssertFalse(client.isConnected)
        XCTAssertGreaterThan(client.statistics.receivedCount, 6)
        XCTAssertEqual(client.statistics.anchors.count, 3)
        XCTAssertEqual(client.statistics.parseErrorCount, 0)
        XCTAssertEqual(client.statistics.sequenceGaps, 0)
        XCTAssertEqual(client.disconnectCount, 1)
        XCTAssertNil(client.loggingError)
        let logURL = try XCTUnwrap(client.logURL)
        defer { try? FileManager.default.removeItem(at: logURL) }
        let log = try String(contentsOf: logURL, encoding: .utf8)
        XCTAssertTrue(log.contains("\"event\":\"connected\""))
        XCTAssertTrue(log.contains("\"event\":\"range\""))
        XCTAssertTrue(log.contains("\"event\":\"disconnected\""))
        XCTAssertTrue(log.contains("gateway_time_ns"))
    }

    @MainActor
    func testInvalidConnectionInputDoesNotStartSession() {
        let client = UWBLinkClient()
        for (host, port) in [("", "8765"), ("127.0.0.1", "0"), ("127.0.0.1", "65536")] {
            client.connect(host: host, port: port)
            XCTAssertFalse(client.isActive)
        }
    }
}
