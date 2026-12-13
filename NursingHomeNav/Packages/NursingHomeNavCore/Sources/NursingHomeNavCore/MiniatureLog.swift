import Foundation
import simd

/// One thing done on the floor miniature (opened, storey chosen, tapped, turned, zoomed, confirmed …).
public struct MiniatureEvent: Codable, Sendable, Equatable {
    public enum Kind: String, Codable, Sendable {
        case open, close, choose, tap, rotate, zoom, adjust, moved, confirm, rejected, cancel, navigate, failed
        /// The scanned rooms appeared on the building.
        case sandbox
        /// A storey opened facing the user (`storey`), or the whole building again (nil).
        case storey
        /// Only in logs of the single-storey map board (2026-12-13).
        case pan
    }

    /// Seconds since the miniature was opened.
    public let t: Double
    public let kind: Kind
    public var storey: String?
    /// Map point under the tap before snapping, and the walkable goal it gave (nil: none close enough).
    public var tapped: SIMD3<Float>?
    public var result: SIMD3<Float>?
    /// Height of the touched point in front of the board's surface (m).
    public var hitHeight: Float?
    /// Where on the board it was touched (m; x right, y up, from the middle).
    public var board: SIMD2<Float>?
    /// Name of the goal or destination.
    public var name: String?
    /// Map direction shown upwards (degrees; in the whole-building view the user's turn), zoom, and
    /// millimetres on the board per metre in the building.
    public var yaw: Float?
    public var zoom: Float?
    public var mmPerMeter: Float?
    /// Head and model positions and the head's heading (degrees), in world space.
    public var head: SIMD3<Float>?
    public var headYaw: Float?
    public var model: SIMD3<Float>?
    public var note: String?

    public init(t: Double, kind: Kind) {
        self.t = (t * 100).rounded() / 100
        self.kind = kind
    }
}

/// Writes every event to disk as it happens (one JSON object per line), whether or not a walk is started:
/// `<root>/MiniatureLogs/<opened at>_<id>.jsonl`.
public struct MiniatureLogWriter: Sendable {
    public let url: URL

    public init(rootURL: URL, openedAt: Date = Date(), id: UUID = UUID()) throws {
        let directory = rootURL.appendingPathComponent("MiniatureLogs", isDirectory: true)
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        let formatter = DateFormatter()
        formatter.locale = Locale(identifier: "en_US_POSIX")
        formatter.dateFormat = "yyyyMMdd-HHmmss"
        url = directory.appendingPathComponent("\(formatter.string(from: openedAt))_\(id.uuidString.prefix(8)).jsonl")
        try Data().write(to: url)
    }

    public func append(_ event: MiniatureEvent) throws {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        var line = try encoder.encode(event)
        line.append(0x0A)
        let handle = try FileHandle(forWritingTo: url)
        defer { try? handle.close() }
        try handle.seekToEnd()
        try handle.write(contentsOf: line)
    }

    public static func read(_ url: URL) throws -> [MiniatureEvent] {
        try Data(contentsOf: url).split(separator: 0x0A).map { try JSONDecoder().decode(MiniatureEvent.self, from: $0) }
    }
}
