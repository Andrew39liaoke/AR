import Foundation

/// How evenly the app's frames came while navigating, to tell whether the miniature with the scanned rooms (沙盘) makes
/// the picture stutter: one entry a second, each belonging to one state of the miniature.
///
/// This is the app's own side: its updates arriving late or not at all. Frames the system's renderer misses on the
/// graphics processor need Instruments ("RealityKit Trace").
public struct FrameSecond: Codable, Sendable, Equatable {
    /// What was shown.
    public enum Miniature: String, Codable, Sendable, CaseIterable {
        case hidden, slabs, sandbox
    }

    /// Seconds since navigation was entered.
    public let t: Double
    public let miniature: Miniature
    /// Refreshes per second of the display, as the system gives it.
    public let refreshRate: Double
    /// Number of frames by interval, in steps of half a millisecond ("22": 11.0 ms).
    public private(set) var bins: [String: Int] = [:]
    public private(set) var frames = 0
    /// Time covered (s) and the longest interval (ms).
    public private(set) var seconds: Double = 0
    public private(set) var worstMs: Double = 0
    /// `ProcessInfo.ThermalState`: 0 nominal … 3 critical. A hot headset slows down by itself.
    public var thermal = 0
    /// Head position (world), to see afterwards whether the user was walking.
    public var head: SIMD3<Float>?

    public init(t: Double, miniature: Miniature, refreshRate: Double) {
        self.refreshRate = refreshRate.rounded()
        self.t = (t * 100).rounded() / 100
        self.miniature = miniature
    }

    public mutating func add(interval: Double) {
        bins[String(Int((interval * 2000).rounded())), default: 0] += 1
        frames += 1
        seconds += interval
        worstMs = max(worstMs, (interval * 10000).rounded() / 10)
    }
}

public struct FrameSummary: Sendable, Equatable {
    public struct Row: Sendable, Equatable {
        public let miniature: FrameSecond.Miniature
        public let seconds: Double
        public let framesPerSecond: Double
        /// Frames that should have come but did not, and their share of all that should have.
        public let missed: Int
        public let missedShare: Double
        public let worstMs: Double
        public var missedPerMinute: Double { seconds > 0 ? Double(missed) / seconds * 60 : 0 }

        public enum Verdict: Sendable { case tooShort, smooth, occasional, stutters }
        /// Under 1 % missed is hardly noticed; over 5 % is seen as stutter. Rules of thumb, not a standard.
        public var verdict: Verdict {
            if seconds < 10 { return .tooShort }
            return missedShare < 0.01 ? .smooth : (missedShare <= 0.05 ? .occasional : .stutters)
        }
    }

    /// Refreshes per second of the display (the most common, should it have changed).
    public let refreshRate: Double
    /// States that occurred, in the order of `Miniature.allCases`.
    public let rows: [Row]
    /// Highest thermal state reached.
    public let thermal: Int

    public init?(_ log: [FrameSecond]) {
        let counted = log.filter { $0.frames > 0 && $0.refreshRate > 0 }
        let rates = Dictionary(grouping: counted, by: \.refreshRate)
        guard let rate = rates.max(by: { ($0.value.count, $0.key) < ($1.value.count, $1.key) })?.key else { return nil }
        refreshRate = rate
        rows = FrameSecond.Miniature.allCases.compactMap { state in
            let part = counted.filter { $0.miniature == state }
            guard !part.isEmpty else { return nil }
            let frames = part.reduce(0) { $0 + $1.frames }, seconds = part.reduce(0) { $0 + $1.seconds }
            let missed = part.reduce(0) { sum, entry in
                entry.bins.reduce(sum) { sum, bin in
                    let refreshes = (Double(bin.key) ?? 0) / 2000 * entry.refreshRate
                    return refreshes > 1.5 ? sum + (Int(refreshes.rounded()) - 1) * bin.value : sum
                }
            }
            return Row(miniature: state, seconds: seconds, framesPerSecond: seconds > 0 ? Double(frames) / seconds : 0, missed: missed,
                       missedShare: Double(missed) / Double(frames + missed), worstMs: part.map(\.worstMs).max() ?? 0)
        }
        thermal = log.map(\.thermal).max() ?? 0
    }
}

/// `<root>/FrameLogs/<started at>.jsonl`, one `FrameSecond` a line.
public struct FrameLogFile: Sendable {
    public let url: URL

    private static func directory(_ root: URL) -> URL { root.appendingPathComponent("FrameLogs", isDirectory: true) }

    public init(rootURL: URL, startedAt: Date = Date()) throws {
        let directory = Self.directory(rootURL)
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        let formatter = DateFormatter()
        formatter.locale = Locale(identifier: "en_US_POSIX")
        formatter.dateFormat = "yyyyMMdd-HHmmss"
        url = directory.appendingPathComponent(formatter.string(from: startedAt) + ".jsonl")
        if !FileManager.default.fileExists(atPath: url.path) { try Data().write(to: url) }
    }

    public func append(_ entries: [FrameSecond]) throws {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        var data = Data()
        for entry in entries {
            data.append(try encoder.encode(entry))
            data.append(0x0A)
        }
        let handle = try FileHandle(forWritingTo: url)
        defer { try? handle.close() }
        try handle.seekToEnd()
        try handle.write(contentsOf: data)
    }

    /// Lines cut short (the app was quit while writing) are left out.
    public static func read(_ url: URL) -> [FrameSecond] {
        ((try? Data(contentsOf: url)) ?? Data()).split(separator: 0x0A).compactMap { try? JSONDecoder().decode(FrameSecond.self, from: $0) }
    }

    public static func latest(rootURL: URL) -> URL? {
        let files = try? FileManager.default.contentsOfDirectory(at: directory(rootURL), includingPropertiesForKeys: nil)
        return files?.filter { $0.pathExtension == "jsonl" }.max { $0.lastPathComponent < $1.lastPathComponent }
    }
}
