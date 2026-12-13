import Foundation

/// How important a spoken line is. A more important one cuts off a less important one, never the other way round.
public enum SpeechPriority: Int, Sendable, Comparable, CaseIterable {
    /// Small talk: places passed on the way, "别着急，我在这儿等你".
    case info
    /// Turns, reroutes, "快到了", arrival.
    case guidance
    /// Stairs and steps ahead, turns on a landing.
    case safety
    /// The very next steps: "最后一级", an uneven step.
    case urgent

    public static func < (a: Self, b: Self) -> Bool { a.rawValue < b.rawValue }

    /// How long (s) a line waits for one of its own importance before cutting it off.
    public var patience: TimeInterval { self == .urgent ? 0.8 : self == .info ? 4 : 1.5 }

    /// How long (s) a line waits behind a more important one before it is given up: by then it is no longer true.
    public var lifetime: TimeInterval { self == .info ? 4 : 2.5 }
}

/// Decides which spoken line is said when, so that lines do not cut each other off after a word or two. Pure logic:
/// the caller speaks what it is told to, and reports when the voice has finished.
public struct SpeechQueue: Sendable {
    public struct Line: Sendable, Equatable {
        public let text: String
        public let priority: SpeechPriority
        public let since: TimeInterval
    }

    public enum Event: Sendable, Equatable {
        case speak(String, interrupting: Bool)
        /// Never said: out of date before its turn came.
        case skipped(String)
    }

    public private(set) var current: Line?
    /// At most one per importance: a newer one replaces the older.
    private var waiting: [SpeechPriority: Line] = [:]

    public init() {}

    public mutating func add(_ text: String, priority: SpeechPriority, now: TimeInterval) -> [Event] {
        var events = advance(now: now)
        let line = Line(text: text, priority: priority, since: now)
        guard let current else { return events + [start(line, now: now)] }
        if priority > current.priority { return events + [start(line, now: now)] }
        if let older = waiting.updateValue(line, forKey: priority) { events.append(.skipped(older.text)) }
        return events
    }

    /// The voice finished (or lost) the current line.
    public mutating func finished(now: TimeInterval) -> [Event] {
        current = nil
        return advance(now: now)
    }

    /// Call at `nextDeadline`: lines that have waited long enough are said now or given up.
    public mutating func advance(now: TimeInterval) -> [Event] {
        var events: [Event] = []
        // The voice never reported the end (e.g. the audio session was interrupted): do not wait for it for ever.
        if let c = current, now - c.since > Self.longestDuration(of: c.text) { current = nil }
        for priority in SpeechPriority.allCases.reversed() {
            guard let line = waiting[priority] else { continue }
            if let c = current {
                guard now >= Self.deadline(of: line, behind: c) - 1e-6 else { continue }
                waiting[priority] = nil
                events.append(c.priority > priority ? .skipped(line.text) : start(line, now: now))
            } else {
                waiting[priority] = nil
                events.append(start(line, now: now))
            }
        }
        return events
    }

    public var nextDeadline: TimeInterval? {
        guard let current else { return nil }
        return waiting.values.map { Self.deadline(of: $0, behind: current) }.min()
    }

    private static func deadline(of line: Line, behind current: Line) -> TimeInterval {
        line.since + (current.priority > line.priority ? line.priority.lifetime : line.priority.patience)
    }

    /// Forgets the lines still waiting (another destination, navigation over).
    public mutating func clearWaiting() { waiting = [:] }

    public mutating func clear() {
        current = nil
        waiting = [:]
    }

    private mutating func start(_ line: Line, now: TimeInterval) -> Event {
        let interrupting = current != nil
        current = Line(text: line.text, priority: line.priority, since: now)
        return .speak(line.text, interrupting: interrupting)
    }

    private static func longestDuration(of text: String) -> TimeInterval { 3 + Double(text.count) * 0.5 }
}
