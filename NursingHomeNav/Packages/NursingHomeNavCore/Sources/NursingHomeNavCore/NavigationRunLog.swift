import Foundation
import simd

// MARK: - Log model

/// Everything measured during one walk to a destination, saved as JSON for field testing
/// (Documents/NavLogs). All positions are map coordinates (meters, y up).
public struct NavigationRunLog: Codable, Sendable, Identifiable, Equatable {
    public enum Outcome: String, Codable, Sendable {
        /// Arrival detected by the app.
        case arrived
        /// The user ended navigation before arriving.
        case cancelled
        /// Interrupted by leaving navigation / closing the space.
        case interrupted
        /// Still running (only seen in a log saved mid-walk).
        case inProgress
    }

    public struct TracePoint: Codable, Sendable, Equatable {
        /// Seconds since `startedAt`.
        public let t: Double
        public let x: Float
        public let z: Float
        /// Distance from the current route (m).
        public let lateral: Float
        /// Floor height of the user (m, map space) — tells storeys and stairs apart.
        public var y: Float? = nil
        /// Distance travelled along the route (m).
        public var along: Float? = nil
        /// Head height (m, map space): what the stairs step counter (S2) works from.
        public var headY: Float? = nil
    }

    /// A tap on the stacked floor miniature (2.4): where on which storey, and what it picked.
    public struct MiniatureTap: Codable, Sendable, Equatable {
        /// Seconds from this run's start; negative for taps made before it (choosing where to go).
        public let t: Double
        public let storey: String
        /// Map point under the tap (before snapping to walkable floor); nil for a destination pin.
        public let tapped: SIMD3<Float>?
        /// The goal it gave; nil when there was no walkable floor close enough.
        public let result: SIMD3<Float>?
        /// Set when a destination pin was tapped.
        public let poiName: String?

        public init(t: Double, storey: String, tapped: SIMD3<Float>?, result: SIMD3<Float>?, poiName: String?) {
            self.t = t
            self.storey = storey
            self.tapped = tapped
            self.result = result
            self.poiName = poiName
        }
    }

    /// What the user was told: a spoken prompt, or the HUD instruction changing.
    public struct PromptEvent: Codable, Sendable, Equatable {
        public enum Kind: String, Codable, Sendable {
            case speech
            case hud
        }
        public let t: Double
        public let kind: Kind
        public let text: String
        /// Distance along the route when it was given (m).
        public let along: Float?
        /// Speech only: it cut off a prompt still being spoken.
        public var interruptedPrevious: Bool? = nil
        /// Speech only: voice prompts were switched off, so it was only shown (companion bubble).
        public var muted: Bool? = nil
        /// Speech only: never said, a more important line was being spoken until it was out of date.
        public var skipped: Bool? = nil
    }

    /// The app's phase changed during the walk (e.g. alignment dropped → relocalizing, no guidance shown).
    public struct PhaseEvent: Codable, Sendable, Equatable {
        public let t: Double
        public let phase: String
        public let reason: String?
    }

    public struct RerouteEvent: Codable, Sendable, Equatable {
        public let t: Double
        public let x: Float
        public let z: Float
        public let newRouteLength: Float
    }

    public struct AlignmentEvent: Codable, Sendable, Equatable {
        public let t: Double
        /// True when the reference WorldAnchor changed (otherwise: a large correction on the same anchor).
        public let anchorSwitched: Bool
        /// Gap between the alignment in use and the one the new anchor implies, before blending.
        public let translationOffset: Float
        public let yawOffsetDegrees: Float
    }

    /// One step of setting off, done while the picture waits.
    public struct StartStep: Codable, Sendable, Equatable {
        public let name: String
        public let milliseconds: Double
    }

    public struct TrackingGap: Codable, Sendable, Equatable {
        public let t: Double
        public let duration: Double
    }

    public let id: UUID
    public let mapID: UUID
    public let mapName: String
    public let targetID: UUID
    public let targetName: String
    public let targetPosition: SIMD3<Float>
    public let startedAt: Date
    public var endedAt: Date?
    public var outcome: Outcome

    /// Seconds from entering navigation until aligned (only for the first walk after entering).
    public var relocalizeSeconds: Double?
    /// The alignment was reused from earlier in the same ARKit session (no waiting).
    public var reusedAlignment: Bool

    public let startPosition: SIMD3<Float>
    public let initialRouteLength: Float
    public let initialRoute: [SIMD3<Float>]

    public var reroutes: [RerouteEvent] = []
    public var alignmentEvents: [AlignmentEvent] = []
    public var trackingGaps: [TrackingGap] = []
    public var trace: [TracePoint] = []
    /// Optional so logs written before it existed still decode.
    public var phaseEvents: [PhaseEvent]?
    /// Spoken prompts and HUD instruction changes, in order.
    public var prompts: [PromptEvent]?
    /// Taps on the floor miniature, including those that chose this run's goal.
    public var miniatureTaps: [MiniatureTap]?
    /// How long each step of setting off took ("path" may include waiting for other work).
    public var startSteps: [StartStep]?

    public var walkedDistance: Float = 0
    public var maxLateral: Float = 0
    /// Seconds spent more than `offRouteDistance` from the route.
    public var offRouteSeconds: Double = 0
    /// Seconds until the app detected arrival.
    public var arrivalSeconds: Double?
    /// Horizontal distance from the user to the target when the app detected arrival.
    public var arrivalDistance: Float?

    /// Ground truth: horizontal distance between where the user actually stood on the real destination
    /// (tapped "标记实际到达点") and the destination in the aligned map. Measures the alignment error there.
    public var groundTruthError: Float?
    public var groundTruthPosition: SIMD3<Float>?

    public var durationSeconds: Double? {
        endedAt.map { $0.timeIntervalSince(startedAt) }
    }
}

// MARK: - Recorder

/// Accumulates a `NavigationRunLog` from the ~10 Hz navigation loop. Pure value type: time is passed in.
public struct NavigationRunRecorder: Sendable {
    public private(set) var log: NavigationRunLog
    public var traceInterval: Double = 0.25
    public var offRouteDistance: Float = 1.2
    /// Corrections on the same anchor larger than this are logged as alignment events.
    public var largeCorrection: Float = 0.15

    private var lastSampleTime: Double?
    private var lastTraceTime: Double = -.greatestFiniteMagnitude
    private var lastPosition: SIMD3<Float>?
    private var trackingLostSince: Double?
    private var lastHUDText: String?

    public init(
        mapID: UUID,
        mapName: String,
        targetID: UUID,
        targetName: String,
        targetPosition: SIMD3<Float>,
        startPosition: SIMD3<Float>,
        route: [SIMD3<Float>],
        routeLength: Float,
        relocalizeSeconds: Double?,
        reusedAlignment: Bool,
        startedAt: Date = Date()
    ) {
        log = NavigationRunLog(
            id: UUID(),
            mapID: mapID,
            mapName: mapName,
            targetID: targetID,
            targetName: targetName,
            targetPosition: targetPosition,
            startedAt: startedAt,
            endedAt: nil,
            outcome: .inProgress,
            relocalizeSeconds: relocalizeSeconds,
            reusedAlignment: reusedAlignment,
            startPosition: startPosition,
            initialRouteLength: routeLength,
            initialRoute: route
        )
    }

    /// One tracked sample: user floor position and distance from the route; `t` = seconds since start.
    public mutating func recordPhase(t: Double, phase: String, reason: String? = nil) {
        guard log.phaseEvents?.last?.phase != phase else { return }
        log.phaseEvents = (log.phaseEvents ?? []) + [NavigationRunLog.PhaseEvent(t: Self.round(t), phase: phase, reason: reason)]
    }

    /// A prompt that was spoken (or would have been, with voice off).
    public mutating func recordSpeech(t: Double, text: String, along: Float?, interruptedPrevious: Bool, muted: Bool = false,
                                      skipped: Bool = false) {
        var event = NavigationRunLog.PromptEvent(t: Self.round(t), kind: .speech, text: text, along: along)
        event.interruptedPrevious = interruptedPrevious ? true : nil
        event.muted = muted ? true : nil
        event.skipped = skipped ? true : nil
        log.prompts = (log.prompts ?? []) + [event]
    }

    public mutating func recordStart(_ steps: [NavigationRunLog.StartStep]) {
        log.startSteps = steps
    }

    public mutating func recordMiniatureTap(_ tap: NavigationRunLog.MiniatureTap) {
        let rounded = NavigationRunLog.MiniatureTap(t: Self.round(tap.t), storey: tap.storey, tapped: tap.tapped,
                                                    result: tap.result, poiName: tap.poiName)
        log.miniatureTaps = (log.miniatureTaps ?? []) + [rounded]
    }

    /// The HUD instruction; only changes are kept.
    public mutating func recordHUD(t: Double, text: String, along: Float?) {
        guard text != lastHUDText else { return }
        lastHUDText = text
        log.prompts = (log.prompts ?? []) + [NavigationRunLog.PromptEvent(t: Self.round(t), kind: .hud, text: text, along: along)]
    }

    public mutating func recordSample(t: Double, position: SIMD3<Float>, lateral: Float, along: Float? = nil, headY: Float? = nil) {
        endTrackingGap(t: t)
        if let previousTime = lastSampleTime, lateral > offRouteDistance {
            log.offRouteSeconds += max(0, min(1, t - previousTime))
        }
        lastSampleTime = t
        if let last = lastPosition {
            let step = simd_distance(SIMD2(last.x, last.z), SIMD2(position.x, position.z))
            // Ignore jumps (alignment snaps) when summing the walked distance.
            if step < 1.5 { log.walkedDistance += step }
        }
        lastPosition = position
        log.maxLateral = max(log.maxLateral, lateral)
        if t - lastTraceTime >= traceInterval {
            lastTraceTime = t
            log.trace.append(.init(t: Self.round(t), x: position.x, z: position.z, lateral: lateral, y: position.y, along: along, headY: headY))
        }
    }

    public mutating func recordTrackingLost(t: Double) {
        if trackingLostSince == nil { trackingLostSince = t }
    }

    public mutating func recordReroute(t: Double, position: SIMD3<Float>, newRouteLength: Float) {
        log.reroutes.append(.init(t: Self.round(t), x: position.x, z: position.z, newRouteLength: newRouteLength))
    }

    /// Called whenever the relocalizer picks an alignment; logs anchor switches and large corrections.
    public mutating func recordAlignment(t: Double, anchorSwitched: Bool, current: simd_float4x4, target: simd_float4x4) {
        let offset = simd_distance(
            SIMD3(current.columns.3.x, current.columns.3.y, current.columns.3.z),
            SIMD3(target.columns.3.x, target.columns.3.y, target.columns.3.z)
        )
        let yaw = Self.yawDegrees(between: current, and: target)
        guard anchorSwitched || offset > largeCorrection else { return }
        // A large correction on the same anchor keeps being reported while blending; log it once a second.
        if !anchorSwitched, let last = log.alignmentEvents.last, !last.anchorSwitched, t - last.t < 1 { return }
        log.alignmentEvents.append(.init(t: Self.round(t), anchorSwitched: anchorSwitched, translationOffset: offset, yawOffsetDegrees: yaw))
    }

    public mutating func recordArrival(t: Double, distanceToTarget: Float) {
        guard log.arrivalSeconds == nil else { return }
        log.arrivalSeconds = Self.round(t)
        log.arrivalDistance = distanceToTarget
    }

    public mutating func recordGroundTruth(position: SIMD3<Float>) {
        log.groundTruthPosition = position
        log.groundTruthError = simd_distance(SIMD2(position.x, position.z), SIMD2(log.targetPosition.x, log.targetPosition.z))
    }

    public mutating func finish(outcome: NavigationRunLog.Outcome, t: Double, at date: Date = Date()) {
        endTrackingGap(t: t)
        log.outcome = log.arrivalSeconds != nil ? .arrived : outcome
        log.endedAt = date
    }

    private mutating func endTrackingGap(t: Double) {
        guard let since = trackingLostSince else { return }
        trackingLostSince = nil
        let duration = t - since
        if duration >= 0.3 {
            log.trackingGaps.append(.init(t: Self.round(since), duration: Self.round(duration)))
        }
    }

    static func round(_ v: Double) -> Double { (v * 100).rounded() / 100 }

    static func yawDegrees(between a: simd_float4x4, and b: simd_float4x4) -> Float {
        let fa = SIMD2(a.columns.2.x, a.columns.2.z), fb = SIMD2(b.columns.2.x, b.columns.2.z)
        guard simd_length(fa) > 1e-4, simd_length(fb) > 1e-4 else { return 0 }
        let angle = atan2(fa.x * fb.y - fa.y * fb.x, simd_dot(fa, fb))
        return abs(angle) * 180 / .pi
    }
}

// MARK: - Summary

/// Aggregate figures over a set of runs (shown in the app, also handy for comparing changes).
public struct NavigationRunSummary: Sendable, Equatable {
    public let runCount: Int
    public let arrivedCount: Int
    public let medianRelocalizeSeconds: Double?
    public let medianGroundTruthError: Float?
    public let maxGroundTruthError: Float?
    public let groundTruthCount: Int
    public let reroutesPerRun: Double
    public let trackingGapsPerRun: Double
    public let anchorSwitchesPerRun: Double
    public let medianMaxLateral: Float?
    public let totalWalked: Float

    public var arrivalRate: Double { runCount == 0 ? 0 : Double(arrivedCount) / Double(runCount) }

    public init(runs: [NavigationRunLog]) {
        let finished = runs.filter { $0.outcome != .inProgress }
        runCount = finished.count
        arrivedCount = finished.filter { $0.outcome == .arrived }.count
        medianRelocalizeSeconds = Self.median(finished.compactMap { $0.reusedAlignment ? nil : $0.relocalizeSeconds })
        let truths = finished.compactMap(\.groundTruthError)
        groundTruthCount = truths.count
        medianGroundTruthError = Self.median(truths)
        maxGroundTruthError = truths.max()
        let n = Double(max(1, finished.count))
        reroutesPerRun = Double(finished.reduce(0) { $0 + $1.reroutes.count }) / n
        trackingGapsPerRun = Double(finished.reduce(0) { $0 + $1.trackingGaps.count }) / n
        anchorSwitchesPerRun = Double(finished.reduce(0) { $0 + $1.alignmentEvents.filter(\.anchorSwitched).count }) / n
        medianMaxLateral = Self.median(finished.map(\.maxLateral))
        totalWalked = finished.reduce(0) { $0 + $1.walkedDistance }
    }

    static func median<T: BinaryFloatingPoint>(_ values: [T]) -> T? {
        guard !values.isEmpty else { return nil }
        let sorted = values.sorted()
        let mid = sorted.count / 2
        return sorted.count % 2 == 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2
    }
}

/// Stopwatch for the steps of setting off.
public struct StartClock {
    public private(set) var steps: [NavigationRunLog.StartStep] = []
    private var last = ProcessInfo.processInfo.systemUptime

    public init() {}

    /// Ends the step `name`, which began at the previous mark.
    public mutating func mark(_ name: String) {
        let now = ProcessInfo.processInfo.systemUptime
        steps.append(.init(name: name, milliseconds: ((now - last) * 10_000).rounded() / 10))
        last = now
    }
}

// MARK: - Store

/// One JSON file per run in `<root>/NavLogs`.
public struct NavigationLogStore: Sendable {
    public let directory: URL

    public init(rootURL: URL) {
        directory = rootURL.appendingPathComponent("NavLogs", isDirectory: true)
    }

    public static func defaultStore() -> NavigationLogStore {
        let documents = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        return NavigationLogStore(rootURL: documents)
    }

    private static let encoder: JSONEncoder = {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        encoder.dateEncodingStrategy = .iso8601
        return encoder
    }()

    private static let decoder: JSONDecoder = {
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601
        return decoder
    }()

    private func url(for log: NavigationRunLog) -> URL {
        let formatter = DateFormatter()
        formatter.locale = Locale(identifier: "en_US_POSIX")
        formatter.dateFormat = "yyyyMMdd-HHmmss"
        return directory.appendingPathComponent("\(formatter.string(from: log.startedAt))_\(log.id.uuidString.prefix(8)).json")
    }

    /// Writes (or overwrites) the file of this run.
    public func save(_ log: NavigationRunLog) throws {
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        try Self.encoder.encode(log).write(to: url(for: log), options: .atomic)
    }

    /// All runs, newest first (optionally only one map).
    public func loadAll(mapID: UUID? = nil) -> [NavigationRunLog] {
        let files = (try? FileManager.default.contentsOfDirectory(at: directory, includingPropertiesForKeys: nil)) ?? []
        return files
            .filter { $0.pathExtension == "json" }
            .compactMap { try? Self.decoder.decode(NavigationRunLog.self, from: Data(contentsOf: $0)) }
            .filter { mapID == nil || $0.mapID == mapID }
            .sorted { $0.startedAt > $1.startedAt }
    }

    public func deleteAll(mapID: UUID? = nil) {
        for log in loadAll(mapID: mapID) {
            try? FileManager.default.removeItem(at: url(for: log))
        }
    }

    /// All runs (optionally one map) bundled into one JSON array file for sharing.
    public func exportBundle(mapID: UUID? = nil, to url: URL) throws -> URL {
        try FileManager.default.createDirectory(at: url.deletingLastPathComponent(), withIntermediateDirectories: true)
        try Self.encoder.encode(loadAll(mapID: mapID)).write(to: url, options: .atomic)
        return url
    }
}
