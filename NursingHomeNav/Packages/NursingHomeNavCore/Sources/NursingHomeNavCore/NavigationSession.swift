import Foundation
import simd

// MARK: - Route geometry helpers

public extension ProcessedRoute {
    /// Point on the raw route polyline `distance` meters from the start (clamped to the route).
    func point(atDistance distance: Float) -> SIMD3<Float>? {
        guard let first = rawPoints.first else { return nil }
        guard rawPoints.count >= 2, distance > 0 else { return first }
        var remaining = distance
        for i in 0..<(rawPoints.count - 1) {
            let a = rawPoints[i], b = rawPoints[i + 1]
            let len = simd_distance(a, b)
            if remaining <= len, len > 1e-5 {
                return a + (b - a) * (remaining / len)
            }
            remaining -= len
        }
        return rawPoints.last
    }

    /// Horizontal unit direction of travel at `distance` meters from the start.
    func horizontalDirection(atDistance distance: Float) -> SIMD3<Float>? {
        guard rawPoints.count >= 2 else { return nil }
        var remaining = max(0, distance)
        var lastDirection: SIMD3<Float>?
        for i in 0..<(rawPoints.count - 1) {
            let a = rawPoints[i], b = rawPoints[i + 1]
            let len = simd_distance(a, b)
            let flat = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
            let flatLen = simd_length(flat)
            if flatLen > 1e-4 { lastDirection = flat / flatLen }
            if remaining <= len, let lastDirection { return lastDirection }
            remaining -= len
        }
        return lastDirection
    }
}

// MARK: - Maneuvers

public enum RouteManeuverKind: String, Sendable, Equatable {
    case slightLeft
    case turnLeft
    case slightRight
    case turnRight
    case uTurn
    case stepUp
    case stepDown
    /// A staircase (≥ 1 m rise, landings included) starts here; turns on its landings stay turn maneuvers.
    case stairsUp
    case stairsDown

    public var isTurn: Bool {
        switch self {
        case .stepUp, .stepDown, .stairsUp, .stairsDown: return false
        default: return true
        }
    }

    public var isStairs: Bool { self == .stairsUp || self == .stairsDown }

    public var isStep: Bool { !isTurn }

    /// Short spoken / displayed action, e.g. "左转".
    public var actionText: String {
        switch self {
        case .slightLeft: return "向左前方走"
        case .turnLeft: return "左转"
        case .slightRight: return "向右前方走"
        case .turnRight: return "右转"
        case .uTurn: return "掉头"
        case .stepUp: return "上台阶"
        case .stepDown: return "下台阶"
        case .stairsUp: return "上楼梯"
        case .stairsDown: return "下楼梯"
        }
    }
}

public struct RouteManeuver: Sendable, Equatable {
    public let kind: RouteManeuverKind
    public let position: SIMD3<Float>
    public let distanceFromStart: Float
    /// Horizontal travel direction after the maneuver (used to orient the turn marker).
    public let outgoingDirection: SIMD3<Float>
    /// A turn on a stairs landing (announced as "到平台后右转", shortly before the landing).
    public var onLanding: Bool

    public init(kind: RouteManeuverKind, position: SIMD3<Float>, distanceFromStart: Float, outgoingDirection: SIMD3<Float>,
                onLanding: Bool = false) {
        self.kind = kind
        self.position = position
        self.distanceFromStart = distanceFromStart
        self.outgoingDirection = outgoingDirection
        self.onLanding = onLanding
    }
}

/// Extracts turns and floor steps from a processed route for the guidance markers, HUD text and voice.
public struct RouteManeuverBuilder: Sendable {
    public var slightTurnDegrees: Float
    public var turnDegrees: Float
    public var uTurnDegrees: Float
    /// Route corners closer than this are merged into one maneuver (NavMesh paths often split a corner).
    public var mergeDistance: Float
    /// Height change over `stepWindow` that counts as a floor step.
    public var stepHeight: Float
    public var stepWindow: Float
    public var sampleSpacing: Float

    public init(
        slightTurnDegrees: Float = 35,
        turnDegrees: Float = 60,
        uTurnDegrees: Float = 150,
        mergeDistance: Float = 1.0,
        stepHeight: Float = 0.10,
        stepWindow: Float = 0.6,
        sampleSpacing: Float = 0.15
    ) {
        self.slightTurnDegrees = slightTurnDegrees
        self.turnDegrees = turnDegrees
        self.uTurnDegrees = uTurnDegrees
        self.mergeDistance = mergeDistance
        self.stepHeight = stepHeight
        self.stepWindow = stepWindow
        self.sampleSpacing = sampleSpacing
    }

    /// - Parameter floorHeight: optional floor height lookup (e.g. NavMesh polygon height). Path node heights
    ///   alone only change at nodes, so a step in the middle of a long straight segment needs the sampler.
    public func maneuvers(
        for route: ProcessedRoute,
        floorHeight: ((SIMD3<Float>) -> Float?)? = nil
    ) -> [RouteManeuver] {
        let points = route.rawPoints
        guard points.count >= 2 else { return [] }
        let flights = staircases(points)
        var result = turns(points, staircases: flights.map { ($0.start, $0.end) }).map { turn in
            var t = turn
            t.onLanding = flights.contains { turn.distanceFromStart >= $0.start && turn.distanceFromStart <= $0.end }
            return t
        }
        // One stairs maneuver per staircase instead of a step prompt every couple of metres along it.
        result += steps(route, floorHeight: floorHeight).filter { step in
            !flights.contains { step.distanceFromStart >= $0.start - 1.0 && step.distanceFromStart <= $0.end + 0.5 }
        }
        result += flights.map { f in
            RouteManeuver(
                kind: f.up ? .stairsUp : .stairsDown,
                position: f.position,
                distanceFromStart: f.start,
                outgoingDirection: f.direction
            )
        }
        return result.sorted { $0.distanceFromStart < $1.distanceFromStart }
    }

    /// Staircases along the route: runs of steep segments (slope ≥ `stairSlope`) in one direction, joined
    /// across flat landings shorter than `maxLandingLength`, rising or falling at least `minStaircaseRise`.
    public var stairSlope: Float = 0.22
    public var maxLandingLength: Float = 3.0
    public var minStaircaseRise: Float = 1.0

    public func staircases(_ points: [SIMD3<Float>]) -> [(start: Float, end: Float, up: Bool, position: SIMD3<Float>, direction: SIMD3<Float>)] {
        var result: [(start: Float, end: Float, up: Bool, position: SIMD3<Float>, direction: SIMD3<Float>)] = []
        var cumulative: Float = 0
        var current: (start: Float, end: Float, rise: Float, startIndex: Int)?
        for i in 0..<(points.count - 1) {
            let a = points[i], b = points[i + 1]
            let length = simd_distance(a, b)
            let horizontal = simd_distance(SIMD2(a.x, a.z), SIMD2(b.x, b.z))
            let dy = b.y - a.y
            let steep = abs(dy) >= 0.1 && (horizontal < 0.05 || abs(dy) / horizontal >= stairSlope)
            if steep {
                if var c = current, (c.rise >= 0) == (dy >= 0), cumulative - c.end <= maxLandingLength {
                    c.end = cumulative + length
                    c.rise += dy
                    current = c
                } else {
                    if let c = current { result += finished(c) }
                    current = (cumulative, cumulative + length, dy, i)
                }
            }
            cumulative += length
        }
        if let c = current { result += finished(c) }
        return result

        func finished(_ c: (start: Float, end: Float, rise: Float, startIndex: Int)) -> [(start: Float, end: Float, up: Bool, position: SIMD3<Float>, direction: SIMD3<Float>)] {
            guard abs(c.rise) >= minStaircaseRise else { return [] }
            let a = points[c.startIndex], b = points[c.startIndex + 1]
            var d = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
            let l = simd_length(d)
            d = l > 1e-3 ? d / l : SIMD3(0, 0, -1)
            return [(c.start, c.end, c.rise > 0, a, d)]
        }
    }

    /// Landing turns on stairs are gradual (the walked centreline rounds them off), so inside a staircase
    /// corners up to this far apart count as one turn.
    public var landingMergeDistance: Float = 2.5

    private func turns(_ points: [SIMD3<Float>], staircases: [(start: Float, end: Float)] = []) -> [RouteManeuver] {
        // Cumulative distances and horizontal directions of every segment.
        var cumulative: [Float] = [0]
        for i in 1..<points.count {
            cumulative.append(cumulative[i - 1] + simd_distance(points[i - 1], points[i]))
        }
        func flatDir(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> SIMD3<Float>? {
            let d = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
            let l = simd_length(d)
            return l > 0.05 ? d / l : nil
        }

        /// `at`: the point the merged turn is reported at (on stairs: the flattest corner, i.e. the landing).
        struct Corner { var index: Int; var angle: Float; var outDir: SIMD3<Float>; var at: Int }
        var corners: [Corner] = []
        guard points.count >= 3 else { return [] }
        for i in 1..<(points.count - 1) {
            guard let inDir = flatDir(points[i - 1], points[i]),
                  let outDir = flatDir(points[i], points[i + 1]) else { continue }
            // Positive = counter-clockwise seen from above (+Y) = left turn.
            let cross = inDir.z * outDir.x - inDir.x * outDir.z
            let dot = simd_clamp(simd_dot(inDir, outDir), -1, 1)
            let angle = atan2(cross, dot) * 180 / .pi
            if abs(angle) >= 8 { corners.append(Corner(index: i, angle: angle, outDir: outDir, at: i)) }
        }

        // Merge corners that are close together (one physical turn split into several path nodes).
        var merged: [Corner] = []
        for corner in corners {
            let onStairs = staircases.contains { cumulative[corner.index] >= $0.start - 0.5 && cumulative[corner.index] <= $0.end + 0.5 }
            if var last = merged.last,
               cumulative[corner.index] - cumulative[last.index] <= (onStairs ? landingMergeDistance : mergeDistance),
               (last.angle >= 0) == (corner.angle >= 0) {
                last.angle += corner.angle
                last.outDir = corner.outDir
                if onStairs, slope(around: corner.index) < slope(around: last.at) { last.at = corner.index }
                merged[merged.count - 1] = last
            } else {
                merged.append(corner)
            }
        }

        return merged.compactMap { corner in
            let magnitude = abs(corner.angle)
            guard magnitude >= slightTurnDegrees else { return nil }
            let left = corner.angle > 0
            let kind: RouteManeuverKind
            if magnitude >= uTurnDegrees {
                kind = .uTurn
            } else if magnitude >= turnDegrees {
                kind = left ? .turnLeft : .turnRight
            } else {
                kind = left ? .slightLeft : .slightRight
            }
            return RouteManeuver(
                kind: kind,
                position: points[corner.at],
                distanceFromStart: cumulative[corner.at],
                outgoingDirection: corner.outDir
            )
        }

        /// Mean steepness of the two segments meeting at point `i`.
        func slope(around i: Int) -> Float {
            var total: Float = 0
            for (a, b) in [(i - 1, i), (i, i + 1)] where a >= 0 && b < points.count {
                let h = simd_distance(SIMD2(points[a].x, points[a].z), SIMD2(points[b].x, points[b].z))
                total += abs(points[b].y - points[a].y) / max(h, 0.05)
            }
            return total
        }
    }

    private func steps(_ route: ProcessedRoute, floorHeight: ((SIMD3<Float>) -> Float?)?) -> [RouteManeuver] {
        let total = route.totalLength
        guard total > stepWindow else { return [] }
        let spacing = max(0.05, sampleSpacing)
        let count = Int(total / spacing) + 1
        var heights: [Float] = []
        var positions: [SIMD3<Float>] = []
        heights.reserveCapacity(count)
        for k in 0..<count {
            guard let p = route.point(atDistance: Float(k) * spacing) else { continue }
            positions.append(p)
            heights.append(floorHeight?(p) ?? p.y)
        }
        let window = max(1, Int((stepWindow / spacing).rounded()))
        guard heights.count > window else { return [] }

        var result: [RouteManeuver] = []
        var k = 0
        while k + window < heights.count {
            let dy = heights[k + window] - heights[k]
            if abs(dy) >= stepHeight {
                // Locate the sharpest rise inside the window.
                var bestJ = k
                var bestDelta: Float = 0
                for j in k..<(k + window) {
                    let delta = abs(heights[j + 1] - heights[j])
                    if delta > bestDelta { bestDelta = delta; bestJ = j }
                }
                let distance = Float(bestJ) * spacing + spacing * 0.5
                let pos = route.point(atDistance: distance) ?? positions[bestJ]
                result.append(RouteManeuver(
                    kind: dy > 0 ? .stepUp : .stepDown,
                    position: SIMD3(pos.x, max(heights[k], heights[k + window]), pos.z),
                    distanceFromStart: distance,
                    outgoingDirection: route.horizontalDirection(atDistance: distance) ?? SIMD3(0, 0, -1)
                ))
                k += window * 3 // one marker per step edge
            } else {
                k += 1
            }
        }
        return result
    }
}

// MARK: - Navigation session

/// One-shot event for voice prompts. Each is emitted once per route (re-armed after a reroute).
public enum NavigationAnnouncement: Sendable, Equatable {
    case maneuver(RouteManeuverKind)
    /// A staircase right after a turn that was not announced yet: both in one line.
    case turnThenStairs(turn: RouteManeuverKind, stairs: RouteManeuverKind)
    /// A turn on a stairs landing, said shortly before reaching the landing.
    case landingTurn(RouteManeuverKind)
    case approaching
    /// Entered the last couple of meters; carries where the destination is relative to the user ("右前方").
    case finalApproach(String)
    case arrived

    public var speechPriority: SpeechPriority {
        switch self {
        case .maneuver(let kind): return kind.isStep ? .safety : .guidance
        case .turnThenStairs, .landingTurn: return .safety
        case .approaching, .finalApproach, .arrived: return .guidance
        }
    }

    /// The line with what is known about the staircase added (`along`: where the user is on the route), or nil when
    /// this is not about stairs. Short, so that it is over before the first landing; the counts of the later flights
    /// and the turns follow at each landing, and the HUD shows the whole staircase.
    public func stairsText(profile: StairProfile, along: Float) -> String? {
        func foot(_ kind: RouteManeuverKind, after turn: RouteManeuverKind?) -> String {
            let way = turn.map { "\($0.actionText)，" } ?? ""
            let caution = profile.cautionText.map { "。\($0)" } ?? ""
            return "前面\(way)\(kind.actionText)，扶好扶手\(caution)。\(profile.spokenShapeText)"
        }
        switch self {
        case .maneuver(let kind) where kind.isStairs: return foot(kind, after: nil)
        case .turnThenStairs(let turn, let stairs): return foot(stairs, after: turn)
        case .landingTurn(let kind):
            guard let landing = profile.landingIndex(atOrAfter: along),
                  let next = profile.nextFlightText(afterLanding: landing) else { return nil }
            return "到平台后\(kind == .uTurn ? "转身" : kind.actionText)\(landing == 0 ? "，扶好扶手" : "")，\(next)"
        default: return nil
        }
    }
}

/// Precise guidance for the last meters: straight-line distance and where the destination is relative to the
/// way the user faces, so they can step onto a door or bed position instead of stopping "somewhere close".
public struct FinalApproach: Sendable, Equatable {
    /// Horizontal straight-line distance to the destination (m).
    public let distance: Float
    /// Destination direction relative to the user's facing, degrees; positive = to the left. Nil without a heading.
    public let bearingDegrees: Float?

    /// "正前方" / "左前方" / "左侧" / "身后" …
    public var directionText: String {
        guard let b = bearingDegrees else { return "前方" }
        let a = abs(b)
        let side = b > 0 ? "左" : "右"
        if a <= 25 { return "正前方" }
        if a <= 65 { return "\(side)前方" }
        if a <= 120 { return "\(side)侧" }
        return "身后"
    }
}

public struct NavigationUpdate: Sendable, Equatable {
    public let distanceAlongRoute: Float
    public let remainingDistance: Float
    public let lateralDistanceFromRoute: Float
    public let nextManeuver: RouteManeuver?
    public let distanceToNextManeuver: Float?
    /// `-1` turn left, `+1` turn right, `0` facing along the route.
    public let turnAroundHint: Int
    public let isApproaching: Bool
    /// Set within `finalApproachDistance` of the destination (until arrival).
    public let finalApproach: FinalApproach?
    public let hasArrived: Bool
    public let needsReroute: Bool
    public let instruction: String
    public let announcements: [NavigationAnnouncement]
}

/// Pure state machine for one walk to a destination: progress, debounced off-route detection, debounced
/// arrival, turn/step prompts and the HUD instruction. Time is passed in so it is fully testable.
public struct NavigationSession: Sendable {
    public struct Configuration: Sendable {
        public var offRouteDistance: Float = 1.2
        public var offRouteDuration: TimeInterval = 2.0
        public var minRerouteInterval: TimeInterval = 3.0
        /// Standing within this radius counts as arrived after `arrivalDwell`.
        public var arrivalHorizontal: Float = 0.5
        public var arrivalVertical: Float = 0.6
        public var arrivalDwell: TimeInterval = 0.6
        /// Stopping a little short (e.g. in front of a door) also counts after a longer `arrivalNearDwell`.
        public var arrivalNearHorizontal: Float = 0.9
        public var arrivalNearDwell: TimeInterval = 2.5
        public var approachDistance: Float = 3.0
        /// Below this straight-line distance the guidance switches to precise final-approach directions.
        public var finalApproachDistance: Float = 2.0
        public var turnAnnounceDistance: Float = 4.0
        public var stepAnnounceDistance: Float = 3.0
        /// Stairs are announced this far ahead even with a turn in between, so the line is over on the first steps.
        public var stairsAnnounceDistance: Float = 3.5
        /// Landing turns: said shortly before the landing (earlier would be mid-flight, too soon to act on).
        public var landingTurnAnnounceDistance: Float = 1.5
        public var turnAroundStartDegrees: Float = 70
        public var turnAroundStopDegrees: Float = 45

        public init() {}

        /// Whether a walk to `goal` is pointless because the user already stands there. Height counts too: a
        /// spot on the storey right above or below is at the same X, Z but a whole staircase away.
        public func isAlreadyAt(_ goal: SIMD3<Float>, feet: SIMD3<Float>) -> Bool {
            feet.horizontalDistance(to: goal) <= arrivalHorizontal && abs(feet.y - goal.y) <= arrivalVertical
        }
    }

    public let targetID: UUID
    public let targetName: String
    public let configuration: Configuration
    public private(set) var route: ProcessedRoute
    public private(set) var maneuvers: [RouteManeuver]
    public private(set) var hasArrived = false
    public private(set) var rerouteCount = 0

    private let processor = PathPostProcessor()
    private var lastRouteTime: TimeInterval
    private var offRouteSince: TimeInterval?
    private var arrivalSince: TimeInterval?
    private var nearArrivalSince: TimeInterval?
    private var announcedFinalApproach = false
    private var finalApproach: FinalApproach?
    private var announcedManeuverDistances: Set<Int> = []
    private var announcedApproach = false
    private var turnAroundHint = 0
    /// Route stretches over stairs: only the steps are talked about there, "快到了" waits until the last one.
    private var stairStretches: [ClosedRange<Float>] = []

    public init(
        targetID: UUID,
        targetName: String,
        route: ProcessedRoute,
        maneuvers: [RouteManeuver],
        now: TimeInterval,
        configuration: Configuration = Configuration()
    ) {
        self.targetID = targetID
        self.targetName = targetName
        self.route = route
        self.maneuvers = maneuvers
        self.lastRouteTime = now
        self.configuration = configuration
        self.stairStretches = Self.stairStretches(of: route)
    }

    private static func stairStretches(of route: ProcessedRoute) -> [ClosedRange<Float>] {
        guard route.rawPoints.count >= 2 else { return [] }
        return RouteManeuverBuilder().staircases(route.rawPoints).map { $0.start...max($0.start, $0.end) }
    }

    public var destination: SIMD3<Float>? { route.destination }

    /// Installs a recomputed route (after `needsReroute`) and re-arms its prompts.
    public mutating func replaceRoute(_ route: ProcessedRoute, maneuvers: [RouteManeuver], now: TimeInterval) {
        self.route = route
        self.maneuvers = maneuvers
        stairStretches = Self.stairStretches(of: route)
        lastRouteTime = now
        offRouteSince = nil
        announcedManeuverDistances = []
        announcedApproach = false
        announcedFinalApproach = false
        rerouteCount += 1
    }

    /// Call when a reroute was attempted but failed, so it is not retried every tick.
    public mutating func markRerouteAttempted(now: TimeInterval) {
        lastRouteTime = now
        offRouteSince = nil
    }

    public mutating func update(
        userFloorPosition: SIMD3<Float>,
        userForward: SIMD3<Float>? = nil,
        now: TimeInterval
    ) -> NavigationUpdate {
        let config = configuration
        guard let destination = route.destination, route.rawPoints.count >= 2 else {
            hasArrived = true
            return makeUpdate(along: 0, remaining: 0, lateral: 0, next: nil, approaching: true, reroute: false, announcements: [.arrived])
        }
        if hasArrived {
            return makeUpdate(along: route.totalLength, remaining: 0, lateral: 0, next: nil, approaching: true, reroute: false, announcements: [])
        }

        let progress = processor.evaluateProgress(userFloorPosition: userFloorPosition, along: route)
        let along = max(0, route.totalLength - progress.remainingDistance)
        let remaining = max(0, route.totalLength - along)
        var announcements: [NavigationAnnouncement] = []
        let onStairs = stairStretches.contains { $0.lowerBound <= along && along < $0.upperBound - 0.05 }

        // Arrival: on the spot for a short dwell (walking past does not count), or stopped just short of it
        // for a longer one (the user waits in front of the door / bed instead of stepping onto the exact point).
        let horizontal = userFloorPosition.horizontalDistance(to: destination)
        let vertical = abs(userFloorPosition.y - destination.y)
        let levelOK = vertical <= config.arrivalVertical
        if levelOK && horizontal <= config.arrivalHorizontal {
            if arrivalSince == nil { arrivalSince = now }
        } else {
            arrivalSince = nil
        }
        if levelOK && horizontal <= config.arrivalNearHorizontal {
            if nearArrivalSince == nil { nearArrivalSince = now }
        } else {
            nearArrivalSince = nil
        }
        let onSpot = arrivalSince.map { now - $0 >= config.arrivalDwell } ?? false
        let stoppedShort = nearArrivalSince.map { now - $0 >= config.arrivalNearDwell } ?? false
        if onSpot || stoppedShort {
            hasArrived = true
            turnAroundHint = 0
            finalApproach = nil
            return makeUpdate(along: route.totalLength, remaining: 0, lateral: progress.lateralDistanceFromRoute, next: nil, approaching: true, reroute: false, announcements: [.arrived])
        }

        // Final approach: straight-line distance + relative direction instead of route instructions.
        if levelOK && (horizontal <= config.finalApproachDistance || remaining <= config.finalApproachDistance) {
            var bearing: Float?
            if let forward = userForward {
                let f = SIMD3<Float>(forward.x, 0, forward.z)
                let d = SIMD3<Float>(destination.x - userFloorPosition.x, 0, destination.z - userFloorPosition.z)
                let fl = simd_length(f), dl = simd_length(d)
                if fl > 1e-3, dl > 1e-3 {
                    let fn = f / fl, dn = d / dl
                    let cross = fn.z * dn.x - fn.x * dn.z
                    bearing = atan2(cross, simd_clamp(simd_dot(fn, dn), -1, 1)) * 180 / .pi
                }
            }
            finalApproach = FinalApproach(distance: horizontal, bearingDegrees: bearing)
            if !announcedFinalApproach, !onStairs {
                announcedFinalApproach = true
                announcedApproach = true // the 3 m "ahead" prompt would now be redundant
                announcements.append(.finalApproach(finalApproach!.directionText))
            }
        } else {
            finalApproach = nil
        }

        // Off-route: sustained lateral error, rate-limited.
        var reroute = false
        if progress.lateralDistanceFromRoute > config.offRouteDistance {
            if offRouteSince == nil { offRouteSince = now }
            if let since = offRouteSince,
               now - since >= config.offRouteDuration,
               now - lastRouteTime >= config.minRerouteInterval {
                reroute = true
            }
        } else {
            offRouteSince = nil
        }

        // Next maneuver still ahead (kept while the user is right on it).
        let next = maneuvers.first { $0.distanceFromStart > along - 0.3 }
        let distanceToNext = next.map { max(0, $0.distanceFromStart - along) }
        func key(_ m: RouteManeuver) -> Int { Int((m.distanceFromStart * 10).rounded()) }
        // Stairs first: turns just before them are part of that line (or left to the HUD when slight).
        if !onStairs, let stairs = maneuvers.first(where: { $0.kind.isStairs && $0.distanceFromStart > along - 0.3 }),
           stairs.distanceFromStart - along <= config.stairsAnnounceDistance, !announcedManeuverDistances.contains(key(stairs)) {
            let turns = maneuvers.filter {
                $0.kind.isTurn && $0.distanceFromStart > along - 0.3 && $0.distanceFromStart < stairs.distanceFromStart
                    && !announcedManeuverDistances.contains(key($0))
            }
            announcedManeuverDistances.formUnion((turns + [stairs]).map(key))
            if let turn = turns.first(where: { $0.kind != .slightLeft && $0.kind != .slightRight }) {
                announcements.append(.turnThenStairs(turn: turn.kind, stairs: stairs.kind))
            } else {
                announcements.append(.maneuver(stairs.kind))
            }
        }
        if let next, let d = distanceToNext {
            let limit = next.onLanding ? config.landingTurnAnnounceDistance
                : (next.kind.isStep ? config.stepAnnounceDistance : config.turnAnnounceDistance)
            // A turn past the top / foot waits until the last step is taken.
            if d <= limit, !next.kind.isStairs, next.onLanding || !onStairs, !announcedManeuverDistances.contains(key(next)) {
                announcedManeuverDistances.insert(key(next))
                announcements.append(next.onLanding ? .landingTurn(next.kind) : .maneuver(next.kind))
            }
        }

        let approaching = remaining <= config.approachDistance
        if approaching, !onStairs, !announcedApproach, (distanceToNext ?? .greatestFiniteMagnitude) > remaining - 0.5 {
            announcedApproach = true
            announcements.append(.approaching)
        }

        // Turn-around hint with hysteresis.
        if let forward = userForward, let routeDir = route.horizontalDirection(atDistance: along + 0.8) {
            let f = SIMD3<Float>(forward.x, 0, forward.z)
            let fl = simd_length(f)
            if fl > 1e-3 {
                let fn = f / fl
                let cross = fn.z * routeDir.x - fn.x * routeDir.z
                let angle = atan2(cross, simd_clamp(simd_dot(fn, routeDir), -1, 1)) * 180 / .pi
                if turnAroundHint == 0, abs(angle) > config.turnAroundStartDegrees {
                    turnAroundHint = angle > 0 ? -1 : 1
                } else if turnAroundHint != 0, abs(angle) < config.turnAroundStopDegrees {
                    turnAroundHint = 0
                }
            }
        }

        return makeUpdate(
            along: along,
            remaining: remaining,
            lateral: progress.lateralDistanceFromRoute,
            next: next,
            approaching: approaching,
            reroute: reroute,
            announcements: announcements
        )
    }

    private func makeUpdate(
        along: Float,
        remaining: Float,
        lateral: Float,
        next: RouteManeuver?,
        approaching: Bool,
        reroute: Bool,
        announcements: [NavigationAnnouncement]
    ) -> NavigationUpdate {
        let distanceToNext = next.map { max(0, $0.distanceFromStart - along) }
        return NavigationUpdate(
            distanceAlongRoute: along,
            remainingDistance: remaining,
            lateralDistanceFromRoute: lateral,
            nextManeuver: next,
            distanceToNextManeuver: distanceToNext,
            turnAroundHint: hasArrived ? 0 : turnAroundHint,
            isApproaching: approaching,
            finalApproach: hasArrived ? nil : finalApproach,
            hasArrived: hasArrived,
            needsReroute: reroute,
            instruction: instruction(remaining: remaining, next: next, distanceToNext: distanceToNext, approaching: approaching),
            announcements: announcements
        )
    }

    private func instruction(remaining: Float, next: RouteManeuver?, distanceToNext: Float?, approaching: Bool) -> String {
        if hasArrived { return "已到达 \(targetName)" }
        if let f = finalApproach {
            if f.directionText == "身后" { return "目的地在身后，请转身" }
            return String(format: "目的地在%@ %.1f 米", f.directionText, f.distance)
        }
        if turnAroundHint != 0 { return turnAroundHint < 0 ? "请向左转身" : "请向右转身" }
        if let next, let d = distanceToNext {
            if next.kind.isStep, d <= configuration.stepAnnounceDistance {
                switch next.kind {
                case .stairsUp: return "前方上楼梯，请扶好扶手"
                case .stairsDown: return "前方下楼梯，请扶好扶手"
                case .stepUp: return "前方台阶向上，请小心"
                default: return "前方台阶向下，请小心"
                }
            }
            if next.onLanding, next.kind.isTurn, d <= 4 {
                // Already on the landing (or about to step onto it): "在平台上右转".
                let place = d <= 1.0 ? "在平台上" : "到平台后"
                return next.kind == .uTurn ? "\(place)转身，继续走楼梯" : "\(place)\(next.kind.actionText)"
            }
            if next.kind.isTurn, d < remaining - 0.5 {
                if d < 1.0 { return "现在\(next.kind.actionText)" }
                if d <= 15 { return "\(Self.meters(d)) 米后\(next.kind.actionText)" }
            }
        }
        if approaching { return "目的地就在前方" }
        let toTurn = next?.kind.isTurn == true ? distanceToNext : nil
        let straight = min(remaining, toTurn ?? remaining)
        return "直行 \(Self.meters(straight)) 米"
    }

    static func meters(_ d: Float) -> Int { max(1, Int(d.rounded())) }

    /// Spoken text for an announcement.
    public func spokenText(for announcement: NavigationAnnouncement) -> String {
        switch announcement {
        case .maneuver(let kind):
            switch kind {
            case .stepUp: return "前方有台阶向上，请小心"
            case .stepDown: return "前方有台阶向下，请小心"
            case .stairsUp: return "前方要上楼梯，请扶好扶手，慢慢走"
            case .stairsDown: return "前方要下楼梯，请扶好扶手，慢慢走"
            default: return "前方\(kind.actionText)"
            }
        case .turnThenStairs(let turn, let stairs):
            return "前方\(turn.actionText)，然后\(stairs.actionText)，请扶好扶手"
        case .landingTurn(let kind):
            return kind == .uTurn ? "到平台后转身，继续走楼梯" : "到平台后\(kind.actionText)"
        case .approaching: return "目的地就在前方"
        case .finalApproach(let direction):
            return direction == "身后" ? "目的地在您身后，请转身" : "目的地就在\(direction)"
        case .arrived: return "已到达\(targetName)"
        }
    }
}

// MARK: - Floor position

public extension NavMeshWalkableRegion {
    /// The user's feet on the main floor island, from the head position in map coordinates.
    /// `eyeHeight` is a rough guess (standing ≈ 1.55 m, wheelchair ≈ 1.2 m); the vertical tolerance covers both.
    func userFloorPosition(headInMap: SIMD3<Float>, eyeHeight: Float = 1.55) -> SIMD3<Float>? {
        nearestPoint(
            to: headInMap - SIMD3(0, eyeHeight, 0),
            kinds: [.main],
            maxHorizontalDistance: 1.0,
            maxVerticalDistance: 0.85
        )?.point
    }

    /// Main-floor height under `p` (NavMesh polygon height), for step detection and drawing on the floor.
    func mainFloorHeight(at p: SIMD3<Float>) -> Float? {
        nearestPoint(to: p, kinds: [.main], maxHorizontalDistance: 0.35, maxVerticalDistance: 0.6)?.point.y
    }
}
