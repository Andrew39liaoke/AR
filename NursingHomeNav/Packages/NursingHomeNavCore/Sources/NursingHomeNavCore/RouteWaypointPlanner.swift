import Foundation
import simd

/// A waypoint beacon placed along a route for 1:1 guidance.
public struct RouteMarker: Sendable, Equatable {
    public enum Role: Sendable, Equatable {
        /// On the corner itself (where the user actually turns); carries the upright turn sign.
        case turn(RouteManeuverKind)
        /// A few meters before a turn on a longer straight: "keep going straight up to the corner".
        case beforeTurn
        /// Shortly after a turn; confirms the new direction.
        case afterTurn
        /// Shortly before a floor step.
        case beforeStep
        /// Reassurance beacon on a long straight stretch.
        case straight

        /// Which marker survives when two candidates are too close together.
        var priority: Int {
            switch self {
            case .turn: return 3
            case .beforeStep: return 2
            case .beforeTurn, .afterTurn: return 1
            case .straight: return 0
            }
        }
    }

    public let role: Role
    public let distanceFromStart: Float
    public let position: SIMD3<Float>
    /// The marker stays visible until the user has progressed this far along the route
    /// (for a turn sign: until the user is past the corner itself).
    public let visibleUntil: Float

    public var turnKind: RouteManeuverKind? {
        if case .turn(let kind) = role { return kind }
        return nil
    }
}

/// Places waypoint beacons along a route:
/// - every turn gets a beacon on the corner itself carrying the turn sign (so the sign stands exactly where the
///   user has to turn, never on the straight before it), a plain beacon `beforeTurn` m ahead of it when the
///   straight leading there is long enough, and one `afterTurn` m past it (confirms the new direction);
///   close turns share beacons instead of stacking them,
/// - every floor step gets one beacon shortly before it,
/// - straight stretches longer than `maxGap` are filled with evenly spaced beacons, so there is always one
///   in sight on a long corridor,
/// - nothing is placed in the last `endClearance` m (the destination badge is there).
public struct RouteWaypointPlanner: Sendable {
    public var beforeTurn: Float
    public var afterTurn: Float
    public var beforeStep: Float
    public var maxGap: Float
    public var minSeparation: Float
    public var endClearance: Float
    public var minStartDistance: Float
    public var ignoreTurnsWithin: Float

    public init(
        beforeTurn: Float = 2.5,
        afterTurn: Float = 1.5,
        beforeStep: Float = 1.0,
        maxGap: Float = 6.0,
        minSeparation: Float = 1.2,
        endClearance: Float = 1.5,
        minStartDistance: Float = 0.8,
        ignoreTurnsWithin: Float = 1.2
    ) {
        self.beforeTurn = beforeTurn
        self.afterTurn = afterTurn
        self.beforeStep = beforeStep
        self.maxGap = maxGap
        self.minSeparation = minSeparation
        self.endClearance = endClearance
        self.minStartDistance = minStartDistance
        self.ignoreTurnsWithin = ignoreTurnsWithin
    }

    public func markers(for route: ProcessedRoute, maneuvers: [RouteManeuver]) -> [RouteMarker] {
        let total = route.totalLength
        guard total > 0.1 else { return [] }
        let lastAllowed = total - endClearance
        let sorted = maneuvers.sorted { $0.distanceFromStart < $1.distanceFromStart }
        // A kink right at the start comes from snapping the user onto the walkable area, not a real turn; one in
        // the last half meter is the approach to the destination badge. Neither gets a sign, so neither may leave
        // behind a "turn ahead" beacon pointing at nothing.
        let turns = sorted.filter {
            $0.kind.isTurn && $0.distanceFromStart >= ignoreTurnsWithin && $0.distanceFromStart < total - 0.5
        }

        struct Candidate { var role: RouteMarker.Role; var distance: Float; var visibleUntil: Float }
        var candidates: [Candidate] = []

        for (i, turn) in turns.enumerated() {
            let corner = turn.distanceFromStart
            let previousCorner = i > 0 ? turns[i - 1].distanceFromStart : -Float.greatestFiniteMagnitude
            let nextCorner = i + 1 < turns.count ? turns[i + 1].distanceFromStart : Float.greatestFiniteMagnitude
            candidates.append(Candidate(role: .turn(turn.kind), distance: corner, visibleUntil: corner + 0.8))
            // Plain beacon before the corner, only when the straight leading there is long enough.
            let before = corner - beforeTurn
            if before >= minStartDistance, before >= previousCorner + 1.0 {
                candidates.append(Candidate(role: .beforeTurn, distance: before, visibleUntil: before + 0.8))
            }
            // After the corner, unless the next turn's beacon follows right away.
            let after = corner + afterTurn
            if after < nextCorner - beforeTurn * 0.5 {
                candidates.append(Candidate(role: .afterTurn, distance: after, visibleUntil: after + 0.8))
            }
        }
        for step in sorted where step.kind.isStep {
            let d = max(min(step.distanceFromStart, minStartDistance), step.distanceFromStart - beforeStep)
            candidates.append(Candidate(role: .beforeStep, distance: d, visibleUntil: step.distanceFromStart + 0.3))
        }
        candidates = candidates.filter { $0.distance <= lastAllowed || ($0.role.priority == 3 && $0.distance < total - 0.5) }
        candidates.sort { $0.distance < $1.distance }

        // Merge candidates that are too close; the more important one wins. Two turn signs may sit closer
        // together (consecutive turns) as long as they are not on top of each other.
        var kept: [Candidate] = []
        for candidate in candidates {
            guard let last = kept.last else { kept.append(candidate); continue }
            let gap = candidate.distance - last.distance
            let bothTurns = last.role.priority == 3 && candidate.role.priority == 3
            if gap >= (bothTurns ? 0.5 : minSeparation) {
                kept.append(candidate)
            } else if candidate.role.priority > last.role.priority {
                kept[kept.count - 1] = Candidate(
                    role: candidate.role,
                    distance: candidate.distance,
                    visibleUntil: max(candidate.visibleUntil, last.visibleUntil)
                )
            } else {
                kept[kept.count - 1].visibleUntil = max(last.visibleUntil, candidate.visibleUntil)
            }
        }

        // Fill long stretches (from the start, between beacons, and up to the destination) evenly.
        var filled: [Candidate] = []
        var anchors: [Float] = [0] + kept.map(\.distance) + [total]
        anchors = anchors.sorted()
        for (a, b) in zip(anchors, anchors.dropFirst()) where b - a > maxGap {
            let count = Int((b - a) / maxGap)
            let spacing = (b - a) / Float(count + 1)
            for k in 1...count {
                let d = a + spacing * Float(k)
                guard d >= minStartDistance, d <= lastAllowed else { continue }
                filled.append(Candidate(role: .straight, distance: d, visibleUntil: d + 0.8))
            }
        }

        return (kept + filled)
            .sorted { $0.distance < $1.distance }
            .compactMap { c in
                guard let p = route.point(atDistance: c.distance) else { return nil }
                return RouteMarker(role: c.role, distanceFromStart: c.distance, position: p, visibleUntil: c.visibleUntil)
            }
    }
}
