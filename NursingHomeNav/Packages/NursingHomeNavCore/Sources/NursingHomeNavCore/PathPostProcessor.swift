import Foundation
import simd

/// Processed route ready for AR arrow rendering, progress tracking, and off-route detection.
public struct ProcessedRoute: Sendable, Equatable {
    public let rawPoints: [SIMD3<Float>]
    public let waypoints: [NavigationWaypoint]
    public let totalLength: Float

    public init(rawPoints: [SIMD3<Float>], waypoints: [NavigationWaypoint], totalLength: Float) {
        self.rawPoints = rawPoints
        self.waypoints = waypoints
        self.totalLength = totalLength
    }

    public var destination: SIMD3<Float>? {
        rawPoints.last ?? waypoints.last?.position
    }
}

/// Real-time evaluation of user progress along an active `ProcessedRoute`.
public struct RouteProgress: Sendable, Equatable {
    public let activeWaypointIndex: Int
    public let remainingDistance: Float
    public let lateralDistanceFromRoute: Float
    public let isOffRoute: Bool
    public let hasArrived: Bool
    public let currentSegmentKind: PathSegmentKind

    public init(
        activeWaypointIndex: Int,
        remainingDistance: Float,
        lateralDistanceFromRoute: Float,
        isOffRoute: Bool,
        hasArrived: Bool,
        currentSegmentKind: PathSegmentKind
    ) {
        self.activeWaypointIndex = activeWaypointIndex
        self.remainingDistance = remainingDistance
        self.lateralDistanceFromRoute = lateralDistanceFromRoute
        self.isOffRoute = isOffRoute
        self.hasArrived = hasArrived
        self.currentSegmentKind = currentSegmentKind
    }
}

/// Post-processes raw path nodes into uniformly spaced arrow waypoints and tracks user progress.
public struct PathPostProcessor: Sendable {
    public let arrowSpacing: Float
    public let stairSlopeThreshold: Float
    public let offRouteThreshold: Float
    public let arrivalHorizontalThreshold: Float
    public let arrivalVerticalThreshold: Float

    public init(
        arrowSpacing: Float = 0.65,
        stairSlopeThreshold: Float = 0.22,
        offRouteThreshold: Float = 1.2,
        arrivalHorizontalThreshold: Float = 0.8,
        arrivalVerticalThreshold: Float = 0.6
    ) {
        self.arrowSpacing = arrowSpacing
        self.stairSlopeThreshold = stairSlopeThreshold
        self.offRouteThreshold = offRouteThreshold
        self.arrivalHorizontalThreshold = arrivalHorizontalThreshold
        self.arrivalVerticalThreshold = arrivalVerticalThreshold
    }

    public func process(rawPoints: [SIMD3<Float>]) -> ProcessedRoute {
        let deduped = deduplicate(rawPoints)
        guard deduped.count >= 2 else {
            return ProcessedRoute(rawPoints: deduped, waypoints: [], totalLength: 0)
        }

        let spacing = max(0.25, arrowSpacing)
        var waypoints: [NavigationWaypoint] = []
        var cumulativeDistance: Float = 0
        var distanceSinceLastSample: Float = spacing // Force emission near the beginning.

        for i in 0..<(deduped.count - 1) {
            let p0 = deduped[i]
            let p1 = deduped[i + 1]
            let delta = p1 - p0
            let segLen = simd_length(delta)
            guard segLen > 1e-4 else { continue }

            let dir = delta / segLen
            let segmentKind = classifySegment(from: p0, to: p1)
            var cursor: Float = 0

            while cursor < segLen {
                let needed = spacing - distanceSinceLastSample
                if cursor + needed <= segLen {
                    cursor += needed
                    let point = p0 + dir * cursor
                    let distFromStart = cumulativeDistance + cursor
                    waypoints.append(
                        NavigationWaypoint(
                            position: point,
                            forward: dir,
                            segmentKind: segmentKind,
                            distanceFromStart: distFromStart
                        )
                    )
                    distanceSinceLastSample = 0
                } else {
                    distanceSinceLastSample += (segLen - cursor)
                    cursor = segLen
                }
            }
            cumulativeDistance += segLen
        }

        // Ensure final waypoint points cleanly to destination if last sample was far back.
        if let lastRaw = deduped.last, let prevRaw = deduped.dropLast().last {
            let lastDist = waypoints.last.map { simd_distance($0.position, lastRaw) } ?? Float.greatestFiniteMagnitude
            if lastDist > spacing * 0.4 {
                let delta = lastRaw - prevRaw
                let len = max(1e-4, simd_length(delta))
                waypoints.append(
                    NavigationWaypoint(
                        position: lastRaw,
                        forward: delta / len,
                        segmentKind: classifySegment(from: prevRaw, to: lastRaw),
                        distanceFromStart: cumulativeDistance
                    )
                )
            }
        }

        return ProcessedRoute(
            rawPoints: deduped,
            waypoints: waypoints,
            totalLength: cumulativeDistance
        )
    }

    public func evaluateProgress(
        userFloorPosition: SIMD3<Float>,
        along route: ProcessedRoute
    ) -> RouteProgress {
        guard route.rawPoints.count >= 2, let destination = route.destination else {
            return RouteProgress(
                activeWaypointIndex: 0,
                remainingDistance: 0,
                lateralDistanceFromRoute: 0,
                isOffRoute: false,
                hasArrived: true,
                currentSegmentKind: .flatCorridor
            )
        }

        let horizontalToGoal = userFloorPosition.horizontalDistance(to: destination)
        let verticalToGoal = abs(userFloorPosition.y - destination.y)
        let hasArrived = horizontalToGoal <= arrivalHorizontalThreshold && verticalToGoal <= arrivalVerticalThreshold

        var bestDistance = Float.greatestFiniteMagnitude
        var bestProgressAlongRoute: Float = 0
        var bestKind: PathSegmentKind = .flatCorridor
        var cumulative: Float = 0

        for i in 0..<(route.rawPoints.count - 1) {
            let a = route.rawPoints[i]
            let b = route.rawPoints[i + 1]
            let ab = b - a
            let lenSq = simd_length_squared(ab)
            let segLen = sqrt(lenSq)
            guard segLen > 1e-4 else { continue }

            let t = simd_clamp(simd_dot(userFloorPosition - a, ab) / lenSq, 0, 1)
            let closest = a + ab * t
            let dist = simd_distance(userFloorPosition, closest)
            if dist < bestDistance {
                bestDistance = dist
                bestProgressAlongRoute = cumulative + segLen * t
                bestKind = classifySegment(from: a, to: b)
            }
            cumulative += segLen
        }

        let remaining = max(0, route.totalLength - bestProgressAlongRoute)
        let activeIdx = route.waypoints.firstIndex { $0.distanceFromStart >= bestProgressAlongRoute + 0.35 }
            ?? max(0, route.waypoints.count - 1)

        return RouteProgress(
            activeWaypointIndex: activeIdx,
            remainingDistance: hasArrived ? 0 : remaining,
            lateralDistanceFromRoute: bestDistance,
            isOffRoute: !hasArrived && bestDistance > offRouteThreshold,
            hasArrived: hasArrived,
            currentSegmentKind: bestKind
        )
    }

    private func deduplicate(_ points: [SIMD3<Float>]) -> [SIMD3<Float>] {
        var result: [SIMD3<Float>] = []
        for point in points where point.isAllFinite {
            if let last = result.last, simd_distance(last, point) < 0.05 {
                continue
            }
            result.append(point)
        }
        return result
    }

    private func classifySegment(from a: SIMD3<Float>, to b: SIMD3<Float>) -> PathSegmentKind {
        let dy = b.y - a.y
        let horiz = a.horizontalDistance(to: b)
        guard horiz > 0.05 else {
            if dy > 0.15 { return .stairsUp }
            if dy < -0.15 { return .stairsDown }
            return .flatCorridor
        }
        let slope = abs(dy) / horiz
        if slope >= stairSlopeThreshold && abs(dy) >= 0.10 {
            return dy > 0 ? .stairsUp : .stairsDown
        }
        return .flatCorridor
    }
}
