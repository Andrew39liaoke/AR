import Foundation
import simd

/// A walked connection between two mapped floors (stairs now; elevators later), extracted from the scan
/// trajectory. Navigation joins the two floors' NavMesh islands with it instead of relying on the stairs
/// being connected inside the NavMesh (LiDAR flattens stairs into ramps that are often broken or too steep).
public struct FloorConnection: Codable, Sendable, Equatable, Identifiable {
    public enum Kind: String, Codable, Sendable { case stairs, elevator }

    public let id: UUID
    public var kind: Kind
    public let lowerFloorID: Int
    public let upperFloorID: Int
    /// Where the stairs start on the lower floor / end on the upper floor (floor height, map space).
    public let bottom: SIMD3<Float>
    public let top: SIMD3<Float>
    /// Centreline from `bottom` to `top` at foot height: the mean of every walked traversal, so walking up
    /// on one side and down on the other averages to the middle of the stairs.
    public let path: [SIMD3<Float>]
    /// Intermediate landings (centre, foot height), bottom to top.
    public let landings: [SIMD3<Float>]
    /// Turn at each landing when walking up, in degrees: positive = right, negative = left. Same count as
    /// `landings`; ±180 is a U-turn.
    public let turnsAtLandings: [Float]
    /// How many times the scan walked these stairs (either direction).
    public let traversalCount: Int

    public init(
        id: UUID = UUID(),
        kind: Kind = .stairs,
        lowerFloorID: Int,
        upperFloorID: Int,
        bottom: SIMD3<Float>,
        top: SIMD3<Float>,
        path: [SIMD3<Float>],
        landings: [SIMD3<Float>] = [],
        turnsAtLandings: [Float] = [],
        traversalCount: Int
    ) {
        self.id = id
        self.kind = kind
        self.lowerFloorID = lowerFloorID
        self.upperFloorID = upperFloorID
        self.bottom = bottom
        self.top = top
        self.path = path
        self.landings = landings
        self.turnsAtLandings = turnsAtLandings
        self.traversalCount = traversalCount
    }

    /// Walking length along `path`.
    public var length: Float {
        zip(path, path.dropFirst()).reduce(0) { $0 + simd_distance($1.0, $1.1) }
    }

    public var rise: Float { top.y - bottom.y }
}

/// Assigns floors to the scan trajectory, anchors and POIs, and extracts stair connections.
///
/// Uses the recorded head height, not the trajectory's floor estimate: on stairs the scan-time floor estimate
/// snaps to whatever floor-like plane (a landing) lies at eye height below the head, while head height minus the
/// walker's eye height follows the stairs smoothly.
public enum FloorTopology {
    public struct Configuration: Sendable {
        /// A foot height within this of a floor's elevation is "on that floor".
        public var floorBand: Float = 0.3
        public var defaultEyeHeight: Float = 1.55
        /// Traversals whose bottoms and tops are both within this are the same stairs.
        public var mergeRadius: Float = 2.5
        /// Consecutive samples further apart than this (horizontal m / s) break a traversal (resume scans, jumps).
        public var maxStepDistance: Float = 3
        public var maxStepInterval: TimeInterval = 10
        /// Samples per resampled traversal.
        public var pathSamples = 40
        /// Landing: consecutive centreline segments flatter than this (rise / run) over at least `minLandingRun`.
        public var landingMaxSlope: Float = 0.2
        public var minLandingRun: Float = 0.5

        public init() {}
    }

    public struct Result: Sendable {
        public let trajectory: [WalkedTrajectoryPoint]
        public let connections: [FloorConnection]
        public let eyeHeight: Float
    }

    /// Floor whose elevation is closest to `y`.
    public static func nearestFloor(toY y: Float, floors: [FloorCluster]) -> FloorCluster? {
        floors.min { abs($0.baseElevationY - y) < abs($1.baseElevationY - y) }
    }

    /// The walker's typical eye height above the floor: median of head height above the trajectory's floor
    /// estimate, over samples that sit on a mapped floor at a plausible standing height.
    public static func eyeHeight(of trajectory: [WalkedTrajectoryPoint], floors: [FloorCluster], configuration: Configuration = Configuration()) -> Float {
        let samples = trajectory.compactMap { p -> Float? in
            guard let head = p.headYInMap,
                  floors.contains(where: { abs($0.baseElevationY - p.positionInMap.y) < 0.1 }) else { return nil }
            let eye = head - p.positionInMap.y
            return (1.2...1.9).contains(eye) ? eye : nil
        }.sorted()
        return samples.isEmpty ? configuration.defaultEyeHeight : samples[samples.count / 2]
    }

    /// Floor assignment for every trajectory sample (`floorID`, `isOnStairs`) plus the stair connections walked.
    public static func analyze(
        trajectory: [WalkedTrajectoryPoint],
        floors: [FloorCluster],
        configuration: Configuration = Configuration()
    ) -> Result {
        let floors = floors.sorted { $0.baseElevationY < $1.baseElevationY }
        guard !floors.isEmpty, !trajectory.isEmpty else {
            return Result(trajectory: trajectory, connections: [], eyeHeight: configuration.defaultEyeHeight)
        }
        let eye = eyeHeight(of: trajectory, floors: floors, configuration: configuration)
        let foot = trajectory.map { p in p.headYInMap.map { $0 - eye } ?? p.positionInMap.y }
        let onFloor: [Int?] = foot.map { y in
            floors.indices.first { abs(floors[$0].baseElevationY - y) <= configuration.floorBand }
        }

        // Runs between consecutive on-floor samples. A run that leaves floor A and arrives on floor B is a
        // traversal; one that comes back to A (crouching, a ramp) is not.
        var traversals: [(from: Int, to: Int, fromFloor: Int, toFloor: Int)] = []
        var last: (index: Int, floor: Int)?
        for i in trajectory.indices {
            guard let f = onFloor[i] else { continue }
            if let l = last, l.floor != f, isContinuous(trajectory, l.index, i, configuration) {
                traversals.append((l.index, i, l.floor, f))
            }
            last = (i, f)
        }

        var stairs = Set<Int>()
        for t in traversals { for i in (t.from + 1)..<t.to { stairs.insert(i) } }
        let annotated = trajectory.indices.map { i -> WalkedTrajectoryPoint in
            let p = trajectory[i]
            let floor = onFloor[i].map { floors[$0] } ?? nearestFloor(toY: foot[i], floors: floors)!
            return WalkedTrajectoryPoint(
                positionInMap: p.positionInMap,
                floorID: floor.id,
                roomID: p.roomID,
                headYInMap: p.headYInMap,
                capturedAt: p.capturedAt,
                isOnStairs: stairs.contains(i)
            )
        }

        // Each traversal as a bottom → top polyline at foot height, resampled by arc length.
        struct Traversal { let lower: Int; let upper: Int; let samples: [SIMD3<Float>] }
        let walked: [Traversal] = traversals.compactMap { t in
            let lower = min(t.fromFloor, t.toFloor), upper = max(t.fromFloor, t.toFloor)
            var points: [SIMD3<Float>] = (t.from...t.to).map { i in
                let p = trajectory[i].positionInMap
                let y = i == t.from ? floors[t.fromFloor].baseElevationY
                    : i == t.to ? floors[t.toFloor].baseElevationY : foot[i]
                return SIMD3(p.x, y, p.z)
            }
            if t.fromFloor > t.toFloor { points.reverse() }
            guard let samples = resample(points, count: configuration.pathSamples) else { return nil }
            return Traversal(lower: lower, upper: upper, samples: samples)
        }

        // Same stairs: same floor pair, bottoms and tops close.
        var groups: [[Traversal]] = []
        for t in walked {
            if let g = groups.firstIndex(where: { group in
                let r = group[0]
                return r.lower == t.lower && r.upper == t.upper
                    && horizontalDistance(r.samples.first!, t.samples.first!) <= configuration.mergeRadius
                    && horizontalDistance(r.samples.last!, t.samples.last!) <= configuration.mergeRadius
            }) {
                groups[g].append(t)
            } else {
                groups.append([t])
            }
        }

        let connections = groups.map { group -> FloorConnection in
            let n = Float(group.count)
            var path = (0..<configuration.pathSamples).map { k in group.reduce(SIMD3<Float>(repeating: 0)) { $0 + $1.samples[k] } / n }
            let lower = floors[group[0].lower], upper = floors[group[0].upper]
            path[0].y = lower.baseElevationY
            path[path.count - 1].y = upper.baseElevationY
            let (landings, turns) = landingsAndTurns(of: path, lowerY: lower.baseElevationY, upperY: upper.baseElevationY, configuration: configuration)
            return FloorConnection(
                kind: .stairs,
                lowerFloorID: lower.id,
                upperFloorID: upper.id,
                bottom: path[0],
                top: path[path.count - 1],
                path: path,
                landings: landings,
                turnsAtLandings: turns,
                traversalCount: group.count
            )
        }
        return Result(trajectory: annotated, connections: connections, eyeHeight: eye)
    }

    /// Fills in floors for the trajectory, anchors and POIs and the stair connections. Idempotent.
    public static func annotate(_ manifest: BuildingMapManifest, configuration: Configuration = Configuration()) -> BuildingMapManifest {
        var m = manifest
        let result = analyze(trajectory: manifest.walkedTrajectory, floors: manifest.floors, configuration: configuration)
        m.walkedTrajectory = result.trajectory
        m.floorConnections = result.connections
        guard !manifest.floors.isEmpty else { return m }
        // Anchors are dropped at head height.
        m.anchorNodes = manifest.anchorNodes.map { a in
            let floor = nearestFloor(toY: a.positionInMap.y - result.eyeHeight, floors: manifest.floors)!
            return AnchorNode(worldAnchorID: a.worldAnchorID, mapFromAnchor: a.mapFromAnchor, floorID: floor.id, kind: a.kind)
        }
        // POIs sit at floor height.
        m.pois = manifest.pois.map { poi in
            var p = poi
            p.floorID = nearestFloor(toY: poi.positionInMap.y, floors: manifest.floors)!.id
            return p
        }
        return m
    }

    // MARK: - Helpers

    private static func isContinuous(_ t: [WalkedTrajectoryPoint], _ from: Int, _ to: Int, _ c: Configuration) -> Bool {
        for i in from..<to {
            if horizontalDistance(t[i].positionInMap, t[i + 1].positionInMap) > c.maxStepDistance { return false }
            if let a = t[i].capturedAt, let b = t[i + 1].capturedAt, b - a > c.maxStepInterval { return false }
        }
        return true
    }

    private static func horizontalDistance(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> Float {
        simd_distance(SIMD2(a.x, a.z), SIMD2(b.x, b.z))
    }

    /// `count` points evenly spaced by 3D arc length; `nil` for a degenerate polyline.
    static func resample(_ points: [SIMD3<Float>], count: Int) -> [SIMD3<Float>]? {
        guard points.count >= 2, count >= 2 else { return nil }
        var cumulative: [Float] = [0]
        for (a, b) in zip(points, points.dropFirst()) { cumulative.append(cumulative.last! + simd_distance(a, b)) }
        let total = cumulative.last!
        guard total > 0.1 else { return nil }
        var out: [SIMD3<Float>] = []
        var j = 1
        for k in 0..<count {
            let s = total * Float(k) / Float(count - 1)
            while j < cumulative.count - 1 && cumulative[j] < s { j += 1 }
            let span = max(cumulative[j] - cumulative[j - 1], 1e-6)
            let t = min(max((s - cumulative[j - 1]) / span, 0), 1)
            out.append(simd_mix(points[j - 1], points[j], SIMD3(repeating: t)))
        }
        return out
    }

    /// Landings are flat stretches of the centreline between the floors; the turn at a landing is the angle
    /// between the flight before it and the flight after it (start → end of each flight, horizontal).
    static func landingsAndTurns(of path: [SIMD3<Float>], lowerY: Float, upperY: Float, configuration c: Configuration) -> ([SIMD3<Float>], [Float]) {
        var runs: [ClosedRange<Int>] = []
        var start: Int?
        var run: Float = 0
        func close(_ end: Int) {
            if let s = start, run >= c.minLandingRun {
                let mid = path[s...end].reduce(SIMD3<Float>(repeating: 0), +) / Float(end - s + 1)
                if mid.y > lowerY + c.floorBand && mid.y < upperY - c.floorBand { runs.append(s...end) }
            }
            start = nil
            run = 0
        }
        for i in 0..<(path.count - 1) {
            let horizontal = horizontalDistance(path[i], path[i + 1])
            let flat = horizontal > 1e-3 && abs(path[i + 1].y - path[i].y) / horizontal < c.landingMaxSlope
            if flat {
                if start == nil { start = i }
                run += horizontal
            } else {
                close(i)
            }
        }
        close(path.count - 1)

        let landings = runs.map { r in path[r].reduce(SIMD3<Float>(repeating: 0), +) / Float(r.count) }
        // Flights: bottom → first landing start, landing end → next landing start, ..., last landing end → top.
        var flightEnds: [(SIMD3<Float>, SIMD3<Float>)] = []
        var from = path[0]
        for r in runs {
            flightEnds.append((from, path[r.lowerBound]))
            from = path[r.upperBound]
        }
        flightEnds.append((from, path[path.count - 1]))
        let turns: [Float] = zip(flightEnds, flightEnds.dropFirst()).map { a, b in
            let h1 = SIMD2(a.1.x - a.0.x, a.1.z - a.0.z), h2 = SIMD2(b.1.x - b.0.x, b.1.z - b.0.z)
            // Map space: -Z forward, +X right, so a right turn has h1.x * h2.y - h1.y * h2.x > 0.
            let cross = h1.x * h2.y - h1.y * h2.x
            let dot = simd_dot(h1, h2)
            return atan2(cross, dot) * 180 / .pi
        }
        return (landings, turns)
    }
}

public extension FloorTopology {
    /// Foot position (head minus `eyeHeight`) when it lies on one of the connections' walking lines
    /// (within `horizontal` m and `vertical` m of it), else `nil`.
    static func footOnConnection(
        headInMap: SIMD3<Float>,
        connections: [FloorConnection],
        eyeHeight: Float = 1.55,
        horizontal: Float = 1.0,
        vertical: Float = 0.6
    ) -> SIMD3<Float>? {
        let foot = headInMap - SIMD3(0, eyeHeight, 0)
        var best: (score: Float, y: Float)?
        for c in connections {
            for (a, b) in zip(c.path, c.path.dropFirst()) {
                let ab = SIMD2(b.x - a.x, b.z - a.z)
                let lenSq = simd_length_squared(ab)
                let t = lenSq > 1e-8 ? simd_clamp(simd_dot(SIMD2(foot.x - a.x, foot.z - a.z), ab) / lenSq, 0, 1) : 0
                let q = simd_mix(a, b, SIMD3(repeating: t))
                let h = simd_distance(SIMD2(q.x, q.z), SIMD2(foot.x, foot.z)), v = abs(q.y - foot.y)
                // Closest stretch of the line, vertical offset weighted up (flights of a U-stair lie side by side).
                if h <= horizontal && v <= vertical, h + 2 * v < (best?.score ?? .greatestFiniteMagnitude) {
                    best = (h + 2 * v, q.y)
                }
            }
        }
        return best.map { SIMD3(foot.x, $0.y, foot.z) }
    }
}
