import Foundation
import simd

public extension CapturedFloorPlane {
    /// Whether the horizontal point (x, z) lies on the plane: on its real shape when stored, else on its
    /// bounding rectangle.
    func containsXZ(_ p: SIMD2<Float>) -> Bool {
        if hasMesh, let xz = meshXZ, let indices = meshIndices {
            func v(_ i: UInt32) -> SIMD2<Float>? {
                let k = Int(i) * 2
                return k + 1 < xz.count ? SIMD2(xz[k], xz[k + 1]) : nil
            }
            var t = 0
            while t + 2 < indices.count {
                if let a = v(indices[t]), let b = v(indices[t + 1]), let c = v(indices[t + 2]), Self.inTriangle(p, a, b, c) {
                    return true
                }
                t += 3
            }
            return false
        }
        let poly = worldCorners.map { SIMD2($0.x, $0.z) }
        guard poly.count >= 3 else { return false }
        var inside = false
        var j = poly.count - 1
        for i in poly.indices {
            let a = poly[i], b = poly[j]
            if (a.y > p.y) != (b.y > p.y), p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x { inside.toggle() }
            j = i
        }
        return inside
    }

    private static func inTriangle(_ p: SIMD2<Float>, _ a: SIMD2<Float>, _ b: SIMD2<Float>, _ c: SIMD2<Float>) -> Bool {
        func cross(_ o: SIMD2<Float>, _ u: SIMD2<Float>, _ w: SIMD2<Float>) -> Float { (u.x - o.x) * (w.y - o.y) - (u.y - o.y) * (w.x - o.x) }
        let d1 = cross(a, b, p), d2 = cross(b, c, p), d3 = cross(c, a, p)
        let hasNeg = d1 < -1e-6 || d2 < -1e-6 || d3 < -1e-6
        let hasPos = d1 > 1e-6 || d2 > 1e-6 || d3 > 1e-6
        return !(hasNeg && hasPos)
    }
}

/// Floor guidance on the staircases of a route, as in VisionArrowDemo: one flat chevron lying on each stair
/// tread (and evenly spaced chevrons on landings), at the tread's own height, pointing the way to walk.
/// The ordinary floor arrows and the beacons on the treads are left out over these stretches; a turn on a
/// landing keeps its beacon, standing on the landing (`Plan.landing(at:)`).
public struct StairGuidePlanner: Sendable {
    public struct Chevron: Sendable, Equatable {
        public enum Kind: String, Sendable {
            /// On a detected stair tread plane.
            case tread
            /// A tread ARKit did not detect, between two known surfaces (height interpolated).
            case filledTread
            /// On a landing / floor plane.
            case landing
            /// No plane known around (old map): at the route's own height.
            case routeHeight
        }
        public let distanceFromStart: Float
        /// On the tread / landing surface (no lift).
        public let position: SIMD3<Float>
        /// Horizontal unit direction of travel.
        public let direction: SIMD3<Float>
        public let kind: Kind

        public var onTread: Bool { kind == .tread || kind == .filledTread }
    }

    /// A flat stretch inside the stairs guidance (landing, or the floor at either end), as walked by the route.
    public struct Landing: Sendable, Equatable {
        public let range: ClosedRange<Float>
        /// Surface height (m, map space).
        public let y: Float
    }

    public struct Plan: Sendable, Equatable {
        /// Route distance ranges covered by stairs guidance (ordinary arrows and beacons are hidden there).
        public let stretches: [ClosedRange<Float>]
        public let chevrons: [Chevron]
        public var landings: [Landing] = []

        public func covers(_ distance: Float) -> Bool { stretches.contains { $0.contains(distance) } }

        /// The landing at `distance` (a little slack at its ends: a turn point sits on its edge), if any.
        public func landing(at distance: Float, slack: Float = 0.4) -> Landing? {
            landings.first { ($0.range.lowerBound - slack)...($0.range.upperBound + slack) ~= distance }
        }
    }

    /// How far around a detected staircase the stretch reaches (catches the first and last treads).
    public var margin: Float = 0.4
    public var sampleStep: Float = 0.05
    /// A plane counts under the route only this close to the route height.
    public var maxHeightGap: Float = 0.35
    public var landingSpacing: Float = 0.65
    /// No plane at all under the stairs (old map): one chevron per this much route, at route height.
    public var fallbackSpacing: Float = 0.45
    public var defaultRiser: Float = 0.16
    /// Chevrons closer than this along the route are merged.
    public var minSpacing: Float = 0.12

    public init() {}

    public func plan(route: ProcessedRoute, planes: [CapturedFloorPlane], builder: RouteManeuverBuilder = RouteManeuverBuilder()) -> Plan {
        let points = route.rawPoints
        guard points.count >= 2 else { return Plan(stretches: [], chevrons: []) }
        let stretches = builder.staircases(points).map {
            max(0, $0.start - margin)...min(route.totalLength, $0.end + margin)
        }
        var chevrons: [Chevron] = []
        var landings: [Landing] = []
        for stretch in stretches {
            let on = chevronsOn(stretch, route: route, planes: planes)
            chevrons += on.chevrons
            landings += on.landings
        }
        return Plan(stretches: stretches, chevrons: chevrons, landings: landings)
    }

    private func chevronsOn(_ stretch: ClosedRange<Float>, route: ProcessedRoute, planes: [CapturedFloorPlane]) -> (chevrons: [Chevron], landings: [Landing]) {
        // Route samples grouped by the plane under them (nearest in height when planes overlap, e.g. a floor
        // rectangle reaching over the top steps).
        var samplesByPlane: [Int: [Float]] = [:]
        var s = stretch.lowerBound
        while s <= stretch.upperBound {
            if let p = route.point(atDistance: s) {
                let xz = SIMD2(p.x, p.z)
                if let hit = planes.indices
                    .filter({ abs(planes[$0].elevationY - p.y) <= maxHeightGap && planes[$0].containsXZ(xz) })
                    .min(by: { abs(planes[$0].elevationY - p.y) < abs(planes[$1].elevationY - p.y) }) {
                    samplesByPlane[hit, default: []].append(s)
                }
            }
            s += sampleStep
        }

        var result: [Chevron] = []
        func add(_ d: Float, y: Float?, kind: Chevron.Kind) {
            guard let p = route.point(atDistance: d), let dir = direction(route, at: d) else { return }
            result.append(Chevron(distanceFromStart: d, position: SIMD3(p.x, y ?? p.y, p.z), direction: dir, kind: kind))
        }
        guard !samplesByPlane.isEmpty else {
            // Old map without planes: along the route at its own height.
            let length = stretch.upperBound - stretch.lowerBound
            let count = max(1, Int((length / fallbackSpacing).rounded()))
            for j in 0..<count { add(stretch.lowerBound + length * (Float(j) + 0.5) / Float(count), y: nil, kind: .routeHeight) }
            return (result, [])
        }
        var landings: [Landing] = []
        for (k, distances) in samplesByPlane {
            let sorted = distances.sorted()
            if planes[k].isStairs {
                // One chevron per tread, where the route crosses it.
                add(sorted[sorted.count / 2], y: planes[k].elevationY, kind: .tread)
            } else {
                // Landing / floor: evenly over the part the route walks on (a sliver is ignored).
                let from = sorted.first!, to = sorted.last!
                guard to - from >= 0.15 else { continue }
                landings.append(Landing(range: from...to, y: planes[k].elevationY))
                let count = max(1, Int(((to - from) / landingSpacing).rounded()))
                for j in 0..<count { add(from + (to - from) * (Float(j) + 0.5) / Float(count), y: planes[k].elevationY, kind: .landing) }
            }
        }

        // Riser height from neighbouring detected treads.
        result.sort { $0.distanceFromStart < $1.distanceFromStart }
        let treadYs = result.filter { $0.kind == .tread }.map(\.position.y)
        let rises = zip(treadYs, treadYs.dropFirst()).map { abs($1 - $0) }.filter { $0 > 0.08 && $0 < 0.25 }.sorted()
        let riser = rises.isEmpty ? defaultRiser : rises[rises.count / 2]

        // Treads ARKit missed: between two neighbouring chevrons more than one riser apart in height, one
        // chevron per missing riser, height and position spread evenly between them.
        var filled: [Chevron] = []
        for (a, b) in zip(result, result.dropFirst()) {
            filled.append(a)
            let missing = min(20, max(0, Int((abs(b.position.y - a.position.y) / riser).rounded()) - 1))
            for j in 0..<missing {
                let f = Float(j + 1) / Float(missing + 1)
                let d = a.distanceFromStart + (b.distanceFromStart - a.distanceFromStart) * f
                guard let p = route.point(atDistance: d), let dir = direction(route, at: d) else { continue }
                filled.append(Chevron(distanceFromStart: d, position: SIMD3(p.x, a.position.y + (b.position.y - a.position.y) * f, p.z),
                                      direction: dir, kind: .filledTread))
            }
        }
        if let last = result.last { filled.append(last) }

        // Too close together (a landing chevron right next to a tread): keep the tread.
        var spaced: [Chevron] = []
        for c in filled {
            if let last = spaced.last, c.distanceFromStart - last.distanceFromStart < minSpacing {
                if !last.onTread && c.onTread { spaced[spaced.count - 1] = c }
                continue
            }
            spaced.append(c)
        }
        return (spaced, landings.sorted { $0.range.lowerBound < $1.range.lowerBound })
    }

    private func direction(_ route: ProcessedRoute, at d: Float) -> SIMD3<Float>? {
        guard let a = route.point(atDistance: max(0, d - 0.2)), let b = route.point(atDistance: min(route.totalLength, d + 0.2)) else { return nil }
        let v = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
        let l = simd_length(v)
        return l > 1e-3 ? v / l : nil
    }
}
