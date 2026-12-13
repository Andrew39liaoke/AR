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
        /// At an irregular step (S1): drawn in a warning colour.
        public var caution = false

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
        /// One per staircase stretch that has plane data (none for an old map without planes).
        public var profiles: [StairProfile] = []

        public func covers(_ distance: Float) -> Bool { stretches.contains { $0.contains(distance) } }

        /// The next staircase at or ahead of `distance`.
        public func profile(atOrAfter distance: Float) -> StairProfile? {
            profiles.first { $0.stretch.upperBound >= distance }
        }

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
    /// A step this much higher or lower than the staircase's median riser is irregular (S1).
    public var irregularRiser: Float = 0.03
    /// A tread whose shape is narrower than this fraction of the median tread width was only partly detected.
    public var completeWidthFraction: Float = 0.7
    /// P4: tread chevrons turn square to the steps only when that is within this of the route's direction.
    public var maxTreadAlignment: Float = 35 * .pi / 180

    public init() {}

    public func plan(route: ProcessedRoute, planes: [CapturedFloorPlane], builder: RouteManeuverBuilder = RouteManeuverBuilder()) -> Plan {
        let points = route.rawPoints
        guard points.count >= 2 else { return Plan(stretches: [], chevrons: []) }
        let stretches = builder.staircases(points).map {
            max(0, $0.start - margin)...min(route.totalLength, $0.end + margin)
        }
        var chevrons: [Chevron] = []
        var landings: [Landing] = []
        var profiles: [StairProfile] = []
        let landingTurns = builder.maneuvers(for: route).filter(\.onLanding)
        for stretch in stretches {
            let on = chevronsOn(stretch, route: route, planes: planes)
            var stretchChevrons = on.chevrons
            if var profile = profile(stretch, chevrons: stretchChevrons, treadPlanes: on.treadPlanes, planes: planes) {
                // The turn made on each landing (S4), nil where the stairs go straight on.
                profile.landingTurns = profile.landingRanges.map { range in
                    landingTurns.first { (range.lowerBound - 0.5)...(range.upperBound + 0.5) ~= $0.distanceFromStart }?.kind
                }
                // Mark the tread at each irregular step.
                for riser in profile.risers where riser.irregular {
                    if let k = stretchChevrons.firstIndex(where: { $0.onTread && $0.distanceFromStart == riser.treadDistance }) {
                        stretchChevrons[k].caution = true
                    }
                }
                profiles.append(profile)
            }
            chevrons += stretchChevrons
            landings += on.landings
        }
        return Plan(stretches: stretches, chevrons: chevrons, landings: landings, profiles: profiles)
    }

    private func chevronsOn(_ stretch: ClosedRange<Float>, route: ProcessedRoute, planes: [CapturedFloorPlane])
        -> (chevrons: [Chevron], landings: [Landing], treadPlanes: [Float: Int]) {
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
            return (result, [], [:])
        }
        var landings: [Landing] = []
        var treadPlanes: [Float: Int] = [:]
        for (k, distances) in samplesByPlane {
            let sorted = distances.sorted()
            if planes[k].isStairs {
                // One chevron per tread, where the route crosses it.
                add(sorted[sorted.count / 2], y: planes[k].elevationY, kind: .tread)
                treadPlanes[sorted[sorted.count / 2]] = k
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
        let aligned = alignedToTreads(spaced, treadPlanes: treadPlanes, planes: planes)
        return (aligned, landings.sorted { $0.range.lowerBound < $1.range.lowerBound }, treadPlanes)
    }

    /// P4: tread chevrons face straight up / down the flight, square to the step edges. The route there is the
    /// average of the walks up and down and drifts across the flight (on the 12-10 stairs 0–16° off the
    /// treads), so each flight's chevrons take the median facing of its complete detected treads (one tread's
    /// shape alone is too ragged: ±5°). A chevron outside its tread's shape moves to the tread's middle.
    private func alignedToTreads(_ chevrons: [Chevron], treadPlanes: [Float: Int], planes: [CapturedFloorPlane]) -> [Chevron] {
        var out = chevrons
        var run: [Int] = []   // indices of one flight's tread chevrons (landings split flights)
        func flush() {
            defer { run = [] }
            let detected = run.compactMap { i -> (facing: SIMD2<Float>, long: Float)? in
                guard out[i].kind == .tread, let k = treadPlanes[out[i].distanceFromStart] else { return nil }
                return Self.treadFacing(planes[k])
            }
            let longs = detected.map(\.long).sorted()
            guard !longs.isEmpty else { return }
            let medianLong = longs[longs.count / 2]
            let complete = detected.filter { $0.long >= completeWidthFraction * medianLong }
            guard complete.count >= 3 else { return }
            // Median of axis angles (0…180°), measured from the first one so they do not wrap.
            let base = atan2(complete[0].facing.y, complete[0].facing.x)
            let offsets = complete.map { f -> Float in
                var d = atan2(f.facing.y, f.facing.x) - base
                while d > .pi / 2 { d -= .pi }
                while d <= -.pi / 2 { d += .pi }
                return d
            }.sorted()
            let angle = base + offsets[offsets.count / 2]
            let axis = SIMD2<Float>(cos(angle), sin(angle))
            for i in run {
                let c = out[i]
                let dot = simd_dot(SIMD2(c.direction.x, c.direction.z), axis)
                // Square to the steps, pointing the way the route goes; a wildly different axis is not trusted.
                guard abs(dot) >= cos(maxTreadAlignment) else { continue }
                let facing = dot >= 0 ? axis : -axis
                var position = c.position
                if c.kind == .tread, let k = treadPlanes[c.distanceFromStart],
                   planes[k].containsXZ(SIMD2(position.x, position.z)) == false, let xz = planes[k].meshXZ, xz.count >= 2 {
                    var sum = SIMD2<Float>(repeating: 0)
                    var j = 0
                    while j + 1 < xz.count { sum += SIMD2(xz[j], xz[j + 1]); j += 2 }
                    let middle = sum / Float(xz.count / 2)
                    position = SIMD3(middle.x, position.y, middle.y)
                }
                var aligned = Chevron(distanceFromStart: c.distanceFromStart, position: position,
                                      direction: SIMD3(facing.x, 0, facing.y), kind: c.kind)
                aligned.caution = c.caution
                out[i] = aligned
            }
        }
        for i in out.indices {
            switch out[i].kind {
            case .tread, .filledTread: run.append(i)
            case .landing, .routeHeight: flush()
            }
        }
        flush()
        return out
    }

    /// The direction square to a tread's long edge (the way one walks over it) and the tread's length along
    /// that edge, from its real shape; nil without a shape.
    static func treadFacing(_ plane: CapturedFloorPlane) -> (facing: SIMD2<Float>, long: Float)? {
        guard plane.hasMesh else { return nil }
        var best: (depth: Float, facing: SIMD2<Float>, long: Float)?
        for degree in 0..<180 {
            let a = Float(degree) * .pi / 180
            let e = extents(of: plane, along: SIMD3(cos(a), 0, sin(a)))
            if best == nil || e.depth < best!.depth { best = (e.depth, SIMD2(cos(a), sin(a)), e.width) }
        }
        return best.map { ($0.facing, $0.long) }
    }

    /// The staircase's steps as walked (S1 / S2 / S4): tread sizes from the plane shapes, the riser between
    /// each two walking surfaces, flights split at landings, irregular risers. `nil` without plane data.
    private func profile(_ stretch: ClosedRange<Float>, chevrons: [Chevron], treadPlanes: [Float: Int],
                         planes: [CapturedFloorPlane]) -> StairProfile? {
        guard chevrons.contains(where: { $0.kind == .tread }) else { return nil }
        // Walking surfaces in order: each tread, and each landing / floor (its chevrons merged).
        struct Surface { var tread: Int?; var y: Float; var distance: Float }
        var treads: [StairProfile.Tread] = []
        var surfaces: [Surface] = []
        for c in chevrons {
            if c.onTread {
                var width: Float?, depth: Float?
                if let k = treadPlanes[c.distanceFromStart] {
                    (width, depth) = Self.extents(of: planes[k], along: c.direction)
                }
                treads.append(StairProfile.Tread(distanceFromStart: c.distanceFromStart, y: c.position.y, width: width, depth: depth,
                                                 isFilled: c.kind == .filledTread, isComplete: c.kind == .tread))
                surfaces.append(Surface(tread: treads.count - 1, y: c.position.y, distance: c.distanceFromStart))
            } else if c.kind == .landing {
                if let last = surfaces.last, last.tread == nil, abs(last.y - c.position.y) < 0.05 { continue }
                surfaces.append(Surface(tread: nil, y: c.position.y, distance: c.distanceFromStart))
            }
        }
        // Partly detected treads (much narrower than the others).
        let widths = treads.compactMap(\.width).sorted()
        if widths.count >= 3 {
            let median = widths[widths.count / 2]
            for i in treads.indices where treads[i].width.map({ $0 < median * completeWidthFraction }) == true {
                treads[i].isComplete = false
            }
        }

        // Risers between consecutive surfaces with a tread on at least one side. A staircase whose first / last
        // surface is a tread still has the unseen step from / onto the floor: counted, not measured.
        var risers: [StairProfile.Riser] = []
        var flight = 0
        var step = 0
        func measured(_ s: Surface) -> Bool { s.tread.map { treads[$0].isComplete } ?? true }
        let ascending = (surfaces.last?.y ?? 0) > (surfaces.first?.y ?? 0)
        let rise = ascending ? defaultRiser : -defaultRiser
        // Height of the walking surface after each step (S2): levels[k] once k steps are taken.
        var levels: [Float] = []
        if let first = surfaces.first, let t = first.tread {
            step = 1
            risers.append(StairProfile.Riser(flight: 0, step: 1, stepsInFlight: 0, treadDistance: treads[t].distanceFromStart,
                                             height: 0, isMeasured: false))
            levels = [first.y - rise, first.y]
        } else if let first = surfaces.first {
            levels = [first.y]
        }
        for (a, b) in zip(surfaces, surfaces.dropFirst()) {
            guard a.tread != nil || b.tread != nil else { continue }
            if a.tread == nil, step > 0 {
                // Landing between two flights.
                flight += 1
                step = 0
            }
            step += 1
            let height = abs(b.y - a.y)
            let edge = b.tread ?? a.tread!
            risers.append(StairProfile.Riser(flight: flight, step: step, stepsInFlight: 0, treadDistance: treads[edge].distanceFromStart,
                                             height: height, isMeasured: measured(a) && measured(b) && height > 0.05 && height < 0.30))
            levels.append(b.y)
        }
        if let last = surfaces.last, let t = last.tread {
            risers.append(StairProfile.Riser(flight: flight, step: step + 1, stepsInFlight: 0, treadDistance: treads[t].distanceFromStart,
                                             height: 0, isMeasured: false))
            levels.append(last.y + rise)
        }
        for i in risers.indices {
            risers[i].stepsInFlight = risers.filter { $0.flight == risers[i].flight }.count
        }

        let measuredHeights = risers.filter { $0.isMeasured && $0.height > 0.08 && $0.height < 0.25 }.map(\.height).sorted()
        let medianRiser = measuredHeights.count >= 3 ? measuredHeights[measuredHeights.count / 2] : nil
        if let medianRiser {
            for i in risers.indices where risers[i].isMeasured && abs(risers[i].height - medianRiser) > irregularRiser {
                risers[i].irregular = true
                risers[i].isShort = risers[i].height < medianRiser
            }
        }
        let completeWidths = treads.filter(\.isComplete).compactMap(\.width).sorted()
        var profile = StairProfile(stretch: stretch, ascending: ascending, treads: treads, risers: risers, medianRiser: medianRiser,
                                   width: completeWidths.isEmpty ? nil : completeWidths[completeWidths.count / 2])
        profile.levels = levels.count == risers.count + 1 ? levels : []
        profile.startsOnSurface = surfaces.first?.tread == nil
        return profile
    }

    /// Width (across the walking direction) and depth (along it) of a plane's real shape, or of its rectangle.
    static func extents(of plane: CapturedFloorPlane, along direction: SIMD3<Float>) -> (width: Float, depth: Float) {
        var points: [SIMD2<Float>] = []
        if plane.hasMesh, let xz = plane.meshXZ {
            var i = 0
            while i + 1 < xz.count { points.append(SIMD2(xz[i], xz[i + 1])); i += 2 }
        } else {
            points = plane.worldCorners.map { SIMD2($0.x, $0.z) }
        }
        let along = simd_normalize(SIMD2(direction.x, direction.z))
        let across = SIMD2(-along.y, along.x)
        let a = points.map { simd_dot($0, along) }, b = points.map { simd_dot($0, across) }
        return ((b.max() ?? 0) - (b.min() ?? 0), (a.max() ?? 0) - (a.min() ?? 0))
    }

    private func direction(_ route: ProcessedRoute, at d: Float) -> SIMD3<Float>? {
        guard let a = route.point(atDistance: max(0, d - 0.2)), let b = route.point(atDistance: min(route.totalLength, d + 0.2)) else { return nil }
        let v = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
        let l = simd_length(v)
        return l > 1e-3 ? v / l : nil
    }
}

/// One staircase of a route as walked (S1 台阶异常提醒, S2 剩余台阶数, S4 楼梯形状播报).
public struct StairProfile: Sendable, Equatable {
    public struct Tread: Sendable, Equatable {
        public let distanceFromStart: Float
        public let y: Float
        /// Across / along the walking direction (m), from the tread's plane shape; nil for an interpolated tread.
        public let width: Float?
        public let depth: Float?
        /// ARKit missed this tread; its height is interpolated.
        public let isFilled: Bool
        /// Detected over (nearly) its full width.
        public var isComplete: Bool
    }

    /// The step between two walking surfaces, numbered in walking order within its flight.
    public struct Riser: Sendable, Equatable {
        /// 0-based flight (flights are split by landings).
        public let flight: Int
        /// 1-based step within the flight, in walking order (stepping off the last tread onto the landing counts).
        public let step: Int
        public var stepsInFlight: Int
        /// The tread at the step's edge: stepped onto, or stepped off onto a landing.
        public let treadDistance: Float
        /// Height of the step (m, absolute); 0 when not measured.
        public let height: Float
        /// Both surfaces detected in full: the height can be trusted.
        public let isMeasured: Bool
        public var irregular = false
        public var isShort = false
    }

    public let stretch: ClosedRange<Float>
    public let ascending: Bool
    public let treads: [Tread]
    public let risers: [Riser]
    /// Median of the measured risers (nil with fewer than three).
    public let medianRiser: Float?
    /// Median width of the fully detected treads.
    public let width: Float?
    /// The turn on each landing between two flights, in walking order (nil: straight on).
    public var landingTurns: [RouteManeuverKind?] = []
    /// Height of the walking surface after k steps (`levels[0]`: where the stairs start); `risers.count + 1`
    /// entries, empty when unknown. An unseen first / last step is assumed one standard riser high.
    public var levels: [Float] = []
    /// The floor / landing the stairs start from was detected (`levels[0]` is measured).
    public var startsOnSurface = false

    public var flightCount: Int { (risers.map(\.flight).max() ?? 0) + 1 }
    /// Steps in each flight, in walking order.
    public var flightSteps: [Int] { (0..<flightCount).map { f in risers.filter { $0.flight == f }.count } }
    public var totalSteps: Int { risers.count }
    /// Route distances of each landing between two flights: from the last tread of one to the first of the next.
    public var landingRanges: [ClosedRange<Float>] {
        guard flightCount > 1 else { return [] }
        return (0..<(flightCount - 1)).compactMap { f in
            guard let off = risers.last(where: { $0.flight == f })?.treadDistance,
                  let on = risers.first(where: { $0.flight == f + 1 })?.treadDistance, on >= off else { return nil }
            return off...on
        }
    }

    /// S4: the whole staircase in one short sentence, said at its foot / top:
    /// "一共二十八级，两个平台，都要右转".
    public var shapeText: String {
        let total = "一共\(Self.count(totalSteps))级"
        let landings = flightCount - 1
        guard landings > 0 else { return total + "，中间没有平台" }
        let count = landings == 2 ? "两" : Self.chinese(landings)
        let turns = landingTurns.count == landings ? landingTurns : Array(repeating: nil, count: landings)
        let actions = turns.map { Self.landingAction($0) }
        let turnText: String
        if Set(actions).count == 1 {
            let action = actions[0]
            turnText = action == "直走" ? "平台上直走" : (landings == 1 ? "要\(action)" : "都要\(action)")
        } else {
            turnText = actions.enumerated().map { "第\(Self.chinese($0.offset + 1))个\($0.element)" }.joined(separator: "，")
        }
        return "\(total)，\(landings == 1 ? "中间一" : count)个平台，\(turnText)"
    }

    /// Said at the foot / top: "一共二十八级，两个平台". The turns are said at each landing.
    public var spokenShapeText: String {
        let landings = flightCount - 1
        let total = "一共\(Self.count(totalSteps))级"
        return landings == 0 ? total : "\(total)，\(landings == 1 ? "中间一" : Self.count(landings))个平台"
    }

    /// S4: said with the turn prompt before landing `index`: "下一段十二级" ("最后一段八级" before the last flight).
    public func nextFlightText(afterLanding index: Int) -> String? {
        let steps = flightSteps
        guard index + 1 < steps.count else { return nil }
        return "\(index + 2 == steps.count ? "最后一段" : "下一段")\(Self.count(steps[index + 1]))级"
    }

    /// The landing ahead of (or under) `distance`, as an index into `landingRanges`.
    public func landingIndex(atOrAfter distance: Float) -> Int? {
        landingRanges.firstIndex { $0.upperBound + 0.3 >= distance }
    }

    static func landingAction(_ kind: RouteManeuverKind?) -> String {
        switch kind {
        case .turnRight: return "右转"
        case .turnLeft: return "左转"
        case .slightRight: return "稍微右转"
        case .slightLeft: return "稍微左转"
        case .uTurn: return "转身"
        default: return "直走"
        }
    }
    public var irregularRisers: [Riser] { risers.filter(\.irregular) }

    /// "第一级" / "最后一级" / "第五级", with "第二段的" in front on a staircase with landings.
    public func name(of riser: Riser) -> String {
        let step = riser.step == 1 ? "第一级" : riser.step == riser.stepsInFlight ? "最后一级" : "第\(Self.chinese(riser.step))级"
        return flightCount > 1 ? "第\(Self.chinese(riser.flight + 1))段的\(step)" : step
    }

    /// Said at the foot / top of the stairs when steps are irregular (nil when they are all alike).
    public var cautionText: String? {
        let irregular = irregularRisers
        guard !irregular.isEmpty else { return nil }
        if irregular.count > 2 { return "注意，这段楼梯有几级台阶高低不一样，请看清脚下，慢慢走" }
        return "注意，" + irregular.map { "\(name(of: $0))台阶比较\($0.isShort ? "矮" : "高")" }.joined(separator: "，")
    }

    /// Said just before an irregular step.
    public func reminderText(for riser: Riser) -> String {
        let which = riser.step == riser.stepsInFlight ? "最后一级" : "下一级"
        return "注意，\(which)台阶比较\(riser.isShort ? "矮" : "高")"
    }

    /// A count in Chinese: "两" for 2 ("还有两级"), else as `chinese`.
    static func count(_ n: Int) -> String { n == 2 ? "两" : chinese(n) }

    static func chinese(_ n: Int) -> String {
        let digits = ["零", "一", "二", "三", "四", "五", "六", "七", "八", "九", "十"]
        if n <= 10 { return digits[max(0, n)] }
        if n < 20 { return "十" + digits[n - 10] }
        if n < 100 { return digits[n / 10] + "十" + (n % 10 == 0 ? "" : digits[n % 10]) }
        return "\(n)"
    }
}

/// Says the reminder just before each irregular step, once (S1). Steps near the foot of a staircase are left to
/// the warning given there with the stairs prompt (one would cut the other off).
public struct StairCautionTracker: Sendable {
    public struct Reminder: Sendable, Equatable {
        /// Route distance of the step's edge.
        public let edge: Float
        public let text: String
    }
    public let reminders: [Reminder]
    /// Said this far before the edge.
    public var lead: Float = 0.8
    private var said: Set<Int> = []

    public init(plan: StairGuidePlanner.Plan?, nearStartSkip: Float = 4) {
        var reminders: [Reminder] = []
        for profile in plan?.profiles ?? [] {
            let start = profile.treads.first?.distanceFromStart ?? profile.stretch.lowerBound
            for riser in profile.irregularRisers {
                // The edge is half a tread before the tread stepped onto, or after the tread stepped off.
                let ontoLanding = riser.step == riser.stepsInFlight
                let edge = riser.treadDistance + (ontoLanding ? 0.15 : -0.15)
                guard edge - start > nearStartSkip else { continue }
                reminders.append(Reminder(edge: edge, text: profile.reminderText(for: riser)))
            }
        }
        // Irregular steps close together (a raised tread is one step too high and the next too low): one reminder,
        // or the second would cut off the first.
        var merged: [Reminder] = []
        for r in reminders.sorted(by: { $0.edge < $1.edge }) {
            if let last = merged.last, r.edge - last.edge < 1.0 {
                merged[merged.count - 1] = Reminder(edge: last.edge, text: "注意，接下来几级台阶高低不一样，请看清脚下")
            } else {
                merged.append(r)
            }
        }
        self.reminders = merged
    }

    public mutating func update(distanceAlongRoute along: Float) -> [String] {
        var out: [String] = []
        for (i, r) in reminders.enumerated() where !said.contains(i) && along >= r.edge - lead && along < r.edge + 0.3 {
            said.insert(i)
            out.append(r.text)
        }
        return out
    }
}

/// S2: which step of a staircase the user is on, from head height (head − eye height against the surface heights
/// of the steps), with hysteresis so head bob does not make it flicker. Eye height is calibrated on the floor
/// just before the stairs, against the same plane heights the steps use.
public struct StairStepCounter: Sendable {
    public struct Status: Sendable, Equatable {
        public let flight: Int
        /// Steps left in this flight, including the one about to be taken.
        public let remainingInFlight: Int
        public let isFinalFlight: Bool
        /// The staircase has more than one flight.
        public let hasLandings: Bool
        /// Route distance of the last tread stepped onto (chevrons up to it are behind the user).
        public let passedTreadDistance: Float?

        /// "还有五级" / "这一段还有五级" / "最后一级".
        public var text: String {
            if remainingInFlight == 1 { return "最后一级" }
            return "\(hasLandings ? "这一段" : "")还有\(StairProfile.count(remainingInFlight))级"
        }
    }

    public let profile: StairProfile
    /// Steps taken so far (0 … `profile.risers.count`).
    public private(set) var stepsTaken = 0
    public private(set) var eyeHeight: Float
    /// Beyond the midpoint between two step heights by this much before counting the step (or taking it back).
    public var hysteresis: Float = 0.03
    private var eyeSamples: [Float] = []
    private var said: Set<Int> = []

    public init(profile: StairProfile, eyeHeight: Float = 1.5) {
        self.profile = profile
        self.eyeHeight = eyeHeight
    }

    /// `nil` status off the stairs (before, after, or standing on a landing); `speech` near the end of the last
    /// flight: "还有三级" (flights of five or more), "最后一级".
    public mutating func update(headY: Float, distanceAlongRoute along: Float) -> (status: Status?, speech: String?) {
        let levels = profile.levels
        let risers = profile.risers
        guard !risers.isEmpty, levels.count == risers.count + 1 else { return (nil, nil) }
        let firstTread = profile.treads.first?.distanceFromStart ?? profile.stretch.lowerBound
        if along < firstTread - 0.35 {
            // Still on the floor before the stairs: no step taken yet; calibrate the eye height there.
            stepsTaken = 0
            if profile.startsOnSurface, along > firstTread - 3 {
                eyeSamples.append(headY - levels[0])
                if eyeSamples.count > 40 { eyeSamples.removeFirst() }
                if eyeSamples.count >= 5 {
                    let sorted = eyeSamples.sorted()
                    eyeHeight = sorted[sorted.count / 2]
                }
            }
            return (nil, nil)
        }
        let foot = headY - eyeHeight
        let dir: Float = profile.ascending ? 1 : -1
        while stepsTaken < risers.count, dir * (foot - (levels[stepsTaken] + levels[stepsTaken + 1]) / 2) > hysteresis {
            stepsTaken += 1
        }
        while stepsTaken > 0, dir * (foot - (levels[stepsTaken - 1] + levels[stepsTaken]) / 2) < -hysteresis {
            stepsTaken -= 1
        }

        let k = stepsTaken
        guard k > 0, k < risers.count, risers[k - 1].step != risers[k - 1].stepsInFlight else { return (nil, nil) }
        let next = risers[k]
        let status = Status(flight: next.flight, remainingInFlight: next.stepsInFlight - next.step + 1,
                            isFinalFlight: next.flight == profile.flightCount - 1, hasLandings: profile.flightCount > 1,
                            passedTreadDistance: risers[k - 1].treadDistance)
        var speech: String?
        if status.isFinalFlight {
            let key = status.remainingInFlight
            if key == 3, next.stepsInFlight >= 5, !said.contains(3) { said.insert(3); speech = "还有三级" }
            if key == 1, !said.contains(1) { said.insert(1); speech = "最后一级" }
        }
        return (status, speech)
    }
}
