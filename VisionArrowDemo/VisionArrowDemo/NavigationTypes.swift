import Foundation
import simd

enum RoutePhase { case idle, markingStart, marking, returning, navigating, arrived }
enum RouteEntryMode: String, Codable { case saved, custom }
enum WaypointKind: String, Codable { case start = "起点", turn = "路点", end = "终点" }
enum WaypointTrackingState: String { case pending, tracked, temporarilyUntracked, removed }
enum CoordinateValidity: String { case usable, needsRevalidation }
enum RouteLoadState: String { case none, loadingDefinition, localizing, localSegmentReady, unresolved, failed }
enum NavigationBlockReason: String { case none, providerUnavailable, deviceTrackingUnavailable, coordinateFrameUncertain, localSegmentUnavailable, offRoute }
extension NavigationBlockReason {
    var message: String {
        switch self {
        case .none: return "无"
        case .providerUnavailable: return "世界追踪尚未运行"
        case .deviceTrackingUnavailable: return "设备位置暂时不可用"
        case .coordinateFrameUncertain: return "空间坐标需要重新确认"
        case .localSegmentUnavailable: return "当前或即将进入的路段尚未定位"
        case .offRoute: return "已偏离路线，请回到当前路段附近"
        }
    }
}
extension RouteLoadState {
    var message: String {
        switch self {
        case .none: return "未加载"
        case .loadingDefinition: return "正在读取路线"
        case .localizing: return "正在原场景定位"
        case .localSegmentReady: return "当前路段已定位"
        case .unresolved: return "尚未定位，可继续等待或重试"
        case .failed: return "加载或追踪启动失败"
        }
    }
}
enum ObservationEvent: String { case added, updated, removed }

struct RouteWaypoint: Identifiable {
    let id: UUID
    let kind: WaypointKind
    var pose: simd_float4x4?
    var lastTrackedPose: simd_float4x4?
    var trackingState: WaypointTrackingState = .pending
    var lastAnchorUpdateTime: TimeInterval?
    var sessionGeneration = 0
    var coordinateEpoch = 0
    var isTracked: Bool { trackingState == .tracked }
    var position: SIMD3<Float>? { lastTrackedPose?.translation }
}

struct WaypointObservation {
    let id: UUID
    let event: ObservationEvent
    let pose: simd_float4x4?
    let isTracked: Bool
    var sourceTimestamp: TimeInterval? = nil
}

struct DeviceTrackingSample {
    let pose: simd_float4x4?
    let queryTime: TimeInterval
    let reason: String
    var isTracked: Bool { pose?.isFinite == true }
}

struct FloorSurface: Identifiable {
    let id: UUID
    let transform: simd_float4x4 // worldFromExtent; local X/Z extent
    let width: Float
    let depth: Float
    var sourceTimestamp: TimeInterval? = nil
    var isStairs = false
    var height: Float { transform.translation.y }
    var center: SIMD3<Float> { transform.translation }
    func contains(_ point: SIMD3<Float>, margin: Float = 0) -> Bool {
        guard transform.isFinite, width.isFinite, depth.isFinite, width > 0, depth > 0,
              abs(simd_determinant(transform)) > 0.001 else { return false }
        let local = simd_inverse(transform) * SIMD4<Float>(point.x, height, point.z, 1)
        return abs(local.x) <= width / 2 + margin && abs(local.z) <= depth / 2 + margin
    }
    func supports(_ point: SIMD3<Float>, margin: Float = 0) -> Bool {
        let difference = point.y - height
        return difference >= 0.45 && difference <= 2.2 && contains(point, margin: margin)
    }
}

struct PlaneObservation {
    let id: UUID
    let event: ObservationEvent
    let timestamp: TimeInterval
    let alignment: String
    let classification: String
    let extent: FloorSurface?
}

enum TrackingInput {
    case waypoint(WaypointObservation)
    case floor(PlaneObservation, accepted: FloorSurface?)
    case provider(world: Bool, running: Bool, description: String)
    case mesh(UUID, MeshPatchChunk?)
    case meshProvider(running: Bool, description: String)
    case authorization(allowed: Bool, description: String)
}

@MainActor protocol TrackingSource: AnyObject {
    var onInput: ((TrackingInput) -> Void)? { get set }
    var isRunning: Bool { get }
    func start() async throws
    func stop()
    func sample() -> DeviceTrackingSample
    func prepareAnchor(at pose: simd_float4x4) -> UUID
    func addAnchor(id: UUID) async throws
    func removeAnchor(id: UUID) async throws
}

struct NavigationConfiguration {
    var minimumWaypointSpacing: Float = 0.9
    var minimumTransitionSpacing: Float?
    var waypointHeightTolerance: Float? = nil
    var offRouteHeightTolerance: Float? = nil
    var offRouteHeightRecovery: Float?
    var usesReconstructedGround = false
    var startDistance: Float = 0.8
    var arrivalDistance: Float = 0.55
    var intermediateArrivalDistance: Float = 0.75
    var offRouteDistance: Float = 1
    var offRouteRecovery: Float = 0.75
    var offRouteDelay: Double = 0.5
    var lookAhead: Float = 10
    var stairLookAhead: Float = 4.5
    var arrowSpacing: Float = 0.65
    var arrowOffset: Float = 0.325
    func arrowDistance(_ index: Int) -> Float { arrowOffset + Float(index) * arrowSpacing }
    func lastArrowIndex(length: Float) -> Int {
        let index = Int(floor((length - arrowOffset) / arrowSpacing))
        return arrowDistance(index) < length ? index : index - 1
    }
    var localizationTimeout: Double = 30
    var calibrationWindow: Double = 1
    var calibrationHeightRange: Float = 0.03
    var fallbackHeightConflict: Float = 0.08
    var fallbackGeometryTolerance: Float = 0.1

    static let device: Self = {
        var value = Self()
        value.minimumWaypointSpacing = 0.60
        value.minimumTransitionSpacing = 0.55
        value.waypointHeightTolerance = 0.75
        value.offRouteHeightTolerance = 1.25
        value.offRouteHeightRecovery = 1.0
        value.usesReconstructedGround = true
        return value
    }()
}

enum SegmentKind: String, Codable {
    case flat, stairsUp, stairsDown, ramp

    var isVerticalTransition: Bool { self != .flat }
    var isStairs: Bool { self == .stairsUp || self == .stairsDown }

    static func infer(from a: SIMD3<Float>, to b: SIMD3<Float>) -> Self {
        let rise = b.y - a.y
        let grade = abs(rise) / max(horizontalDistance(a, b), 0.001)
        guard abs(rise) > 0.25, grade >= 0.05 else { return .flat }
        if grade < 0.22 { return .ramp }
        return rise > 0 ? .stairsUp : .stairsDown
    }
}

struct SegmentScope {
    let index: Int // segment ends at this waypoint index
    let startID: UUID
    let endID: UUID
    let a: SIMD3<Float>
    let b: SIMD3<Float>
    let from: Float
    let to: Float
    var recordedKind: SegmentKind?
    var length: Float { horizontalDistance(a, b) }
    var length3D: Float { simd_distance(a, b) }
    var kind: SegmentKind { recordedKind ?? .infer(from: a, to: b) }
    func point(at distance: Float) -> SIMD3<Float> { a + (b - a) * (distance / max(length, 0.001)) }
}

struct FallbackFloorReference {
    let id: UUID
    let source: FloorSurface
    let routeID: UUID
    let generation: Int
    let epoch: Int
    let calibratedAt: Date
    let scopes: [SegmentScope]
    let halfWidth: Float
    var enabled = true
    var invalidReason: String?
    func covers(_ point: SIMD3<Float>, segment: Int) -> Bool {
        guard enabled, invalidReason == nil else { return false }
        return scopes.contains { scope in
            guard scope.index == segment else { return false }
            let projection = segmentProjection(point, scope.a, scope.b)
            return projection.distance >= scope.from && projection.distance <= scope.to && projection.lateral <= halfWidth
        }
    }
}

struct ArrowPlacement: Identifiable {
    let id: String
    let segment: Int
    let position: SIMD3<Float>
    let direction: SIMD3<Float>
    let isActive: Bool
    let ground: GroundMatch
    var scale: Float = 1
    var surfaceNormal: SIMD3<Float>? = nil
}

struct LayoutStatistics: Equatable, Codable {
    var candidate = 0
    var placed = 0
    var visible = 0
    var fallback = 0
    var bridged = 0
    var extended = 0
    var edge = 0
    var coverage = "notEvaluated"
    var missing: Int { candidate - placed }
}

struct NavigationLayout {
    var placements: [ArrowPlacement] = []
    var statistics = LayoutStatistics()
    var currentCoverage: String?
    var previewUnavailable = false
    var groundBySegment: [Int: SegmentGround] = [:]
}

struct DirectionTarget {
    enum Kind: String { case rejoin = "回路线", destination = "终点", start = "起点", stairPlatform = "楼梯平台", rampEnd = "坡道终点" }
    struct Key: Equatable {
        let kind: Kind
        let segment: Int
        let epoch: Int
    }
    let key: Key
    let point: SIMD3<Float>
    let distance: Float
}

struct GroundMatch {
    enum Source: String { case detected, edge, bridged, extended, fallback, mesh }
    let height: Float
    let source: Source
    var planeID: UUID? = nil
}

struct SegmentGround {
    let scope: SegmentScope
    let floors: [FloorSurface]
    let fallback: FallbackFloorReference?
    let configuration: NavigationConfiguration
    let expectedEyeHeight: Float?
    let mainHeight: Float?
    let usesVerticalGround: Bool

    init(scope: SegmentScope, device: SIMD3<Float>, floors: [FloorSurface],
         fallback: FallbackFloorReference?, configuration: NavigationConfiguration) {
        self.scope = scope
        let floors = floors.filter { !$0.isStairs }
        self.floors = floors
        self.fallback = fallback
        self.configuration = configuration
        // Use fixed samples spanning the segment so the reference does not change with the visible window.
        let last = configuration.lastArrowIndex(length: scope.length)
        let step = max(1, last / 23 + 1)
        let indices = last >= 0 ? Array(stride(from: 0, to: last, by: step)) + [last] : []
        let points = indices.map { scope.point(at: configuration.arrowDistance($0)) }
        usesVerticalGround = configuration.usesReconstructedGround && scope.kind.isVerticalTransition
        let deviceHeight = RouteLayout.unambiguousEyeHeight(at: device, floors: floors)
        let segmentHeight = points.lazy.compactMap { RouteLayout.unambiguousEyeHeight(at: $0, floors: floors) }.first
        let reference: Float?
        if usesVerticalGround {
            let heights = [scope.a, scope.b].compactMap { RouteLayout.unambiguousEyeHeight(at: $0, floors: floors) }
            if heights.count == 2, abs(heights[0] - heights[1]) <= 0.25 {
                reference = (heights[0] + heights[1]) / 2
            } else {
                reference = heights.min { abs($0 - 1.60) < abs($1 - 1.60) }
            }
        } else if configuration.usesReconstructedGround {
            reference = segmentHeight ?? deviceHeight
        } else {
            reference = deviceHeight ?? segmentHeight
        }
        expectedEyeHeight = reference
        if abs(scope.b.y - scope.a.y) <= 0.15 {
            let heights = points.compactMap {
                RouteLayout.detectedFloor(near: $0, floors: floors, expectedEyeHeight: reference)?.height
            }.sorted()
            if heights.count >= 2 {
                let middle = heights.count / 2
                mainHeight = (heights[middle] + heights[(heights.count - 1) / 2]) / 2
            } else {
                mainHeight = nil
            }
        } else {
            mainHeight = nil
        }
    }

    func platformSurface(at point: SIMD3<Float>) -> WalkableMeshIndex.Surface? {
        guard min(horizontalDistance(point, scope.a), horizontalDistance(point, scope.b)) <= 0.65,
              let floor = RouteLayout.detectedFloor(near: point, floors: floors,
                                                   expectedEyeHeight: expectedEyeHeight ?? 1.60),
              abs(point.y - floor.height - (expectedEyeHeight ?? 1.60)) <= 0.12 else { return nil }
        return .init(height: floor.height, normal: [0, 1, 0])
    }

    func strictFloor(at point: SIMD3<Float>) -> FloorSurface? {
        RouteLayout.detectedFloor(near: point, floors: floors, expectedEyeHeight: expectedEyeHeight, mainHeight: mainHeight)
    }

    func hasOutlier(at point: SIMD3<Float>) -> Bool {
        guard let mainHeight else { return false }
        return floors.contains { abs($0.height - mainHeight) > 0.12 && $0.supports(point) }
    }

    func match(at point: SIMD3<Float>, strict: FloorSurface?) -> GroundMatch? {
        if let strict { return GroundMatch(height: strict.height, source: .detected, planeID: strict.id) }
        if let edge = RouteLayout.detectedFloor(near: point, floors: floors, expectedEyeHeight: expectedEyeHeight,
                                               mainHeight: mainHeight, margin: 0.15) {
            return GroundMatch(height: edge.height, source: .edge, planeID: edge.id)
        }
        if let fallback, fallback.covers(point, segment: scope.index) {
            return GroundMatch(height: fallback.source.height, source: .fallback, planeID: fallback.source.id)
        }
        let distance = segmentProjection(point, scope.a, scope.b).distance
        guard let mainHeight, scope.length - distance <= 1, hasOutlier(at: point) else { return nil }
        let first = max(0, Int(ceil((distance - 1 - configuration.arrowOffset) / configuration.arrowSpacing)))
        let last = min(configuration.lastArrowIndex(length: scope.length),
                       Int(floor((distance - configuration.arrowOffset) / configuration.arrowSpacing)))
        guard first <= last, (first...last).contains(where: {
            strictFloor(at: scope.point(at: configuration.arrowDistance($0))) != nil
        }) else { return nil }
        return GroundMatch(height: mainHeight, source: .extended)
    }
}

/// Pure layout shared by production and tests. Device movement clips fixed samples.
enum RouteLayout {
    static func make(current: SegmentScope, next: SegmentScope?, device: SIMD3<Float>, floors: [FloorSurface],
                     fallback: FallbackFloorReference?, clearance: Float, navigating: Bool,
                     configuration: NavigationConfiguration, rejoinDistance: Float? = nil,
                     mesh: WalkableMeshIndex = WalkableMeshIndex()) -> NavigationLayout {
        var result = NavigationLayout()
        for scope in [current, next].compactMap({ $0 }) {
            result.groundBySegment[scope.index] = SegmentGround(scope: scope, device: device, floors: floors,
                                                               fallback: fallback, configuration: configuration)
        }
        let s = min(max(segmentProjection(device, current.a, current.b).distance, 0), current.length)
        let activeLookAhead = result.groundBySegment[current.index]?.usesVerticalGround == true
            ? configuration.stairLookAhead : configuration.lookAhead
        var windows: [(SegmentScope, Float, Float)] = [(current, s, min(current.length, s + activeLookAhead))]
        if let rejoinDistance {
            // A 2.5 m window fits at most four fixed samples spaced 0.65 m apart.
            windows = [(current, max(0, rejoinDistance - 1), min(current.length, rejoinDistance + 1.5))]
        } else if let next {
            let previewLookAhead = result.groundBySegment[next.index]?.usesVerticalGround == true
                ? min(activeLookAhead, configuration.stairLookAhead) : activeLookAhead
            let remaining = previewLookAhead - (current.length - s)
            if remaining > 0 { windows.append((next, 0, min(next.length, remaining))) }
        }
        for (scope, lower, upper) in windows where scope.length >= 0.5 {
            defer {
                if scope.index == current.index {
                    result.currentCoverage = coverage(candidate: result.statistics.candidate, placed: result.placements.count)
                }
            }
            guard let ground = result.groundBySegment[scope.index] else { continue }
            let active = navigating && scope.index == current.index
            if ground.usesVerticalGround, scope.kind.isStairs {
                let profile = StairProfile(ground: ground, mesh: mesh, lower: lower, upper: upper,
                                           clearance: clearance, active: active)
                result.placements.append(contentsOf: profile.arrows)
                result.statistics.candidate += profile.arrows.count + profile.missing
                continue
            }
            let first = max(0, Int(ceil((lower - configuration.arrowOffset) / configuration.arrowSpacing)))
            let last = min(configuration.lastArrowIndex(length: scope.length),
                           Int(floor((upper - configuration.arrowOffset) / configuration.arrowSpacing)))
            guard last >= first else { continue }
            let direction = simd_normalize(SIMD3<Float>(scope.b.x - scope.a.x, 0, scope.b.z - scope.a.z))
            if ground.usesVerticalGround {
                for index in first...last {
                    result.statistics.candidate += 1
                    let point = scope.point(at: configuration.arrowDistance(index))
                    let sensed = mesh.surface(at: point, eyeHeight: ground.expectedEyeHeight ?? 1.60)
                    guard let surface = sensed ?? ground.platformSurface(at: point) else { continue }
                    let tangent = simd_normalize(direction - surface.normal * simd_dot(direction, surface.normal))
                    result.placements.append(ArrowPlacement(id: "\(scope.startID)-\(scope.endID)-\(index)",
                        segment: scope.index, position: [point.x, surface.height + clearance, point.z],
                        direction: tangent, isActive: active,
                        ground: .init(height: surface.height, source: sensed == nil ? .detected : .mesh),
                        surfaceNormal: surface.normal))
                }
                continue
            }
            // Examine up to two missing positions and one observed neighbor outside each window edge.
            let sampledFirst = max(0, first - 3)
            let sampledLast = min(configuration.lastArrowIndex(length: scope.length), last + 3)
            let points = (sampledFirst...sampledLast).map { scope.point(at: configuration.arrowDistance($0)) }
            let strict = points.map { ground.strictFloor(at: $0) }
            let bridges = bridgedHeights(points: points, strict: strict, ground: ground)
            for k in first...last {
                let index = k - sampledFirst
                let point = points[index]
                result.statistics.candidate += 1
                let bridge = bridges[index].map { GroundMatch(height: $0, source: .bridged) }
                guard let match = bridge ?? ground.match(at: point, strict: strict[index]) else { continue }
                result.placements.append(ArrowPlacement(id: "\(scope.startID)-\(scope.endID)-\(k)", segment: scope.index,
                    position: [point.x, match.height + clearance, point.z], direction: direction,
                    isActive: active, ground: match))
                switch match.source {
                case .fallback: result.statistics.fallback += 1
                case .bridged: result.statistics.bridged += 1
                case .extended: result.statistics.extended += 1
                case .edge: result.statistics.edge += 1
                case .detected, .mesh: break
                }
            }
        }
        result.statistics.placed = result.placements.count
        result.statistics.visible = result.placements.count
        result.statistics.coverage = coverage(candidate: result.statistics.candidate, placed: result.statistics.placed)
        return result
    }

    private static func coverage(candidate: Int, placed: Int) -> String {
        if candidate == 0 { return "noCandidates" }
        if placed == 0 { return "unavailable" }
        return placed == candidate ? "complete" : "partial"
    }

    private static func bridgedHeights(points: [SIMD3<Float>], strict: [FloorSurface?], ground: SegmentGround) -> [Int: Float] {
        var result: [Int: Float] = [:]
        var previous: Int?
        for right in strict.indices {
            guard let rightFloor = strict[right] else { continue }
            defer { previous = right }
            guard let left = previous, let leftFloor = strict[left] else { continue }
            let gap = right - left - 1
            // Each missing sample represents one arrow spacing of uncovered route.
            guard (1...2).contains(gap), Float(gap) * ground.configuration.arrowSpacing <= 1.5,
                  abs(rightFloor.height - leftFloor.height) <= 0.08,
                  !(left + 1..<right).contains(where: { ground.hasOutlier(at: points[$0]) }) else { continue }
            for index in left + 1..<right {
                let fraction = Float(index - left) / Float(right - left)
                result[index] = leftFloor.height + fraction * (rightFloor.height - leftFloor.height)
            }
        }
        return result
    }

    static func unambiguousEyeHeight(at point: SIMD3<Float>, floors: [FloorSurface]) -> Float? {
        let heights = floors.filter { $0.supports(point) }.map(\.height)
        guard let low = heights.min(), let high = heights.max(), high - low < 0.05 else { return nil }
        return point.y - (low + high) / 2
    }

    static func detectedFloor(near point: SIMD3<Float>, floors: [FloorSurface], expectedEyeHeight: Float? = nil,
                              mainHeight: Float? = nil, margin: Float = 0) -> FloorSurface? {
        var candidates = floors.filter { floor in
            floor.supports(point, margin: margin) && (mainHeight.map { abs(floor.height - $0) <= 0.12 } ?? true)
        }
        if let expectedEyeHeight {
            let expectedFloor = point.y - expectedEyeHeight
            if let error = candidates.map({ abs($0.height - expectedFloor) }).min() {
                candidates.removeAll { abs($0.height - expectedFloor) - error >= 0.05 }
            }
        }
        return candidates.min {
            let da = horizontalDistance(point, $0.center), db = horizontalDistance(point, $1.center)
            return da == db ? $0.id.uuidString < $1.id.uuidString : da < db
        }
    }
}

func horizontalDistance(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> Float { simd_length(SIMD2(a.x - b.x, a.z - b.z)) }
func segmentProjection(_ p: SIMD3<Float>, _ a: SIMD3<Float>, _ b: SIMD3<Float>) -> (distance: Float, lateral: Float, finiteDistance: Float) {
    let v = SIMD2(b.x - a.x, b.z - a.z), w = SIMD2(p.x - a.x, p.z - a.z)
    let length = simd_length(v)
    guard length > 0.001 else { return (0, simd_length(w), simd_length(w)) }
    let d = simd_dot(w, v) / length
    return (d, simd_length(w - v * (d / length)), simd_length(w - v * (min(max(d / length, 0), 1))))
}

extension simd_float4x4 {
    var translation: SIMD3<Float> { SIMD3(columns.3.x, columns.3.y, columns.3.z) }
    var values: [Float] { (0..<4).flatMap { c in (0..<4).map { r in self[c][r] } } }
    var isFinite: Bool { values.allSatisfy(\.isFinite) }
}
