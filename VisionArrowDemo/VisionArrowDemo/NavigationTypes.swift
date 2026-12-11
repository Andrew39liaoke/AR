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
    func syncMeshSnapshots()
}

@MainActor extension TrackingSource {
    func syncMeshSnapshots() {}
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
    /// 相邻两段水平夹角达到该值才在拐点放转弯箭头（弧度，默认 30°）。
    var turnMinimumAngle: Float = .pi / 6
    /// 走过拐点后，转弯箭头继续保留的距离（米）：目标在离拐点 0.75 m 时就会切到下一段，
    /// 保留到新路段上约 0.8 m（一两步），让人转身过程中还能看到，转过去之后就淡出。
    var turnCueKeepDistance: Float = 0.8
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

/// 箭头外观：直行、转弯（拐点前最后一支）、楼梯 V 形。
enum ArrowStyle: String {
    case straight, turnLeft, turnRight, stairs

    /// 两段路水平方向夹角达到 `minimumAngle` 时返回左转或右转；折返（约 180°）按左转处理。
    static func turn(from a: SegmentScope, to b: SegmentScope, minimumAngle: Float) -> ArrowStyle? {
        let d1 = SIMD2(a.b.x - a.a.x, a.b.z - a.a.z), d2 = SIMD2(b.b.x - b.a.x, b.b.z - b.a.z)
        guard simd_length(d1) > 0.01, simd_length(d2) > 0.01 else { return nil }
        let u = simd_normalize(d1), v = simd_normalize(d2)
        guard acos(min(max(simd_dot(u, v), -1), 1)) >= minimumAngle else { return nil }
        // 俯视（Y 轴朝上）时，叉积 y 分量为正表示逆时针，即向左转。
        return u.y * v.x - u.x * v.y >= 0 ? .turnLeft : .turnRight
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
    var style: ArrowStyle = .straight
}

/// 拐点处的转弯提示，挂在拐点那个路点的地标上方显示（地面高度与可见性跟随地标）。
/// 独立于普通箭头，不计入覆盖率统计。
struct TurnCue: Identifiable {
    /// 拐点路点（进入段的终点）。
    let waypointID: UUID
    /// 进入拐点时的水平行进方向。
    let direction: SIMD3<Float>
    let style: ArrowStyle
    let isActive: Bool
    var id: UUID { waypointID }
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
    var turnCues: [TurnCue] = []
    var statistics = LayoutStatistics()
    var stairDiagnostics = StairDiagnostics()
    var currentCoverage: String?
    var previewUnavailable = false
    var groundBySegment: [Int: SegmentGround] = [:]
}

extension NavigationLayout {
    /// 楼梯段上的箭头统一用 V 形（包括模拟器替换出的逐级箭头）。转弯由 `turnCues` 单独提示。
    mutating func applyArrowStyles(current: SegmentScope, next: SegmentScope?) {
        let stairSegments = Set([current, next].compactMap { $0 }.filter { $0.kind.isStairs }.map(\.index))
        for index in placements.indices where stairSegments.contains(placements[index].segment) {
            placements[index].style = .stairs
        }
    }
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
    enum Source: String { case detected, edge, bridged, extended, fallback, mesh, stairPlane }
    let height: Float
    let source: Source
    var planeID: UUID? = nil
}

struct SegmentGround {
    let scope: SegmentScope
    let floors: [FloorSurface]
    let stairFloors: [FloorSurface]
    let fallback: FallbackFloorReference?
    let configuration: NavigationConfiguration
    let expectedEyeHeight: Float?
    let mainHeight: Float?
    let startFloorHeight: Float?
    let endFloorHeight: Float?
    let usesVerticalGround: Bool

    init(scope: SegmentScope, device: SIMD3<Float>, floors: [FloorSurface],
         fallback: FallbackFloorReference?, configuration: NavigationConfiguration) {
        self.scope = scope
        let flatFloors = floors.filter { !$0.isStairs }
        self.floors = flatFloors
        self.stairFloors = floors.filter(\.isStairs)
        self.fallback = fallback
        self.configuration = configuration
        // Use fixed samples spanning the segment so the reference does not change with the visible window.
        let last = configuration.lastArrowIndex(length: scope.length)
        let step = max(1, last / 23 + 1)
        let indices = last >= 0 ? Array(stride(from: 0, to: last, by: step)) + [last] : []
        let points = indices.map { scope.point(at: configuration.arrowDistance($0)) }
        usesVerticalGround = configuration.usesReconstructedGround && scope.kind.isVerticalTransition
        let deviceHeight = RouteLayout.unambiguousEyeHeight(at: device, floors: flatFloors)
        let segmentHeight = points.lazy.compactMap { RouteLayout.unambiguousEyeHeight(at: $0, floors: flatFloors) }.first
        let reference: Float?
        if usesVerticalGround {
            let heights = [scope.a, scope.b].compactMap { RouteLayout.unambiguousEyeHeight(at: $0, floors: flatFloors) }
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
        if usesVerticalGround {
            let startFloor = RouteLayout.detectedFloor(near: scope.a, floors: flatFloors, expectedEyeHeight: reference)
                ?? RouteLayout.detectedFloor(near: scope.a, floors: flatFloors, expectedEyeHeight: reference, margin: 0.15)
            let endFloor = RouteLayout.detectedFloor(near: scope.b, floors: flatFloors, expectedEyeHeight: reference)
                ?? RouteLayout.detectedFloor(near: scope.b, floors: flatFloors, expectedEyeHeight: reference, margin: 0.15)
            startFloorHeight = startFloor?.height
            endFloorHeight = endFloor?.height
        } else {
            startFloorHeight = nil
            endFloorHeight = nil
        }
        if abs(scope.b.y - scope.a.y) <= 0.15 {
            let heights = points.compactMap {
                RouteLayout.detectedFloor(near: $0, floors: flatFloors, expectedEyeHeight: reference)?.height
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

    var verticalHeightRange: ClosedRange<Float> {
        let eye = expectedEyeHeight ?? 1.60
        let low = min(startFloorHeight ?? (scope.a.y - eye), endFloorHeight ?? (scope.b.y - eye))
        let high = max(startFloorHeight ?? (scope.a.y - eye), endFloorHeight ?? (scope.b.y - eye))
        return (low - 0.20)...(high + 0.20)
    }

    var verticalHeightTolerance: Float {
        max(0.45, min(abs(scope.b.y - scope.a.y) * 0.65, 0.95))
    }

    func flatBufferSurface(at point: SIMD3<Float>, referenceHeight: Float) -> WalkableMeshIndex.Surface? {
        let candidates = floors.filter { floor in
            floor.contains(point) && abs(floor.height - referenceHeight) <= 0.08
        }
        guard let best = candidates.min(by: { abs($0.height - referenceHeight) < abs($1.height - referenceHeight) }) else {
            return nil
        }
        return .init(height: best.height, normal: [0, 1, 0])
    }

    func contiguousFlatBufferEnd(fromStart: Bool, maxSpan: Float, spacing: Float) -> Float? {
        let limit = min(scope.length, maxSpan)
        if fromStart {
            guard let refH = startFloorHeight else { return nil }
            var furthest: Float?
            var d: Float = 0
            while d <= limit + 0.001 {
                guard flatBufferSurface(at: scope.point(at: d), referenceHeight: refH) != nil else { break }
                furthest = d
                d += spacing
            }
            return furthest
        } else {
            guard let refH = endFloorHeight else { return nil }
            let lowerLimit = max(0, scope.length - limit)
            var earliest: Float?
            var d = scope.length
            while d >= lowerLimit - 0.001 {
                guard flatBufferSurface(at: scope.point(at: d), referenceHeight: refH) != nil else { break }
                earliest = d
                d -= spacing
            }
            return earliest
        }
    }

    func bufferPlatformSurface(at point: SIMD3<Float>, distance: Float,
                               startBufferEnd: Float?, endBufferStart: Float?) -> WalkableMeshIndex.Surface? {
        if let startBufferEnd, distance <= startBufferEnd + 0.001, let refH = startFloorHeight,
           let surface = flatBufferSurface(at: point, referenceHeight: refH) {
            return surface
        }
        if let endBufferStart, distance >= endBufferStart - 0.001, let refH = endFloorHeight,
           let surface = flatBufferSurface(at: point, referenceHeight: refH) {
            return surface
        }
        return platformSurface(at: point)
    }

    func stairPlaneSurface(at point: SIMD3<Float>, direction: SIMD3<Float>,
                           heightRange: ClosedRange<Float>) -> WalkableMeshIndex.Surface? {
        guard !stairFloors.isEmpty else { return nil }
        let dir2 = SIMD2(direction.x, direction.z)
        let dirLength = simd_length(dir2)
        guard dirLength > 0.001 else { return nil }
        let unitDir = dir2 / dirLength
        let eye = expectedEyeHeight ?? 1.60
        let expected = point.y - eye
        let tolerance = verticalHeightTolerance
        let candidates = stairFloors.filter { plane in
            guard plane.transform.isFinite, plane.width.isFinite, plane.depth.isFinite,
                  plane.width > 0, plane.depth > 0,
                  plane.contains(point, margin: 0.03),
                  (0.40...2.60).contains(point.y - plane.height),
                  heightRange.contains(plane.height),
                  abs(plane.height - expected) <= tolerance else { return false }
            let xAxis = SIMD2(plane.transform.columns.0.x, plane.transform.columns.0.z)
            let zAxis = SIMD2(plane.transform.columns.2.x, plane.transform.columns.2.z)
            let spanAlongRoute = abs(simd_dot(xAxis, unitDir)) * plane.width + abs(simd_dot(zAxis, unitDir)) * plane.depth
            // Only accept single-tread or small transition planes; reject whole-flight bounding rectangles.
            return spanAlongRoute >= 0.14 && spanAlongRoute <= 0.62
        }
        guard let best = candidates.min(by: { a, b in
            let ea = abs(a.height - expected), eb = abs(b.height - expected)
            if abs(ea - eb) >= 0.05 { return ea < eb }
            let da = horizontalDistance(point, a.center), db = horizontalDistance(point, b.center)
            return da == db ? a.id.uuidString < b.id.uuidString : da < db
        }) else { return nil }
        return .init(height: best.height, normal: [0, 1, 0])
    }

    func platformSurface(at point: SIMD3<Float>) -> WalkableMeshIndex.Surface? {
        let nearStart = horizontalDistance(point, scope.a) <= 0.65
        let nearEnd = horizontalDistance(point, scope.b) <= 0.65
        guard nearStart || nearEnd else { return nil }
        let eye = expectedEyeHeight ?? 1.60
        guard let floor = RouteLayout.detectedFloor(near: point, floors: floors, expectedEyeHeight: eye) else { return nil }
        let tolerance: Float = (horizontalDistance(point, scope.a) <= 0.15 || horizontalDistance(point, scope.b) <= 0.15) ? 0.25 : 0.12
        guard abs(point.y - floor.height - eye) <= tolerance else { return nil }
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
                     mesh: WalkableMeshIndex = WalkableMeshIndex(), previous: SegmentScope? = nil) -> NavigationLayout {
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
                if scope.index == current.index || !current.kind.isStairs {
                    result.stairDiagnostics = profile.diagnostics
                }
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
                    let sensed = mesh.surface(at: point, eyeHeight: ground.expectedEyeHeight ?? 1.60,
                                              heightTolerance: ground.verticalHeightTolerance,
                                              heightRange: ground.verticalHeightRange)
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
                case .detected, .mesh, .stairPlane: break
                }
            }
        }
        result.statistics.placed = result.placements.count
        result.statistics.visible = result.placements.count
        result.statistics.coverage = coverage(candidate: result.statistics.candidate, placed: result.statistics.placed)
        if rejoinDistance == nil {
            // 即将到达的拐点（current → next）在可视距离内就提示；刚走过的拐点（previous → current）再保留一段距离。
            var corners: [(incoming: SegmentScope, outgoing: SegmentScope)] = []
            if let previous, s <= configuration.turnCueKeepDistance { corners.append((previous, current)) }
            if let next, current.length - s <= activeLookAhead { corners.append((current, next)) }
            for corner in corners {
                guard let style = ArrowStyle.turn(from: corner.incoming, to: corner.outgoing,
                                                  minimumAngle: configuration.turnMinimumAngle) else { continue }
                let incoming = corner.incoming.b - corner.incoming.a
                result.turnCues.append(TurnCue(waypointID: corner.incoming.endID,
                    direction: simd_normalize(SIMD3<Float>(incoming.x, 0, incoming.z)),
                    style: style, isActive: navigating))
            }
        }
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
