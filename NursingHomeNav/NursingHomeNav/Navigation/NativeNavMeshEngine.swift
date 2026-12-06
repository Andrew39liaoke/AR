import Foundation
import NursingHomeNavCore
import RealityKit
import simd

/// Sendable bridge descriptor for RealityKit `NavigationMeshResource.OffMeshConnection`.
struct NavOffMeshLink: Sendable, Equatable {
    let startPoint: SIMD3<Float>
    let endPoint: SIMD3<Float>
    let radius: Float
    let isBidirectional: Bool
    let label: String

    init(
        startPoint: SIMD3<Float>,
        endPoint: SIMD3<Float>,
        radius: Float = 0.45,
        isBidirectional: Bool = true,
        label: String = ""
    ) {
        self.startPoint = startPoint
        self.endPoint = endPoint
        self.radius = radius
        self.isBidirectional = isBidirectional
        self.label = label
    }
}

/// Native visionOS 27 RealityKit 3D NavMesh engine.
/// Tuned with `cellSize = 0.06m`, `characterRadius = 0.28m`, `walkableClimb = 0.22m` and a 30° slope limit:
/// single real steps and `0.8m+` doorways stay connected, low furniture tops are no longer walkable.
@MainActor
final class NativeNavMeshEngine: PathfindingEngineProtocol {
    enum EngineError: LocalizedError {
        case emptyGeometry
        case controllerNotReady

        var errorDescription: String? {
            switch self {
            case .emptyGeometry:
                return "扫描到的有效空间网格为空，请先多走动扫描地面与墙面。"
            case .controllerNotReady:
                return "导航网格尚未完成烘焙。"
            }
        }
    }

    private struct ControllerBox: @unchecked Sendable {
        let controller: NavigationController
    }

    private(set) var navMeshResource: NavigationMeshResource?
    private(set) var lastBakeDurationMs: Double = 0
    private(set) var lastPathfindDurationMs: Double = 0
    private(set) var bakedPolygonCount: Int = 0
    /// Island classification of the current bake. When set, every path is computed between points
    /// snapped onto the main floor island, so RealityKit never anchors a route on a table top.
    private(set) var walkableRegion: NavMeshWalkableRegion?
    /// A* + funnel on the classified NavMesh polygons (main island only). Preferred over RealityKit's
    /// `NavigationController`, whose result cannot be verified offline and was seen cutting through walls.
    private var pathfinder: NavMeshPathfinder?

    private let agentEntity = Entity()
    private var controllerBox: ControllerBox?
    private var isPathfindInFlight = false

    init() {
        agentEntity.name = "NavigationPathfindingAgent"
        agentEntity.components.set(NavigationComponent())
    }

    /// Bakes a native 3D `NavigationMeshResource` from cleaned, doorway-carved triangles.
    @discardableResult
    func bake(
        from geometry: CleanedBuildingGeometry,
        attachTo buildingRoot: Entity? = nil,
        offMeshLinks: [NavOffMeshLink] = []
    ) async throws -> NavigationMeshResource {
        let buffers = geometry.navMeshBuffers
        guard !buffers.isEmpty else {
            throw EngineError.emptyGeometry
        }

        let startTime = Date()
        let resource = try await Self.bakeResourceOffMainActor(
            triangleIndices: buffers.triangleIndices,
            vertices: buffers.vertices,
            offMeshLinks: offMeshLinks
        )
        lastBakeDurationMs = Date().timeIntervalSince(startTime) * 1000.0
        self.navMeshResource = resource
        self.walkableRegion = nil // stale until the caller classifies the new bake
        self.pathfinder = nil
        self.bakedPolygonCount = resource.polygonIndices.count

        if let buildingRoot {
            buildingRoot.components.set(NavigationMeshComponent(navigationMeshes: [resource]))
            if agentEntity.parent !== buildingRoot {
                buildingRoot.addChild(agentEntity)
            }
            let controller = try NavigationController(entity: agentEntity)
            self.controllerBox = ControllerBox(controller: controller)
        }
        return resource
    }

    func reset(from buildingRoot: Entity) {
        controllerBox?.controller.stopPathfind()
        controllerBox = nil
        isPathfindInFlight = false
        navMeshResource = nil
        walkableRegion = nil
        pathfinder = nil
        bakedPolygonCount = 0
        buildingRoot.components.remove(NavigationMeshComponent.self)
        agentEntity.removeFromParent()
    }

    func bakedPolygonData() -> (vertices: [SIMD3<Float>], polygonIndices: [[Int]])? {
        guard let navMeshResource else { return nil }
        return (navMeshResource.vertices, navMeshResource.polygonIndices)
    }

    /// `pathfinder` may be prebuilt off the main actor (its clearance raster takes a moment in Debug builds).
    func setWalkableRegion(_ region: NavMeshWalkableRegion?, pathfinder prebuilt: NavMeshPathfinder? = nil) {
        walkableRegion = region
        pathfinder = prebuilt ?? region.map { NavMeshPathfinder(region: $0) }
    }

    /// Why the last `computePath` returned nil (shown to the user / diagnostics).
    private(set) var lastFailureReason: String?

    /// Path between two points in map coordinates. The NavMesh must have been baked with `attachTo:` an
    /// entity whose transform is identity in the map frame (see `MapWorkspaceRenderer.navigationRoot`).
    func computePath(from start: SIMD3<Float>, to goal: SIMD3<Float>) async -> [SIMD3<Float>]? {
        if let pathfinder {
            let startTime = Date()
            defer { lastPathfindDurationMs = Date().timeIntervalSince(startTime) * 1000.0 }
            guard pathfinder.region.snapForNavigation(start, maxHorizontalDistance: 2.0, maxVerticalDistance: 1.0) != nil else {
                lastFailureReason = "你当前的位置不在主通道上"
                return nil
            }
            guard pathfinder.region.snapForNavigation(goal) != nil else {
                lastFailureReason = "目的地附近没有与主通道连通的地面"
                return nil
            }
            guard let path = pathfinder.findPath(from: start, to: goal), path.count >= 2 else {
                lastFailureReason = "未找到可通行路线"
                return nil
            }
            lastFailureReason = nil
            return path
        }
        guard let box = controllerBox else {
            lastFailureReason = "导航网格尚未就绪"
            return nil
        }
        guard !isPathfindInFlight else {
            lastFailureReason = "上一条路线仍在计算"
            return nil
        }
        var start = start
        var goal = goal
        if let walkableRegion {
            // Off the main floor (e.g. only a bench top is nearby) there is no valid route: fail
            // instead of letting RealityKit snap onto a disconnected island.
            guard let s = walkableRegion.snapForNavigation(start, maxHorizontalDistance: 2.0, maxVerticalDistance: 1.0) else {
                lastFailureReason = "你当前的位置不在主通道上"
                return nil
            }
            guard let g = walkableRegion.snapForNavigation(goal) else {
                lastFailureReason = "目的地附近没有与主通道连通的地面"
                return nil
            }
            start = s
            goal = g
        }
        isPathfindInFlight = true
        defer { isPathfindInFlight = false }

        let startTime = Date()
        let nodes = await box.controller.computePath(from: start, to: goal)
        lastPathfindDurationMs = Date().timeIntervalSince(startTime) * 1000.0
        guard let nodes, nodes.count >= 2 else {
            lastFailureReason = "未找到可通行路线"
            return nil
        }
        lastFailureReason = nil
        return nodes.map(\.position)
    }

    private nonisolated static func bakeResourceOffMainActor(
        triangleIndices: [UInt32],
        vertices: [SIMD3<Float>],
        offMeshLinks: [NavOffMeshLink]
    ) async throws -> NavigationMeshResource {
        // Elderly / walker / wheelchair friendly limits:
        // - slope 30°: MeshCleaner flattens raw LiDAR floor ripples before baking, so a strict slope no longer
        //   shreds the floor, while sloped furniture surfaces stop counting as walkable.
        // - climb 0.22m: still connects a real single step (~15–20cm, e.g. corridor → lobby) but no longer
        //   lets the agent "climb" onto 30–35cm low tables, bed frames or box tops.
        // - radius 0.28m: more wall/obstacle clearance; with 6cm cells a 0.8m doorway keeps ~0.2m free width.
        let configuration = NavigationMeshResource.Configuration(
            cellSize: 0.06,
            cellHeight: 0.06,
            walkableSlopeAngle: 30.0,
            characterHeight: 1.85,
            walkableClimb: 0.22,
            characterRadius: 0.28
        )
        let connections = offMeshLinks.map { link in
            NavigationMeshResource.OffMeshConnection(
                startPoint: link.startPoint,
                endPoint: link.endPoint,
                radius: link.radius,
                isBidirectional: link.isBidirectional,
                label: link.label
            )
        }
        return try await NavigationMeshResource(
            triangleIndices: triangleIndices,
            vertices: vertices,
            offMeshConnections: connections,
            configuration: configuration
        )
    }
}
