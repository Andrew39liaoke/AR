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
/// Tuned with `cellSize = 0.06m` and `characterRadius = 0.22m` so standard `0.75-0.85m`
/// indoor doorways remain open and connected for both inspection preview and future navigation.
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
        bakedPolygonCount = 0
        buildingRoot.components.remove(NavigationMeshComponent.self)
        agentEntity.removeFromParent()
    }

    func bakedPolygonData() -> (vertices: [SIMD3<Float>], polygonIndices: [[Int]])? {
        guard let navMeshResource else { return nil }
        return (navMeshResource.vertices, navMeshResource.polygonIndices)
    }

    func computePath(from start: SIMD3<Float>, to goal: SIMD3<Float>) async -> [SIMD3<Float>]? {
        guard let box = controllerBox, !isPathfindInFlight else { return nil }
        isPathfindInFlight = true
        defer { isPathfindInFlight = false }

        let startTime = Date()
        let nodes = await box.controller.computePath(from: start, to: goal)
        lastPathfindDurationMs = Date().timeIntervalSince(startTime) * 1000.0
        guard let nodes, !nodes.isEmpty else { return nil }
        return nodes.map(\.position)
    }

    private nonisolated static func bakeResourceOffMainActor(
        triangleIndices: [UInt32],
        vertices: [SIMD3<Float>],
        offMeshLinks: [NavOffMeshLink]
    ) async throws -> NavigationMeshResource {
        // Fine voxelization & slim 0.22m radius ensure standard 0.75-0.85m doorways stay open.
        let configuration = NavigationMeshResource.Configuration(
            cellSize: 0.06,
            cellHeight: 0.06,
            walkableSlopeAngle: 48.0,
            characterHeight: 1.85,
            walkableClimb: 0.35,
            characterRadius: 0.22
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
