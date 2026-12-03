import Foundation
import NursingHomeNavCore
import RealityKit
import simd

/// Manages the RealityKit `buildingRoot`, occlusion mesh, pooled navigation arrows,
/// destination beacon, arrival effect, and debug visualizations.
@MainActor
final class NavigationPathRenderer {
    let buildingRoot = Entity()
    let assetProvider: any NavigationVisualAssetProvider

    private let arrowsContainer = Entity()
    private let destinationContainer = Entity()
    private let occlusionContainer = Entity()
    private let debugContainer = Entity()

    private var activeArrowEntries: [(entity: Entity, kind: PathVisualKind)] = []
    private var occlusionEntity: ModelEntity?
    private var navMeshDebugEntity: ModelEntity?
    private var samplesDebugEntity: Entity?
    private var elapsedAnimationTime: TimeInterval = 0

    var isOcclusionEnabled: Bool = true {
        didSet {
            occlusionContainer.isEnabled = isOcclusionEnabled
        }
    }

    var showNavMeshDebug: Bool = false {
        didSet {
            navMeshDebugEntity?.isEnabled = showNavMeshDebug
        }
    }

    var showWalkableSamplesDebug: Bool = false {
        didSet {
            samplesDebugEntity?.isEnabled = showWalkableSamplesDebug
        }
    }

    init(assetProvider: any NavigationVisualAssetProvider) {
        self.assetProvider = assetProvider
        buildingRoot.name = "NursingHomeBuildingRoot"
        arrowsContainer.name = "NavigationArrowsContainer"
        destinationContainer.name = "DestinationMarkerContainer"
        occlusionContainer.name = "BuildingOcclusionContainer"
        debugContainer.name = "DebugVisualsContainer"

        buildingRoot.addChild(occlusionContainer)
        buildingRoot.addChild(debugContainer)
        buildingRoot.addChild(arrowsContainer)
        buildingRoot.addChild(destinationContainer)
    }

    func preloadVisualAssets() async {
        try? await assetProvider.preloadAssets()
    }

    func installBuildingVisuals(
        occlusionBuffers: RawMeshBuffers,
        bakedPolygons: (vertices: [SIMD3<Float>], polygonIndices: [[Int]])?,
        walkableSamples: [WalkableSample]
    ) {
        clearBuildingVisuals()

        if let occ = try? OcclusionMeshBuilder.makeOcclusionEntity(from: occlusionBuffers) {
            occlusionEntity = occ
            occlusionContainer.addChild(occ)
            occlusionContainer.isEnabled = isOcclusionEnabled
        }

        if let bakedPolygons,
           let navDebug = try? OcclusionMeshBuilder.makeNavMeshDebugEntity(
               vertices: bakedPolygons.vertices,
               polygonIndices: bakedPolygons.polygonIndices
           ) {
            navDebug.isEnabled = showNavMeshDebug
            navMeshDebugEntity = navDebug
            debugContainer.addChild(navDebug)
        }

        let samplesRoot = OcclusionMeshBuilder.makeWalkableSamplesDebugEntity(samples: walkableSamples)
        samplesRoot.isEnabled = showWalkableSamplesDebug
        samplesDebugEntity = samplesRoot
        debugContainer.addChild(samplesRoot)
    }

    func renderRoute(
        _ route: ProcessedRoute,
        activeWaypointIndex: Int,
        targetName: String,
        floorLabel: String,
        maxVisibleAheadMeters: Float = 12.0,
        maxArrowCount: Int = 22
    ) {
        clearArrowsOnly()

        guard !route.waypoints.isEmpty else { return }
        let startIdx = max(0, min(activeWaypointIndex, route.waypoints.count - 1))
        let baseDist = route.waypoints[startIdx].distanceFromStart

        var placed = 0
        for idx in startIdx..<route.waypoints.count {
            if placed >= maxArrowCount { break }
            let wp = route.waypoints[idx]
            if wp.distanceFromStart - baseDist > maxVisibleAheadMeters {
                break
            }

            let visualKind = PathVisualKind(segmentKind: wp.segmentKind)
            let arrow = assetProvider.makeArrowEntity(for: visualKind)

            // Context-aware height: flat arrows hover gently above floor; stair arrows rise safely to chest height.
            let verticalOffset: Float = (visualKind == .stairsUp || visualKind == .stairsDown) ? 1.0 : 0.07
            let position = wp.position + SIMD3(0, verticalOffset, 0)

            var forward = wp.forward
            if visualKind == .flatCorridor || visualKind == .localDetour {
                forward.y = 0
            }
            let forwardLen = simd_length(forward)
            let safeForward = forwardLen > 1e-4 ? (forward / forwardLen) : SIMD3<Float>(0, 0, -1)

            arrow.position = position
            arrow.look(at: position + safeForward, from: position, relativeTo: arrowsContainer)

            arrowsContainer.addChild(arrow)
            activeArrowEntries.append((arrow, visualKind))
            placed += 1
        }

        if destinationContainer.children.isEmpty, let dest = route.destination {
            let marker = assetProvider.makeDestinationMarkerEntity(targetName: targetName, floorLabel: floorLabel)
            marker.position = dest
            destinationContainer.addChild(marker)
        }
    }

    func triggerArrivalEffect(at destinationInMap: SIMD3<Float>, targetName: String) {
        clearArrowsOnly()
        destinationContainer.children.removeAll()
        assetProvider.playArrivalEffect(at: destinationInMap, in: buildingRoot, targetName: targetName)
    }

    func clearRouteVisuals() {
        clearArrowsOnly()
        destinationContainer.children.removeAll()
        assetProvider.clearArrivalEffect()
    }

    func clearBuildingVisuals() {
        clearRouteVisuals()
        occlusionContainer.children.removeAll()
        debugContainer.children.removeAll()
        occlusionEntity = nil
        navMeshDebugEntity = nil
        samplesDebugEntity = nil
    }

    func tickAnimations(deltaTime: TimeInterval) {
        guard !activeArrowEntries.isEmpty else { return }
        elapsedAnimationTime += deltaTime
        let total = activeArrowEntries.count
        for (index, entry) in activeArrowEntries.enumerated() {
            assetProvider.updateArrowAnimation(
                entity: entry.entity,
                indexInPath: index,
                totalCount: total,
                elapsedTime: elapsedAnimationTime,
                kind: entry.kind
            )
        }
    }

    private func clearArrowsOnly() {
        arrowsContainer.children.removeAll()
        activeArrowEntries.removeAll()
    }
}
