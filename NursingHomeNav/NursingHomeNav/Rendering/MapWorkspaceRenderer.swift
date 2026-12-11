import Foundation
import NursingHomeNavCore
import RealityKit
import simd
import UIKit

/// Dual-view 3D map workspace renderer owning:
/// 1) `realScaleRoot` — live scanning coverage + 1:1 semantic AR overlay aligned via WorldAnchor chain,
/// 2) `miniatureRoot` — offline-ready 0.65m floating architectural turntable with 360° rotation, zoom,
///    unscaled crisp POI nameplates, and 6-layer + NavMesh toggles.
@MainActor
final class MapWorkspaceRenderer {
    let workspaceRoot = Entity()
    let realScaleRoot = Entity()
    let miniatureRoot = Entity()
    /// Invisible, identity-transform holder of the NavMesh component and pathfinding agent, so
    /// `NavigationController` works directly in map coordinates (map frame == this entity's frame).
    let navigationRoot = Entity()

    // Live scanning containers (under realScaleRoot)
    private let liveChunksContainer = Entity()
    private let liveTrajectoryContainer = Entity()
    private let liveAnchorsContainer = Entity()
    private let livePOIsContainer = Entity()
    private var liveChunkEntities: [UUID: ModelEntity] = [:]
    private var livePOIEntities: [UUID: Entity] = [:]

    // Live chunk preview queue: newest geometry per chunk, rebuilt a few at a time with meshes generated
    // off the main actor, so the burst of anchors ARKit re-delivers when a scan starts cannot stall the UI.
    private var pendingLiveChunks: [UUID: CapturedMeshChunk] = [:]
    private var pendingLiveChunkOrder: [UUID] = []
    private var liveChunkPumpTask: Task<Void, Never>?
    /// Bumped whenever live visuals are cleared; in-flight preview builds from an older generation are dropped.
    private var liveVisualsGeneration = 0
    private static let liveChunksPerRound = 3
    private static let liveChunkRoundInterval: Duration = .milliseconds(30)

    // Live trajectory beads, merged per batch (the open batch is rebuilt as points arrive).
    private var openBeadBatchCenters: [SIMD3<Float>] = []
    private var openBeadBatchEntity: ModelEntity?
    private lazy var liveBeadMaterial = SemanticMapEntityBuilder.trajectoryBeadMaterial(colorAlpha: 0.90, opacity: 0.85)
    private lazy var liveAnchorMesh = MeshResource.generateBox(size: SIMD3(repeating: 0.11), cornerRadius: 0.025)
    private lazy var liveAnchorMaterial: UnlitMaterial = {
        var mat = UnlitMaterial(color: UIColor(red: 0.24, green: 0.72, blue: 1.0, alpha: 0.92))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.88))
        return mat
    }()

    // Resume-scan overlay: unlit floor / wall / stairs of the saved map instead of every lit layer.
    private let resumeOverlayContainer = Entity()
    private var resumeOverlayEntities: [MapVisualLayer: ModelEntity] = [:]
    private var isResumeOverlayActive = false
    private static let resumeOverlayLayers: [MapVisualLayer] = [.floor, .wall, .stairs]

    // 1:1 Inspection containers (under realScaleRoot)
    private let realScaleSemanticContainer = Entity()
    private var realScaleLayerEntities: [MapVisualLayer: ModelEntity] = [:]
    private var realScaleTrajectoryEntity: Entity?
    private var realScaleAnchorsEntity: Entity?
    private var realScalePOIsContainer = Entity()
    private var realScaleNavMeshEntity: Entity?
    /// Layer meshes of the inspected map, shared by the 1:1 overlay, the miniature and the resume overlay.
    private var layerMeshes: [MapVisualLayer: MeshResource] = [:]
    /// Bumped whenever inspection visuals are cleared, so an install still generating meshes is abandoned.
    private var inspectionGeneration = 0

    // 3D Miniature turntable containers (under miniatureRoot)
    let turntablePivot = Entity()
    private let miniatureModelScaleContainer = Entity()
    private var miniatureLayerEntities: [MapVisualLayer: ModelEntity] = [:]
    private var miniatureTrajectoryEntity: Entity?
    private var miniatureAnchorsEntity: Entity?
    private var miniatureNavMeshEntity: Entity?
    private let miniaturePOIsContainer = Entity()
    private var pedestalEntity: ModelEntity?

    // Stored map metadata for dynamic miniature re-scaling & POI highlight rebuilds
    private var currentBoundsCenter: SIMD3<Float> = .zero
    private var currentFloorY: Float = 0
    private var baseMiniatureScale: Float = 0.08
    private var userZoomMultiplier: Float = 1.0
    private var yawAngleRadians: Float = 0.35
    private var pitchAngleRadians: Float = 0.22
    private var currentPOIs: [NamedPOI] = []
    private var highlightedPOIID: UUID?
    private var hasPositionedMiniature = false

    var layerVisibility: [MapVisualLayer: Bool] = {
        var dict: [MapVisualLayer: Bool] = [:]
        for layer in MapVisualLayer.allCases {
            dict[layer] = layer.defaultVisibleInInspector
        }
        return dict
    }()

    var showTrajectory: Bool = true { didSet { applyVisibilityFlags() } }
    var showAnchors: Bool = true { didSet { applyVisibilityFlags() } }
    var showPOIs: Bool = true { didSet { applyVisibilityFlags() } }
    var showNavMeshPreview: Bool = false { didSet { applyVisibilityFlags() } }
    /// 1:1 overlay of walls / furniture / floor; POIs, trajectory and NavMesh preview are separate.
    var showRealScaleModel: Bool = true { didSet { applyVisibilityFlags() } }
    /// While resume-scanning: show every lit layer of the saved map instead of the light floor / wall overlay.
    var showFullModelDuringResume: Bool = false { didSet { applyVisibilityFlags() } }

    init() {
        workspaceRoot.name = "MapWorkspaceRoot"
        realScaleRoot.name = "RealScaleMapRoot"
        miniatureRoot.name = "MiniatureMapRoot"

        liveChunksContainer.name = "LiveScanChunks"
        liveTrajectoryContainer.name = "LiveScanTrajectory"
        liveAnchorsContainer.name = "LiveScanAnchors"
        livePOIsContainer.name = "LiveScanPOIs"
        resumeOverlayContainer.name = "ResumeScanOverlay"

        realScaleRoot.addChild(liveChunksContainer)
        realScaleRoot.addChild(liveTrajectoryContainer)
        realScaleRoot.addChild(liveAnchorsContainer)
        realScaleRoot.addChild(livePOIsContainer)
        realScaleRoot.addChild(realScaleSemanticContainer)
        realScaleRoot.addChild(resumeOverlayContainer)
        realScaleRoot.addChild(realScalePOIsContainer)

        turntablePivot.name = "MiniatureTurntablePivot"
        miniatureModelScaleContainer.name = "MiniatureModelScaleContainer"
        miniaturePOIsContainer.name = "MiniaturePOIsContainer"

        turntablePivot.addChild(miniatureModelScaleContainer)
        turntablePivot.addChild(miniaturePOIsContainer)
        miniatureRoot.addChild(turntablePivot)

        navigationRoot.name = "NavigationMeshRoot"
        workspaceRoot.addChild(realScaleRoot)
        workspaceRoot.addChild(miniatureRoot)
        workspaceRoot.addChild(navigationRoot)

        realScaleRoot.isEnabled = false
        miniatureRoot.isEnabled = false
    }

    // MARK: - Live Scanning Feedback

    func beginLiveScanningVisuals(mapOriginTransform: simd_float4x4) {
        clearAllMapVisuals()
        realScaleRoot.transform = Transform(matrix: mapOriginTransform)
        realScaleRoot.isEnabled = true
        miniatureRoot.isEnabled = false
    }

    /// Starts incremental resume-scanning visuals: keeps previously scanned 1:1 semantic layers
    /// softly visible so the user sees what is already covered, while rendering newly scanned
    /// live cyan mesh chunks, trajectory beads, WorldAnchors, and POI pins on top.
    func beginResumeScanningVisuals(
        mapOriginTransform: simd_float4x4,
        existingTrajectory: [WalkedTrajectoryPoint],
        existingAnchors: [AnchorNode],
        existingPOIs: [NamedPOI]
    ) {
        clearLiveScanVisuals()
        realScaleRoot.transform = Transform(matrix: mapOriginTransform)
        realScaleRoot.isEnabled = true
        miniatureRoot.isEnabled = false

        // Keep the saved map softly visible so the user sees what is already covered. By default only an
        // unlit floor / wall / stairs overlay (the full lit model is hundreds of thousands of translucent
        // faces); static inspection markers stay hidden so live containers own trajectory/anchors/POIs.
        realScaleSemanticContainer.isEnabled = true
        for layer in Self.resumeOverlayLayers {
            guard let mesh = layerMeshes[layer] else { continue }
            let entity = SemanticMapEntityBuilder.makeResumeOverlayEntity(layer: layer, mesh: mesh)
            resumeOverlayEntities[layer] = entity
            resumeOverlayContainer.addChild(entity)
        }
        isResumeOverlayActive = true
        applyVisibilityFlags()

        appendLiveTrajectoryPoints(existingTrajectory)
        for node in existingAnchors {
            appendLiveAnchorMarker(node)
        }
        for poi in existingPOIs {
            appendLivePOIPin(poi)
        }
    }

    func updateRealScaleTransform(_ worldFromMap: simd_float4x4) {
        realScaleRoot.transform = Transform(matrix: worldFromMap)
    }

    /// Queues the newest geometry of a scanned chunk for the live preview. Only the latest version per chunk
    /// is kept; the preview catches up a few chunks per round (data capture itself is not delayed).
    func upsertLiveScanChunk(_ mapChunk: CapturedMeshChunk) {
        if pendingLiveChunks.updateValue(mapChunk, forKey: mapChunk.id) == nil {
            pendingLiveChunkOrder.append(mapChunk.id)
        }
        guard liveChunkPumpTask == nil else { return }
        let generation = liveVisualsGeneration
        liveChunkPumpTask = Task { @MainActor [weak self] in
            await self?.pumpLiveChunks(generation: generation)
        }
    }

    private func pumpLiveChunks(generation: Int) async {
        defer { if generation == liveVisualsGeneration { liveChunkPumpTask = nil } }
        while !pendingLiveChunkOrder.isEmpty {
            let take = min(Self.liveChunksPerRound, pendingLiveChunkOrder.count)
            let ids = Array(pendingLiveChunkOrder.prefix(take))
            pendingLiveChunkOrder.removeFirst(take)
            for id in ids {
                guard let chunk = pendingLiveChunks.removeValue(forKey: id) else { continue }
                // Index filtering + mesh generation run off the main actor; only the entity swap runs here.
                // Chunks are built one after another, so an older version can never replace a newer one.
                let mesh = await Task.detached(priority: .userInitiated) { () -> MeshResource? in
                    guard let geometry = SemanticMapEntityBuilder.liveScanGeometry(from: chunk) else { return nil }
                    return try? await SemanticMapEntityBuilder.makeMeshResource(
                        name: "LiveScan_\(chunk.id.uuidString.prefix(6))",
                        positions: geometry.positions,
                        indices: geometry.indices
                    )
                }.value
                guard !Task.isCancelled, generation == liveVisualsGeneration else { return }
                liveChunkEntities.removeValue(forKey: id)?.removeFromParent()
                if let mesh {
                    let entity = ModelEntity(mesh: mesh, materials: [SemanticMapEntityBuilder.liveScanMaterial])
                    entity.name = "LiveChunk_\(id)"
                    liveChunkEntities[id] = entity
                    liveChunksContainer.addChild(entity)
                }
            }
            try? await Task.sleep(for: Self.liveChunkRoundInterval)
            guard !Task.isCancelled, generation == liveVisualsGeneration else { return }
        }
    }

    func appendLiveTrajectoryPoint(_ point: WalkedTrajectoryPoint) {
        appendLiveTrajectoryPoints([point])
    }

    /// Adds beads to the merged live trajectory: full batches become fixed entities, the last partial batch
    /// stays open and is rebuilt (at most `beadsPerBatch` beads) when the next point arrives.
    func appendLiveTrajectoryPoints(_ points: [WalkedTrajectoryPoint]) {
        guard !points.isEmpty else { return }
        let batchSize = SemanticMapEntityBuilder.beadsPerBatch
        for (index, point) in points.enumerated() {
            if openBeadBatchCenters.count >= batchSize {
                openBeadBatchCenters.removeAll(keepingCapacity: true)
                openBeadBatchEntity = nil // sealed: stays in the container as it is
            }
            openBeadBatchCenters.append(point.positionInMap + SIMD3(0, 0.05, 0))
            // Rebuild the open batch only when it fills up or at the end of this call.
            if openBeadBatchCenters.count == batchSize || index == points.count - 1 {
                openBeadBatchEntity?.removeFromParent()
                openBeadBatchEntity = SemanticMapEntityBuilder.buildBeadBatchEntity(
                    centers: openBeadBatchCenters,
                    radius: 0.05,
                    material: liveBeadMaterial
                )
                if let openBeadBatchEntity {
                    liveTrajectoryContainer.addChild(openBeadBatchEntity)
                }
            }
        }
    }

    func appendLiveAnchorMarker(_ node: AnchorNode) {
        let box = ModelEntity(mesh: liveAnchorMesh, materials: [liveAnchorMaterial])
        box.position = node.positionInMap
        liveAnchorsContainer.addChild(box)
    }

    func appendLivePOIPin(_ poi: NamedPOI) {
        livePOIEntities[poi.id]?.removeFromParent()
        let pin = SemanticMapEntityBuilder.buildPOIPinEntity(poi: poi, isMiniature: false, isHighlighted: false)
        pin.position = poi.positionInMap
        livePOIEntities[poi.id] = pin
        livePOIsContainer.addChild(pin)
    }

    func removeLivePOIPin(id: UUID) {
        livePOIEntities.removeValue(forKey: id)?.removeFromParent()
    }

    // MARK: - Dual-View Inspected Map Loading

    /// Builds the 1:1 overlay and the miniature for a cleaned map. Layer meshes are generated off the main
    /// actor and shared by both views; returns `false` if the visuals were cleared while it was generating.
    @discardableResult
    func installInspectedMap(
        cleaned: CleanedBuildingGeometry,
        manifest: BuildingMapManifest,
        navMeshRegion: NavMeshWalkableRegion?,
        headPoseInWorld: simd_float4x4?
    ) async -> Bool {
        clearLiveScanVisuals()
        clearInspectionVisuals()
        let generation = inspectionGeneration
        let meshes = await SemanticMapEntityBuilder.buildSemanticLayerMeshes(from: cleaned)
        guard generation == inspectionGeneration else { return false }
        layerMeshes = meshes

        currentBoundsCenter = cleaned.boundsCenter
        // The miniature stands on its lowest storey.
        currentFloorY = cleaned.floors.map(\.baseElevationY).min() ?? cleaned.boundsMin.y
        currentPOIs = manifest.pois
        highlightedPOIID = nil

        let span = max(1.5, cleaned.maxSpanMeters)
        baseMiniatureScale = min(0.28, max(0.025, 0.68 / span))
        userZoomMultiplier = 1.0
        yawAngleRadians = 0.35
        pitchAngleRadians = 0.22

        // 1. Build 1:1 Real-Scale semantic layers
        realScaleLayerEntities = SemanticMapEntityBuilder.makeSemanticLayerEntities(meshes: meshes, style: .realScaleOverlay)
        for entity in realScaleLayerEntities.values {
            realScaleSemanticContainer.addChild(entity)
        }

        let realTraj = SemanticMapEntityBuilder.buildTrajectoryEntity(points: manifest.walkedTrajectory, isMiniature: false)
        realScaleTrajectoryEntity = realTraj
        realScaleSemanticContainer.addChild(realTraj)

        let realAnchors = SemanticMapEntityBuilder.buildAnchorMarkersEntity(anchors: manifest.anchorNodes, isMiniature: false)
        realScaleAnchorsEntity = realAnchors
        realScaleSemanticContainer.addChild(realAnchors)

        if let navMeshRegion, let navEntity = OcclusionMeshBuilder.makeNavMeshPreviewEntity(region: navMeshRegion) {
            realScaleNavMeshEntity = navEntity
            realScaleSemanticContainer.addChild(navEntity)
        }

        // 2. Build 3D Miniature Turntable model (centered at boundsCenter XZ, resting at floorY = 0)
        miniatureLayerEntities = SemanticMapEntityBuilder.makeSemanticLayerEntities(meshes: meshes, style: .miniatureModel)
        for entity in miniatureLayerEntities.values {
            miniatureModelScaleContainer.addChild(entity)
        }

        let miniTraj = SemanticMapEntityBuilder.buildTrajectoryEntity(points: manifest.walkedTrajectory, isMiniature: true)
        miniatureTrajectoryEntity = miniTraj
        miniatureModelScaleContainer.addChild(miniTraj)

        let miniAnchors = SemanticMapEntityBuilder.buildAnchorMarkersEntity(anchors: manifest.anchorNodes, isMiniature: true)
        miniatureAnchorsEntity = miniAnchors
        miniatureModelScaleContainer.addChild(miniAnchors)

        if let navMeshRegion, let navMini = OcclusionMeshBuilder.makeNavMeshPreviewEntity(region: navMeshRegion) {
            miniatureNavMeshEntity = navMini
            miniatureModelScaleContainer.addChild(navMini)
        }

        let pedestal = SemanticMapEntityBuilder.buildPedestalDisk(radius: 0.42)
        pedestal.position = SIMD3(0, -0.012, 0)
        pedestalEntity = pedestal
        turntablePivot.addChild(pedestal)

        // Add invisible hit target on turntablePivot so RealityView DragGesture / MagnifyGesture work anywhere on the model.
        turntablePivot.components.set(InputTargetComponent(allowedInputTypes: [.direct, .indirect]))
        turntablePivot.components.set(CollisionComponent(shapes: [.generateBox(size: SIMD3(0.85, 0.45, 0.85))]))

        applyMiniatureScaleAndRotation()
        rebuildPOIPins()
        applyVisibilityFlags()

        positionMiniatureInFrontOfUser(headPose: headPoseInWorld, force: true)
        return true
    }

    func cancelResumeScanningVisuals() {
        clearLiveScanVisuals()
        applyVisibilityFlags()
    }

    func setInspectionMode(miniature: Bool, realScale: Bool) {
        miniatureRoot.isEnabled = miniature
        realScaleRoot.isEnabled = realScale
        applyVisibilityFlags()
    }

    func positionMiniatureInFrontOfUser(headPose: simd_float4x4?, force: Bool = false) {
        guard force || !hasPositionedMiniature else { return }
        if let pose = headPose {
            let headPos = pose.translation
            var forward = SIMD3<Float>(-pose.columns.2.x, 0, -pose.columns.2.z)
            let len = simd_length(forward)
            forward = len > 1e-4 ? (forward / len) : SIMD3(0, 0, -1)

            miniatureRoot.position = headPos + forward * 0.95 + SIMD3(0, -0.18, 0)
            let yaw = atan2(-forward.x, -forward.z)
            miniatureRoot.orientation = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))
            hasPositionedMiniature = true
        } else if !hasPositionedMiniature {
            // Default simulator/offline viewing position right in front of user origin.
            miniatureRoot.position = SIMD3(0, 1.15, -1.05)
            miniatureRoot.orientation = simd_quatf(angle: 0, axis: SIMD3(0, 1, 0))
            hasPositionedMiniature = true
        }
    }

    func rotateMiniature(deltaYaw: Float, deltaPitch: Float) {
        yawAngleRadians += deltaYaw
        pitchAngleRadians = simd_clamp(pitchAngleRadians + deltaPitch, -0.35, 1.15)
        applyMiniatureScaleAndRotation()
    }

    func scaleMiniature(multiplier: Float) {
        userZoomMultiplier = simd_clamp(userZoomMultiplier * multiplier, 0.35, 2.8)
        applyMiniatureScaleAndRotation()
        rebuildMiniaturePOIPinsOnly()
    }

    func resetMiniatureView(headPose: simd_float4x4?) {
        userZoomMultiplier = 1.0
        yawAngleRadians = 0.35
        pitchAngleRadians = 0.22
        applyMiniatureScaleAndRotation()
        rebuildMiniaturePOIPinsOnly()
        positionMiniatureInFrontOfUser(headPose: headPose, force: true)
    }

    func setLayer(_ layer: MapVisualLayer, visible: Bool) {
        layerVisibility[layer] = visible
        applyVisibilityFlags()
    }

    func updatePOIs(_ pois: [NamedPOI], highlightedID: UUID?) {
        self.currentPOIs = pois
        self.highlightedPOIID = highlightedID
        rebuildPOIPins()
        applyVisibilityFlags()
    }

    func highlightPOI(_ poiID: UUID?) {
        guard highlightedPOIID != poiID else { return }
        highlightedPOIID = poiID
        rebuildPOIPins()
        applyVisibilityFlags()
    }

    func clearAllMapVisuals() {
        clearLiveScanVisuals()
        clearInspectionVisuals()
        realScaleRoot.isEnabled = false
        miniatureRoot.isEnabled = false
    }

    private func clearLiveScanVisuals() {
        liveVisualsGeneration += 1
        liveChunkPumpTask?.cancel()
        liveChunkPumpTask = nil
        pendingLiveChunks.removeAll()
        pendingLiveChunkOrder.removeAll()
        liveChunksContainer.children.removeAll()
        liveTrajectoryContainer.children.removeAll()
        liveAnchorsContainer.children.removeAll()
        livePOIsContainer.children.removeAll()
        liveChunkEntities.removeAll()
        livePOIEntities.removeAll()
        openBeadBatchCenters.removeAll()
        openBeadBatchEntity = nil
        resumeOverlayContainer.children.removeAll()
        resumeOverlayEntities.removeAll()
        isResumeOverlayActive = false
    }

    private func clearInspectionVisuals() {
        inspectionGeneration += 1
        layerMeshes.removeAll()
        realScaleSemanticContainer.children.removeAll()
        realScalePOIsContainer.children.removeAll()
        realScaleLayerEntities.removeAll()
        realScaleTrajectoryEntity = nil
        realScaleAnchorsEntity = nil
        realScaleNavMeshEntity = nil

        miniatureModelScaleContainer.children.removeAll()
        miniaturePOIsContainer.children.removeAll()
        miniatureLayerEntities.removeAll()
        miniatureTrajectoryEntity = nil
        miniatureAnchorsEntity = nil
        miniatureNavMeshEntity = nil
        pedestalEntity?.removeFromParent()
        pedestalEntity = nil
    }

    private func applyMiniatureScaleAndRotation() {
        let effectiveScale = baseMiniatureScale * userZoomMultiplier
        miniatureModelScaleContainer.scale = SIMD3<Float>(repeating: effectiveScale)
        let centerOffset = SIMD3<Float>(currentBoundsCenter.x, currentFloorY, currentBoundsCenter.z)
        miniatureModelScaleContainer.position = -centerOffset * effectiveScale

        let yawQ = simd_quatf(angle: yawAngleRadians, axis: SIMD3(0, 1, 0))
        let pitchQ = simd_quatf(angle: pitchAngleRadians, axis: SIMD3(1, 0, 0))
        turntablePivot.orientation = pitchQ * yawQ

        if let pedestalEntity {
            pedestalEntity.scale = SIMD3(userZoomMultiplier, 1, userZoomMultiplier)
        }
    }

    private func rebuildPOIPins() {
        realScalePOIsContainer.children.removeAll()
        for poi in currentPOIs {
            let pin = SemanticMapEntityBuilder.buildPOIPinEntity(
                poi: poi,
                isMiniature: false,
                isHighlighted: poi.id == highlightedPOIID
            )
            pin.position = poi.positionInMap
            realScalePOIsContainer.addChild(pin)
            if let entrance = poi.entrancePositionInMap {
                realScalePOIsContainer.addChild(Self.entranceMarker(from: poi.positionInMap, to: entrance, scale: 1))
            }
        }
        rebuildMiniaturePOIPinsOnly()
    }

    private func rebuildMiniaturePOIPinsOnly() {
        miniaturePOIsContainer.children.removeAll()
        let effectiveScale = baseMiniatureScale * userZoomMultiplier
        let centerOffset = SIMD3<Float>(currentBoundsCenter.x, currentFloorY, currentBoundsCenter.z)

        for poi in currentPOIs {
            let pin = SemanticMapEntityBuilder.buildPOIPinEntity(
                poi: poi,
                isMiniature: true,
                isHighlighted: poi.id == highlightedPOIID
            )
            pin.position = (poi.positionInMap - centerOffset) * effectiveScale
            miniaturePOIsContainer.addChild(pin)
            if let entrance = poi.entrancePositionInMap {
                miniaturePOIsContainer.addChild(Self.entranceMarker(
                    from: (poi.positionInMap - centerOffset) * effectiveScale,
                    to: (entrance - centerOffset) * effectiveScale,
                    scale: effectiveScale
                ))
            }
        }
    }

    /// Navigation end point of a POI: a flat green disc on the floor plus a thin line back to the POI pin.
    private static func entranceMarker(from poiPosition: SIMD3<Float>, to entrance: SIMD3<Float>, scale: Float) -> Entity {
        let root = Entity()
        root.name = "POIEntrance"
        var discMaterial = UnlitMaterial(color: UIColor(red: 0.30, green: 0.95, blue: 0.55, alpha: 1))
        discMaterial.blending = .transparent(opacity: .init(floatLiteral: 0.75))
        let disc = ModelEntity(mesh: .generateCylinder(height: 0.01 * max(scale, 0.05), radius: 0.22 * scale), materials: [discMaterial])
        disc.position = entrance + SIMD3(0, 0.01 * scale, 0)
        root.addChild(disc)
        let flat = SIMD3<Float>(entrance.x - poiPosition.x, 0, entrance.z - poiPosition.z)
        let length = simd_length(flat)
        if length > 0.05 * scale {
            let line = ModelEntity(mesh: .generateBox(size: SIMD3(0.025 * scale, 0.005 * max(scale, 0.05), length)), materials: [discMaterial])
            line.position = SIMD3((poiPosition.x + entrance.x) / 2, entrance.y + 0.012 * scale, (poiPosition.z + entrance.z) / 2)
            line.orientation = simd_quatf(angle: atan2(flat.x, flat.z), axis: [0, 1, 0])
            root.addChild(line)
        }
        return root
    }

    private func applyVisibilityFlags() {
        // While resume-scanning the live containers own trajectory / anchors / POIs, and the saved map is
        // shown as the light overlay unless the full model was asked for.
        let resuming = isResumeOverlayActive
        let fullRealScaleModel = resuming ? showFullModelDuringResume : showRealScaleModel
        for layer in MapVisualLayer.allCases {
            let visible = layerVisibility[layer] ?? layer.defaultVisibleInInspector
            realScaleLayerEntities[layer]?.isEnabled = visible && fullRealScaleModel
            miniatureLayerEntities[layer]?.isEnabled = visible
            resumeOverlayEntities[layer]?.isEnabled = visible
        }
        resumeOverlayContainer.isEnabled = resuming && !showFullModelDuringResume
        realScaleTrajectoryEntity?.isEnabled = showTrajectory && !resuming
        miniatureTrajectoryEntity?.isEnabled = showTrajectory
        realScaleAnchorsEntity?.isEnabled = showAnchors && !resuming
        miniatureAnchorsEntity?.isEnabled = showAnchors
        realScalePOIsContainer.isEnabled = showPOIs && !resuming
        miniaturePOIsContainer.isEnabled = showPOIs
        realScaleNavMeshEntity?.isEnabled = showNavMeshPreview && !resuming
        miniatureNavMeshEntity?.isEnabled = showNavMeshPreview
    }

    private func shortestAngleDelta(from a: Float, to b: Float) -> Float {
        var delta = (b - a).truncatingRemainder(dividingBy: 2 * .pi)
        if delta > .pi { delta -= 2 * .pi }
        if delta < -.pi { delta += 2 * .pi }
        return delta
    }
}
