import Foundation
import NursingHomeNavCore
import simd

/// Records an entire floor scan in Map Space:
/// - Anti-culling retention of all scanned MeshAnchors and PlaneAnchors,
/// - Walked floor trajectory sampling (every 0.35m) for doorway carving & visual breadcrumbs,
/// - Local WorldAnchor chain tracking (every 6.5m, room transitions, and POIs),
/// - On-the-fly POI tagging with category auto-numbering.
@MainActor
final class BuildingMapRecorder {
    private(set) var mapOriginTransform: simd_float4x4 = matrix_identity_float4x4
    private(set) var mapFromWorld: simd_float4x4 = matrix_identity_float4x4 { didSet { publishMapFromWorld() } }
    private(set) var hasEstablishedOrigin: Bool = false { didSet { publishMapFromWorld() } }
    /// Called with the map-from-world transform new mesh chunks should be decoded with (`nil` until the
    /// map origin exists), so the sensing service can decode straight into map space.
    var onMapFromWorldChanged: ((simd_float4x4?) -> Void)?

    private(set) var meshChunks: [UUID: CapturedMeshChunk] = [:]
    /// Running totals over `meshChunks`, kept up to date on every change instead of summed on each query.
    private(set) var totalTriangleCount: Int = 0
    private var meshFloorAreaTotal: Float = 0
    private(set) var floorPlanes: [UUID: CapturedFloorPlane] = [:]
    private(set) var anchorNodes: [AnchorNode] = []
    private(set) var walkedTrajectory: [WalkedTrajectoryPoint] = []
    private(set) var pois: [NamedPOI] = []
    private(set) var ignoredRemovalCount: Int = 0
    private(set) var estimatedFloorYInMap: Float = -1.55

    // Existing map metadata when resuming/expanding a previously saved map.
    private(set) var editingMapID: UUID?
    private(set) var editingMapCreatedAt: Date?
    private(set) var editingMapDisplayName: String?
    /// Chunk IDs that came from the saved map when resuming; everything else was captured this session.
    private(set) var inheritedChunkIDs: Set<UUID> = []

    var isResumingExistingMap: Bool { editingMapID != nil }

    private var lastAnchorRoomID: UUID?

    var chunkCount: Int { meshChunks.count }
    var planeCount: Int { floorPlanes.count }
    var anchorCount: Int { anchorNodes.count }
    var poiCount: Int { pois.count }

    var estimatedFloorArea: Float {
        if meshFloorAreaTotal > 0.5 { return meshFloorAreaTotal }
        return floorPlanes.values.reduce(0) { $0 + $1.area }
    }

    private func publishMapFromWorld() {
        onMapFromWorldChanged?(hasEstablishedOrigin ? mapFromWorld : nil)
    }

    /// Inserts or replaces a chunk, keeping the running totals in step.
    private func storeChunk(_ chunk: CapturedMeshChunk) {
        if let old = meshChunks.updateValue(chunk, forKey: chunk.id) {
            totalTriangleCount -= old.faceCount
            meshFloorAreaTotal -= old.approximateFloorArea
        }
        totalTriangleCount += chunk.faceCount
        meshFloorAreaTotal += chunk.approximateFloorArea
    }

    func reset() {
        mapOriginTransform = matrix_identity_float4x4
        mapFromWorld = matrix_identity_float4x4
        hasEstablishedOrigin = false
        meshChunks.removeAll()
        totalTriangleCount = 0
        meshFloorAreaTotal = 0
        floorPlanes.removeAll()
        anchorNodes.removeAll()
        walkedTrajectory.removeAll()
        pois.removeAll()
        ignoredRemovalCount = 0
        estimatedFloorYInMap = -1.55
        editingMapID = nil
        editingMapCreatedAt = nil
        editingMapDisplayName = nil
        inheritedChunkIDs.removeAll()
        lastAnchorRoomID = nil
    }

    /// Hydrates recorder state from an existing saved map aligned to the live world via `worldFromMap`,
    /// enabling seamless incremental scanning of missed corners or newly entered rooms.
    func resumeFromSavedMap(_ loaded: LoadedBuildingMap, worldFromMap: simd_float4x4) {
        reset()
        mapOriginTransform = worldFromMap
        mapFromWorld = simd_inverse(worldFromMap)
        hasEstablishedOrigin = true

        editingMapID = loaded.manifest.mapID
        editingMapCreatedAt = loaded.manifest.createdAt
        editingMapDisplayName = loaded.manifest.displayName

        for chunk in loaded.chunks {
            storeChunk(chunk)
        }
        inheritedChunkIDs = Set(loaded.chunks.map(\.id))
        for plane in loaded.planes {
            floorPlanes[plane.id] = plane
        }
        anchorNodes = loaded.manifest.anchorNodes
        walkedTrajectory = loaded.manifest.walkedTrajectory
        pois = loaded.manifest.pois
        estimatedFloorYInMap = loaded.manifest.floors.first?.baseElevationY ?? -1.55
        lastAnchorRoomID = walkedTrajectory.last?.roomID
    }

    /// Updates the live `worldFromMap` alignment smoothly during incremental resume-scanning
    /// so newly scanned meshes stay registered to the saved anchor chain without drift.
    func updateAlignmentDuringResume(worldFromMap: simd_float4x4) {
        guard hasEstablishedOrigin else { return }
        mapOriginTransform = worldFromMap
        mapFromWorld = simd_inverse(worldFromMap)
    }

    /// Locks Map Space origin on the first tracked pose so `+Y` is strictly gravity up.
    func establishOriginIfNeeded(from headPoseInWorld: simd_float4x4) -> Bool {
        guard !hasEstablishedOrigin else { return false }
        let horizontalOrigin = AnchorChainRelocalizer.horizontalOriginTransform(from: headPoseInWorld)
        mapOriginTransform = horizontalOrigin
        mapFromWorld = simd_inverse(horizontalOrigin)
        hasEstablishedOrigin = true
        estimatedFloorYInMap = -1.55
        return true
    }

    func worldToMapPosition(_ worldPos: SIMD3<Float>) -> SIMD3<Float> {
        let p = mapFromWorld * SIMD4(worldPos, 1)
        return SIMD3(p.x, p.y, p.z)
    }

    func worldToMapTransform(_ worldTransform: simd_float4x4) -> simd_float4x4 {
        mapFromWorld * worldTransform
    }

    /// Stores a scanned chunk. `alreadyInMapSpace` chunks were decoded with `mapFromWorld` by the sensing
    /// service; others are world-space and transformed here.
    func ingestMesh(id: UUID, chunk: CapturedMeshChunk?, isRemoval: Bool, alreadyInMapSpace: Bool) -> CapturedMeshChunk? {
        if isRemoval {
            ignoredRemovalCount += 1
            return nil
        }
        guard let chunk else { return nil }
        let mapChunk = alreadyInMapSpace ? chunk : transformChunkToMap(chunk)
        storeChunk(mapChunk)
        return mapChunk
    }

    func ingestPlane(id: UUID, worldPlane: CapturedFloorPlane?, isRemoval: Bool) {
        if isRemoval { return }
        guard let worldPlane else { return }
        let mapCorners = worldPlane.worldCorners.map { worldToMapPosition($0) }
        let mapY = mapCorners.reduce(Float(0)) { $0 + $1.y } / max(1, Float(mapCorners.count))
        let mapPlane = CapturedFloorPlane(
            id: worldPlane.id,
            worldCorners: mapCorners,
            elevationY: mapY,
            width: worldPlane.width,
            depth: worldPlane.depth,
            isStairs: worldPlane.isStairs
        )
        floorPlanes[id] = mapPlane

        // Refine floor elevation estimate from non-stair floor planes.
        if !worldPlane.isStairs && worldPlane.area >= 0.4 {
            let floorPlanesOnly = floorPlanes.values.filter { !$0.isStairs }
            if !floorPlanesOnly.isEmpty {
                let weightedSum = floorPlanesOnly.reduce(Float(0)) { $0 + $1.elevationY * $1.area }
                let totalArea = floorPlanesOnly.reduce(Float(0)) { $0 + $1.area }
                if totalArea > 0.1 {
                    estimatedFloorYInMap = weightedSum / totalArea
                }
            }
        }
    }

    /// Splits retained chunks into those inherited from the saved map and those captured this session.
    func partitionedChunks() -> (inherited: [CapturedMeshChunk], fresh: [CapturedMeshChunk]) {
        var inherited: [CapturedMeshChunk] = []
        var fresh: [CapturedMeshChunk] = []
        for chunk in meshChunks.values {
            if inheritedChunkIDs.contains(chunk.id) {
                inherited.append(chunk)
            } else {
                fresh.append(chunk)
            }
        }
        return (inherited, fresh)
    }

    func mergeSnapshot(_ chunks: [CapturedMeshChunk], alreadyInMapSpace: Bool) {
        for chunk in chunks {
            storeChunk(alreadyInMapSpace ? chunk : transformChunkToMap(chunk))
        }
    }

    /// Estimates the user's current floor position in Map Space from their live world head pose.
    func estimateFloorPositionInMap(from headPoseInWorld: simd_float4x4) -> SIMD3<Float> {
        let headInMap = worldToMapPosition(headPoseInWorld.translation)
        // Use detected floor plane elevation if within plausible eye-height range [0.8m, 2.2m].
        let drop = headInMap.y - estimatedFloorYInMap
        let floorY: Float = (drop >= 0.8 && drop <= 2.2) ? estimatedFloorYInMap : (headInMap.y - 1.55)
        return SIMD3(headInMap.x, floorY, headInMap.z)
    }

    /// Appends a walked trajectory sample if the user moved >= 0.35m horizontally from the last sample.
    @discardableResult
    func recordTrajectoryIfMoved(
        headPoseInWorld: simd_float4x4,
        roomID: UUID?
    ) -> WalkedTrajectoryPoint? {
        let floorPos = estimateFloorPositionInMap(from: headPoseInWorld)
        if let last = walkedTrajectory.last,
           simd_distance(last.positionInMap, floorPos) < 0.35 {
            return nil
        }
        // Also keep the raw head height + capture time so offline analysis can separate real steps
        // from vertical drift and explain trajectory jumps.
        let headInMap = worldToMapPosition(headPoseInWorld.translation)
        let point = WalkedTrajectoryPoint(
            positionInMap: floorPos,
            floorID: 1,
            roomID: roomID,
            headYInMap: headInMap.y,
            capturedAt: Date().timeIntervalSince1970
        )
        walkedTrajectory.append(point)
        return point
    }

    /// Decides whether to drop another persisted WorldAnchor along the scan path (every ~6.5m or new room).
    func suggestedAnchorKind(for headPoseInWorld: simd_float4x4, roomID: UUID?) -> AnchorKind? {
        if anchorNodes.isEmpty {
            return .origin
        }
        let posInMap = worldToMapPosition(headPoseInWorld.translation)
        let nearestDist = anchorNodes.map { simd_distance($0.positionInMap, posInMap) }.min() ?? .greatestFiniteMagnitude

        if let roomID, roomID != lastAnchorRoomID, nearestDist >= 2.5 {
            return .roomTransition
        }
        // Corridor anchors every ~5 m so long corridors always have one nearby for 1:1 alignment.
        if nearestDist >= 5.0 {
            return .corridor
        }
        return nil
    }

    func recordAnchorNode(id: UUID, worldTransform: simd_float4x4, kind: AnchorKind, roomID: UUID?) -> AnchorNode {
        let mapFromAnchor = worldToMapTransform(worldTransform)
        let node = AnchorNode(worldAnchorID: id, matrix: mapFromAnchor, floorID: 1, kind: kind)
        anchorNodes.append(node)
        lastAnchorRoomID = roomID
        return node
    }

    func nextDefaultPOIName(for category: POICategory) -> String {
        let existingCount = pois.filter { $0.category == category }.count
        return "\(category.displayTitle) \(existingCount + 1)"
    }

    @discardableResult
    func addPOI(
        name: String?,
        category: POICategory,
        headPoseInWorld: simd_float4x4,
        roomID: UUID?,
        note: String = ""
    ) -> NamedPOI {
        let trimmed = name?.trimmingCharacters(in: .whitespacesAndNewlines) ?? ""
        let resolvedName = trimmed.isEmpty ? nextDefaultPOIName(for: category) : trimmed
        let floorPos = estimateFloorPositionInMap(from: headPoseInWorld)
        let nearestAnchor = anchorNodes.min {
            simd_distance($0.positionInMap, floorPos) < simd_distance($1.positionInMap, floorPos)
        }?.worldAnchorID

        let poi = NamedPOI(
            name: resolvedName,
            category: category,
            floorID: 1,
            roomID: roomID,
            positionInMap: floorPos,
            nearestAnchorID: nearestAnchor,
            note: note
        )
        pois.append(poi)
        return poi
    }

    @discardableResult
    func removeLastPOI() -> NamedPOI? {
        pois.popLast()
    }

    @discardableResult
    func removePOI(id: UUID) -> NamedPOI? {
        guard let index = pois.firstIndex(where: { $0.id == id }) else { return nil }
        return pois.remove(at: index)
    }

    func buildCleanedGeometry(
        rooms: [SavedRoomSummary],
        using cleaner: MeshCleaner = MeshCleaner()
    ) -> CleanedBuildingGeometry {
        cleaner.clean(
            chunks: Array(meshChunks.values),
            planes: Array(floorPlanes.values),
            walkedTrajectory: walkedTrajectory,
            rooms: rooms
        )
    }

    func makeManifest(
        displayName: String,
        cleaned: CleanedBuildingGeometry,
        rooms: [SavedRoomSummary]
    ) -> BuildingMapManifest {
        BuildingMapManifest(
            mapID: editingMapID ?? UUID(),
            displayName: editingMapDisplayName ?? displayName,
            createdAt: editingMapCreatedAt ?? Date(),
            updatedAt: Date(),
            estimatedFloorArea: cleaned.totalFloorArea,
            maxSpanMeters: cleaned.maxSpanMeters,
            boundsMin: cleaned.boundsMin,
            boundsMax: cleaned.boundsMax,
            floors: cleaned.floors,
            rooms: rooms,
            anchorNodes: anchorNodes,
            pois: pois,
            walkedTrajectory: walkedTrajectory
        )
    }

    private func transformChunkToMap(_ worldChunk: CapturedMeshChunk) -> CapturedMeshChunk {
        guard hasEstablishedOrigin else { return worldChunk }
        let mapVertices = worldChunk.vertices.map { worldToMapPosition($0) }
        return CapturedMeshChunk(
            id: worldChunk.id,
            vertices: mapVertices,
            triangleIndices: worldChunk.triangleIndices,
            faceClassifications: worldChunk.faceClassifications,
            approximateFloorArea: worldChunk.approximateFloorArea
        )
    }
}
