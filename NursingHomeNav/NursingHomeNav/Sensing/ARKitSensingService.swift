import ARKit
import Foundation
import Metal
import NursingHomeNavCore
import QuartzCore
import simd

/// ARKit sensing adapter for visionOS 27.
/// Combines WorldTracking, SceneReconstruction (.classification), Horizontal PlaneDetection,
/// and RoomTrackingProvider with safe background buffer decoding and live WorldAnchor tracking.
@MainActor
final class ARKitSensingService {
    struct DeviceSample: Sendable {
        let pose: simd_float4x4?
        let isTracked: Bool
        let reason: String
    }

    enum SensingError: LocalizedError {
        case worldTrackingUnsupported
        case permissionDenied
        case providerNotRunning

        var errorDescription: String? {
            switch self {
            case .worldTrackingUnsupported:
                return "当前环境不支持 ARKit 世界追踪，请在 Apple Vision Pro 真机上运行。"
            case .permissionDenied:
                return "未获得世界感知权限，请在系统设置中允许本应用访问周围环境数据。"
            case .providerNotRunning:
                return "空间感知服务尚未启动。"
            }
        }
    }

    /// (anchor id, decoded chunk, isRemoval, chunk is already in map space).
    var onMeshUpdate: ((UUID, CapturedMeshChunk?, Bool, Bool) -> Void)?
    var onPlaneUpdate: ((UUID, CapturedFloorPlane?, Bool) -> Void)?
    var onWorldAnchorsChanged: (([UUID: simd_float4x4]) -> Void)?
    var onRoomChanged: ((UUID?, Int) -> Void)?
    var onAuthorizationChanged: ((Bool, String) -> Void)?
    var onStatusMessage: ((String) -> Void)?

    private(set) var liveTrackedWorldAnchors: [UUID: simd_float4x4] = [:]
    /// When set, mesh chunks are decoded straight into map space (folded into the per-vertex anchor transform
    /// the decoder applies anyway, off the main actor) instead of being re-transformed on the main actor.
    var meshMapFromWorld: simd_float4x4?
    private(set) var currentRoomID: UUID?
    private(set) var trackedRoomCount: Int = 0

    private var session: ARKitSession?
    private var worldTracking: WorldTrackingProvider?
    private var sceneReconstruction: SceneReconstructionProvider?
    private var planeDetection: PlaneDetectionProvider?
    private var roomTracking: RoomTrackingProvider?
    private var tasks: [Task<Void, Never>] = []
    /// Bumped on every start / stop: world coordinates are only comparable within one generation.
    private(set) var generation = 0

    // Mesh update throttling with a trailing flush: an update that arrives < 0.25s after the previous
    // processed one is parked here and decoded shortly after, so the FINAL geometry of every MeshAnchor
    // is always ingested (dropping it left chunk-aligned, straight-edged holes in saved maps).
    private static let meshThrottleInterval: TimeInterval = 0.25
    private var meshLastProcessedTime: [UUID: TimeInterval] = [:]
    private var pendingMeshAnchors: [UUID: (anchor: MeshAnchor, version: Int, timestamp: TimeInterval)] = [:]
    private var pendingMeshFlushTasks: [UUID: Task<Void, Never>] = [:]
    private var meshReceivedVersion: [UUID: Int] = [:]
    private var meshDeliveredVersion: [UUID: Int] = [:]

    var isRunning: Bool {
        worldTracking?.state == .running
    }

    func start(includeSceneReconstruction: Bool = true) async throws {
        stop()
        guard WorldTrackingProvider.isSupported else {
            throw SensingError.worldTrackingUnsupported
        }

        generation += 1
        let token = generation

        let session = ARKitSession()
        let world = WorldTrackingProvider()
        let planes = PlaneDetectionProvider.isSupported
            ? PlaneDetectionProvider(alignments: [.horizontal])
            : nil
        let reconstruction = (includeSceneReconstruction && SceneReconstructionProvider.isSupported)
            ? SceneReconstructionProvider(modes: [.classification])
            : nil
        let rooms = RoomTrackingProvider.isSupported ? RoomTrackingProvider() : nil

        self.session = session
        self.worldTracking = world
        self.planeDetection = planes
        self.sceneReconstruction = reconstruction
        self.roomTracking = rooms

        let authResult = await session.requestAuthorization(for: [.worldSensing])
        guard token == generation else { throw CancellationError() }
        if let status = authResult[.worldSensing], status != .allowed {
            onAuthorizationChanged?(false, String(describing: status))
            throw SensingError.permissionDenied
        }
        onAuthorizationChanged?(true, "allowed")

        subscribeSessionEvents(session: session, token: token)
        subscribeWorldAnchors(world: world, token: token)
        if let planes {
            subscribePlanes(planes: planes, token: token)
        }
        if let reconstruction {
            subscribeMeshes(reconstruction: reconstruction, token: token)
        }
        if let rooms {
            subscribeRooms(rooms: rooms, token: token)
        }

        var providers: [any DataProvider] = [world]
        if let planes { providers.append(planes) }
        if let reconstruction { providers.append(reconstruction) }
        if let rooms { providers.append(rooms) }

        do {
            try await session.run(providers)
        } catch {
            guard token == generation else { throw CancellationError() }
            // Fallback without RoomTrackingProvider if device/environment rejects it.
            if rooms != nil {
                self.roomTracking = nil
                var fallbackProviders: [any DataProvider] = [world]
                if let planes { fallbackProviders.append(planes) }
                if let reconstruction { fallbackProviders.append(reconstruction) }
                try await session.run(fallbackProviders)
            } else {
                throw error
            }
        }
        guard token == generation else { throw CancellationError() }

        // Seed already-restored WorldAnchors so relocalization can succeed immediately.
        await syncAllWorldAnchors()
        onStatusMessage?("空间感知已启动。")
    }

    func stop() {
        generation += 1
        tasks.forEach { $0.cancel() }
        tasks.removeAll()
        pendingMeshFlushTasks.values.forEach { $0.cancel() }
        pendingMeshFlushTasks.removeAll()
        pendingMeshAnchors.removeAll()
        meshLastProcessedTime.removeAll()
        meshReceivedVersion.removeAll()
        meshDeliveredVersion.removeAll()
        session?.stop()
        session = nil
        worldTracking = nil
        sceneReconstruction = nil
        planeDetection = nil
        roomTracking = nil
        liveTrackedWorldAnchors.removeAll()
        currentRoomID = nil
        trackedRoomCount = 0
    }

    func syncAllWorldAnchors() async {
        guard let worldTracking, worldTracking.state == .running else { return }
        if let anchors = await worldTracking.allAnchors {
            for anchor in anchors where anchor.isTracked {
                liveTrackedWorldAnchors[anchor.id] = anchor.originFromAnchorTransform
            }
            onWorldAnchorsChanged?(liveTrackedWorldAnchors)
        }
    }

    func sampleDevicePose() -> DeviceSample {
        guard let worldTracking, worldTracking.state == .running else {
            return DeviceSample(pose: nil, isTracked: false, reason: "追踪服务未运行")
        }
        let timestamp = CACurrentMediaTime()
        guard let anchor = worldTracking.queryDeviceAnchor(atTimestamp: timestamp) else {
            return DeviceSample(pose: nil, isTracked: false, reason: "暂未获取设备位姿")
        }
        guard anchor.isTracked else {
            return DeviceSample(pose: nil, isTracked: false, reason: "空间追踪受限，请放慢移动")
        }
        return DeviceSample(
            pose: anchor.originFromAnchorTransform,
            isTracked: true,
            reason: "已追踪"
        )
    }

    func addPersistentWorldAnchor(at transform: simd_float4x4) async throws -> UUID {
        guard let worldTracking, worldTracking.state == .running else {
            throw SensingError.providerNotRunning
        }
        let anchor = WorldAnchor(originFromAnchorTransform: transform)
        try await worldTracking.addAnchor(anchor)
        liveTrackedWorldAnchors[anchor.id] = transform
        return anchor.id
    }

    /// Snapshot of every mesh anchor ARKit still holds, plus any parked (throttled) latest updates for
    /// anchors ARKit has meanwhile dropped from `allAnchors` (far-away areas), so nothing is lost at save.
    /// `inMapSpace` tells whether the chunks were decoded with `meshMapFromWorld`.
    func captureAllExistingMeshChunks() async -> (chunks: [CapturedMeshChunk], inMapSpace: Bool) {
        var anchorsByID: [UUID: MeshAnchor] = [:]
        for (id, pending) in pendingMeshAnchors {
            anchorsByID[id] = pending.anchor
        }
        pendingMeshFlushTasks.values.forEach { $0.cancel() }
        pendingMeshFlushTasks.removeAll()
        pendingMeshAnchors.removeAll()

        if let sceneReconstruction, sceneReconstruction.state == .running {
            for anchor in sceneReconstruction.allAnchors {
                anchorsByID[anchor.id] = anchor
            }
        }
        let mapFromWorld = meshMapFromWorld
        guard !anchorsByID.isEmpty else { return ([], mapFromWorld != nil) }
        let anchors = Array(anchorsByID.values)
        let chunks = await Task.detached(priority: .userInitiated) {
            anchors.compactMap { MeshAnchorDecoder.decode($0, mapFromWorld: mapFromWorld) }
        }.value
        return (chunks, mapFromWorld != nil)
    }

    func snapshotRooms(mapFromWorld: simd_float4x4) -> [SavedRoomSummary] {
        guard let roomTracking, roomTracking.state == .running else { return [] }
        let all = roomTracking.allAnchors
        return all.enumerated().map { index, anchor in
            let worldTransform = anchor.originFromAnchorTransform
            let mapTransform = mapFromWorld * worldTransform
            let bounds = MeshAnchorDecoder.boundsInMap(
                geometry: anchor.geometry,
                mapFromAnchor: mapTransform
            )
            return SavedRoomSummary(
                id: anchor.id,
                label: "房间 \(index + 1)",
                boundsMin: bounds.min,
                boundsMax: bounds.max
            )
        }
    }

    private func subscribeSessionEvents(session: ARKitSession, token: Int) {
        tasks.append(Task { [weak self] in
            for await event in session.events {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                switch event {
                case .authorizationChanged(let type, let status):
                    if type == .worldSensing {
                        self.onAuthorizationChanged?(status == .allowed, String(describing: status))
                    }
                case .dataProviderStateChanged(let providers, let state, let error):
                    let names = providers.map { String(describing: type(of: $0)) }.joined(separator: ", ")
                    let detail = error.map { " (\($0.localizedDescription))" } ?? ""
                    self.onStatusMessage?("数据源[\(names)]：\(state)\(detail)")
                @unknown default:
                    break
                }
            }
        })
    }

    private func subscribeWorldAnchors(world: WorldTrackingProvider, token: Int) {
        tasks.append(Task { [weak self] in
            for await update in world.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                let anchor = update.anchor
                if update.event == .removed || !anchor.isTracked {
                    self.liveTrackedWorldAnchors.removeValue(forKey: anchor.id)
                } else {
                    self.liveTrackedWorldAnchors[anchor.id] = anchor.originFromAnchorTransform
                }
                self.onWorldAnchorsChanged?(self.liveTrackedWorldAnchors)
            }
        })
    }

    private func subscribeRooms(rooms: RoomTrackingProvider, token: Int) {
        tasks.append(Task { [weak self] in
            for await _ in rooms.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                self.currentRoomID = rooms.currentRoomAnchor?.id
                self.trackedRoomCount = rooms.allAnchors.count
                self.onRoomChanged?(self.currentRoomID, self.trackedRoomCount)
            }
        })
    }

    private func subscribePlanes(planes: PlaneDetectionProvider, token: Int) {
        tasks.append(Task { [weak self] in
            for await update in planes.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                let anchor = update.anchor
                if update.event == .removed {
                    self.onPlaneUpdate?(anchor.id, nil, true)
                    continue
                }
                guard anchor.alignment == .horizontal else { continue }
                let isFloor = anchor.surfaceClassification == .floor
                let isStairs = anchor.surfaceClassification == .stairs
                guard isFloor || isStairs else { continue }

                guard let plane = MeshAnchorDecoder.decodeHorizontalPlane(anchor, isStairs: isStairs) else {
                    continue
                }
                self.onPlaneUpdate?(anchor.id, plane, false)
            }
        })
    }

    private func subscribeMeshes(reconstruction: SceneReconstructionProvider, token: Int) {
        tasks.append(Task { [weak self] in
            for await update in reconstruction.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                let anchor = update.anchor
                if update.event == .removed {
                    // Removal is ignored by the recorder (keeps the last geometry), but a parked update
                    // for this anchor is still worth ingesting before it goes away.
                    self.meshLastProcessedTime.removeValue(forKey: anchor.id)
                    self.onMeshUpdate?(anchor.id, nil, true, false)
                    continue
                }

                let version = (self.meshReceivedVersion[anchor.id] ?? 0) + 1
                self.meshReceivedVersion[anchor.id] = version

                if let prev = self.meshLastProcessedTime[anchor.id],
                   update.timestamp - prev < Self.meshThrottleInterval {
                    self.parkMeshUpdate(anchor, version: version, timestamp: update.timestamp, token: token)
                    continue
                }
                self.meshLastProcessedTime[anchor.id] = update.timestamp
                self.pendingMeshAnchors.removeValue(forKey: anchor.id)
                await self.decodeAndDeliverMesh(anchor, version: version, token: token)
            }
        })
    }

    /// Keeps only the newest throttled update per anchor and schedules one trailing decode for it.
    private func parkMeshUpdate(_ anchor: MeshAnchor, version: Int, timestamp: TimeInterval, token: Int) {
        pendingMeshAnchors[anchor.id] = (anchor, version, timestamp)
        guard pendingMeshFlushTasks[anchor.id] == nil else { return }
        let id = anchor.id
        pendingMeshFlushTasks[id] = Task { [weak self] in
            try? await Task.sleep(for: .milliseconds(Int(Self.meshThrottleInterval * 1000) + 50))
            guard let self, !Task.isCancelled, token == self.generation else { return }
            self.pendingMeshFlushTasks[id] = nil
            guard let pending = self.pendingMeshAnchors.removeValue(forKey: id) else { return }
            self.meshLastProcessedTime[id] = pending.timestamp
            await self.decodeAndDeliverMesh(pending.anchor, version: pending.version, token: token)
        }
    }

    /// Decodes off the main actor and delivers only if no newer version of this anchor was delivered meanwhile.
    private func decodeAndDeliverMesh(_ anchor: MeshAnchor, version: Int, token: Int) async {
        let mapFromWorld = meshMapFromWorld
        let decoded = await Task.detached(priority: .utility) {
            MeshAnchorDecoder.decode(anchor, mapFromWorld: mapFromWorld)
        }.value
        guard !Task.isCancelled, token == generation else { return }
        guard let decoded, version > (meshDeliveredVersion[anchor.id] ?? 0) else { return }
        meshDeliveredVersion[anchor.id] = version
        onMeshUpdate?(anchor.id, decoded, false, mapFromWorld != nil)
    }
}

private enum MeshAnchorDecoder {
    /// Decodes an anchor's mesh in world space, or in map space when `mapFromWorld` is given. The floor-area
    /// estimate is always measured on the world-space geometry (as before).
    static func decode(_ anchor: MeshAnchor, mapFromWorld: simd_float4x4? = nil) -> CapturedMeshChunk? {
        let geometry = anchor.geometry
        let transform = anchor.originFromAnchorTransform
        let verticesSource = geometry.vertices
        let facesElement = geometry.faces

        guard isFiniteTransform(transform),
              verticesSource.format == .float3,
              isValidSource(verticesSource, elementWidth: 12),
              facesElement.primitive == .triangle,
              facesElement.buffer.storageMode != .private,
              [2, 4].contains(facesElement.bytesPerIndex),
              facesElement.count > 0,
              facesElement.count <= facesElement.buffer.length / (3 * facesElement.bytesPerIndex) else {
            return nil
        }

        var worldVertices: [SIMD3<Float>] = []
        worldVertices.reserveCapacity(verticesSource.count)
        let vertexBase = verticesSource.buffer.contents()
        for i in 0..<verticesSource.count {
            let ptr = vertexBase.advanced(by: verticesSource.offset + i * verticesSource.stride)
            let lx = ptr.loadUnaligned(fromByteOffset: 0, as: Float.self)
            let ly = ptr.loadUnaligned(fromByteOffset: 4, as: Float.self)
            let lz = ptr.loadUnaligned(fromByteOffset: 8, as: Float.self)
            let world = transform * SIMD4(lx, ly, lz, 1)
            worldVertices.append(SIMD3(world.x, world.y, world.z))
        }

        let indexBase = facesElement.buffer.contents()
        let bytesPerIndex = facesElement.bytesPerIndex
        var triangleIndices: [UInt32] = []
        triangleIndices.reserveCapacity(facesElement.count * 3)

        let classificationSource = geometry.classifications.flatMap { source in
            (isValidSource(source, elementWidth: 1) && source.count == facesElement.count) ? source : nil
        }
        var classifications: [UInt8] = []
        classifications.reserveCapacity(facesElement.count)

        var approxFloorArea: Float = 0

        for faceIndex in 0..<facesElement.count {
            let i0 = readIndex(base: indexBase, index: faceIndex * 3, bytesPerIndex: bytesPerIndex)
            let i1 = readIndex(base: indexBase, index: faceIndex * 3 + 1, bytesPerIndex: bytesPerIndex)
            let i2 = readIndex(base: indexBase, index: faceIndex * 3 + 2, bytesPerIndex: bytesPerIndex)
            guard worldVertices.indices.contains(Int(i0)),
                  worldVertices.indices.contains(Int(i1)),
                  worldVertices.indices.contains(Int(i2)) else {
                continue
            }

            let cls: UInt8
            if let classificationSource {
                cls = classificationSource.buffer.contents().loadUnaligned(
                    fromByteOffset: classificationSource.offset + faceIndex * classificationSource.stride,
                    as: UInt8.self
                )
            } else {
                cls = 0
            }

            triangleIndices.append(i0)
            triangleIndices.append(i1)
            triangleIndices.append(i2)
            classifications.append(cls)

            if cls == SemanticSurfaceClass.floor.rawValue || cls == SemanticSurfaceClass.none.rawValue {
                let a = worldVertices[Int(i0)]
                let b = worldVertices[Int(i1)]
                let c = worldVertices[Int(i2)]
                let cross = simd_cross(b - a, c - a)
                let len = simd_length(cross)
                if len > 1e-5 && (cross.y / len) >= 0.85 {
                    approxFloorArea += len * 0.5
                }
            }
        }

        guard !triangleIndices.isEmpty else { return nil }
        let outputVertices: [SIMD3<Float>]
        if let mapFromWorld {
            outputVertices = worldVertices.map { v in
                let p = mapFromWorld * SIMD4(v, 1)
                return SIMD3(p.x, p.y, p.z)
            }
        } else {
            outputVertices = worldVertices
        }
        return CapturedMeshChunk(
            id: anchor.id,
            vertices: outputVertices,
            triangleIndices: triangleIndices,
            faceClassifications: classifications,
            approximateFloorArea: approxFloorArea
        )
    }

    static func boundsInMap(
        geometry: MeshAnchor.Geometry,
        mapFromAnchor: simd_float4x4
    ) -> (min: SIMD3<Float>, max: SIMD3<Float>) {
        let verticesSource = geometry.vertices
        guard isFiniteTransform(mapFromAnchor),
              verticesSource.format == .float3,
              isValidSource(verticesSource, elementWidth: 12) else {
            let t = mapFromAnchor.translation
            return (t - SIMD3(1, 0, 1), t + SIMD3(1, 2.5, 1))
        }
        var minV = SIMD3<Float>(repeating: Float.greatestFiniteMagnitude)
        var maxV = SIMD3<Float>(repeating: -Float.greatestFiniteMagnitude)
        let vertexBase = verticesSource.buffer.contents()
        for i in 0..<verticesSource.count {
            let ptr = vertexBase.advanced(by: verticesSource.offset + i * verticesSource.stride)
            let lx = ptr.loadUnaligned(fromByteOffset: 0, as: Float.self)
            let ly = ptr.loadUnaligned(fromByteOffset: 4, as: Float.self)
            let lz = ptr.loadUnaligned(fromByteOffset: 8, as: Float.self)
            let p = mapFromAnchor * SIMD4(lx, ly, lz, 1)
            let v = SIMD3(p.x, p.y, p.z)
            if v.isAllFinite {
                minV = simd_min(minV, v)
                maxV = simd_max(maxV, v)
            }
        }
        guard minV.x < maxV.x else {
            let t = mapFromAnchor.translation
            return (t - SIMD3(1, 0, 1), t + SIMD3(1, 2.5, 1))
        }
        return (minV, maxV)
    }

    /// Extracts a strictly gravity-aligned horizontal quad from a `PlaneAnchor`,
    /// preferring `geometry.meshVertices` (axis-convention independent) and dynamically
    /// selecting the two horizontal basis columns of `centerTransform` so visionOS plane
    /// extent axis permutations can never stand a floor plane up vertically.
    static func decodeHorizontalPlane(_ anchor: PlaneAnchor, isStairs: Bool) -> CapturedFloorPlane? {
        let originFromAnchor = anchor.originFromAnchorTransform
        let extent = anchor.geometry.extent
        let centerTransform = originFromAnchor * extent.anchorFromExtentTransform
        guard isFiniteTransform(originFromAnchor), isFiniteTransform(centerTransform) else {
            return nil
        }

        // Identify the 2 horizontal tangent axes dynamically (smallest |y| among the 3 basis columns),
        // making extraction immune to whether extent puts its normal on local +X, +Y, or +Z.
        let cols: [SIMD3<Float>] = [
            SIMD3(centerTransform.columns.0.x, centerTransform.columns.0.y, centerTransform.columns.0.z),
            SIMD3(centerTransform.columns.1.x, centerTransform.columns.1.y, centerTransform.columns.1.z),
            SIMD3(centerTransform.columns.2.x, centerTransform.columns.2.y, centerTransform.columns.2.z)
        ]
        let normalizedCols = cols.map { v -> SIMD3<Float> in
            let len = simd_length(v)
            return len > 1e-5 ? (v / len) : SIMD3(0, 1, 0)
        }
        let sortedByVerticality = normalizedCols.enumerated().sorted { abs($0.element.y) < abs($1.element.y) }
        let normalAxis = sortedByVerticality[2].element
        if !isStairs && abs(normalAxis.y) < 0.85 {
            return nil
        }

        // Project the two horizontal basis axes strictly onto XZ and orthonormalize them.
        var uAxis = SIMD3<Float>(sortedByVerticality[0].element.x, 0, sortedByVerticality[0].element.z)
        if simd_length(uAxis) < 1e-4 {
            uAxis = SIMD3(1, 0, 0)
        } else {
            uAxis = simd_normalize(uAxis)
        }
        let vAxis = SIMD3<Float>(-uAxis.z, 0, uAxis.x)

        // Primary path: tightly fit the anchor's real triangulated `meshVertices` in world space.
        let verticesSource = anchor.geometry.meshVertices
        if verticesSource.format == .float3, isValidSource(verticesSource, elementWidth: 12) {
            let vertexBase = verticesSource.buffer.contents()
            var minU: Float = .greatestFiniteMagnitude
            var maxU: Float = -.greatestFiniteMagnitude
            var minV: Float = .greatestFiniteMagnitude
            var maxV: Float = -.greatestFiniteMagnitude
            var minY: Float = .greatestFiniteMagnitude
            var maxY: Float = -.greatestFiniteMagnitude
            var sumY: Float = 0
            var validCount = 0
            // Real plane shape (X, Z per vertex, in the same order as the mesh) for `CapturedFloorPlane.meshXZ`.
            var shapeXZ: [SIMD2<Float>] = []
            shapeXZ.reserveCapacity(verticesSource.count)
            var allVerticesFinite = true

            for i in 0..<verticesSource.count {
                let ptr = vertexBase.advanced(by: verticesSource.offset + i * verticesSource.stride)
                let lx = ptr.loadUnaligned(fromByteOffset: 0, as: Float.self)
                let ly = ptr.loadUnaligned(fromByteOffset: 4, as: Float.self)
                let lz = ptr.loadUnaligned(fromByteOffset: 8, as: Float.self)
                let w = originFromAnchor * SIMD4(lx, ly, lz, 1)
                let p = SIMD3(w.x, w.y, w.z)
                guard p.isAllFinite else {
                    allVerticesFinite = false
                    continue
                }
                shapeXZ.append(SIMD2(p.x, p.z))
                let u = simd_dot(p, uAxis)
                let v = simd_dot(p, vAxis)
                minU = min(minU, u)
                maxU = max(maxU, u)
                minV = min(minV, v)
                maxV = max(maxV, v)
                minY = min(minY, p.y)
                maxY = max(maxY, p.y)
                sumY += p.y
                validCount += 1
            }

            if validCount >= 3 {
                if !isStairs && (maxY - minY) > 0.20 {
                    return nil
                }
                let width = maxU - minU
                let depth = maxV - minV
                guard width > 0.10, depth > 0.10 else { return nil }
                let avgY = sumY / Float(validCount)
                let yOffset = SIMD3<Float>(0, avgY, 0)
                let worldCorners: [SIMD3<Float>] = [
                    uAxis * minU + vAxis * minV + yOffset,
                    uAxis * minU + vAxis * maxV + yOffset,
                    uAxis * maxU + vAxis * maxV + yOffset,
                    uAxis * maxU + vAxis * minV + yOffset
                ]
                // Keep the real shape too (an L-shaped corridor is not its bounding rectangle). Only when every
                // vertex was valid, so indices still line up with `shapeXZ`.
                let shape = allVerticesFinite
                    ? readPlaneTriangleIndices(anchor.geometry.meshFaces, vertexCount: shapeXZ.count)
                        .flatMap { CapturedFloorPlane.shape(xz: shapeXZ, indices: $0) }
                    : nil
                return CapturedFloorPlane(
                    id: anchor.id,
                    worldCorners: worldCorners,
                    elevationY: avgY,
                    width: width,
                    depth: depth,
                    isStairs: isStairs,
                    meshXZ: shape?.meshXZ,
                    meshIndices: shape?.meshIndices,
                    meshArea: shape?.meshArea
                )
            }
        }

        // Fallback path: construct a strictly horizontal quad at center.y from extent dimensions.
        let halfW = extent.width * 0.5
        let halfD = extent.height * 0.5
        guard halfW > 0.05, halfD > 0.05 else { return nil }
        let center = SIMD3<Float>(
            centerTransform.columns.3.x,
            centerTransform.columns.3.y,
            centerTransform.columns.3.z
        )
        guard center.isAllFinite else { return nil }

        let worldCorners: [SIMD3<Float>] = [
            center - uAxis * halfW - vAxis * halfD,
            center - uAxis * halfW + vAxis * halfD,
            center + uAxis * halfW + vAxis * halfD,
            center + uAxis * halfW - vAxis * halfD
        ]
        return CapturedFloorPlane(
            id: anchor.id,
            worldCorners: worldCorners,
            elevationY: center.y,
            width: extent.width,
            depth: extent.height,
            isStairs: isStairs
        )
    }

    /// Triangle indices of a plane's `meshFaces`, `nil` when the element is not a readable triangle list.
    private static func readPlaneTriangleIndices(_ faces: GeometryElement, vertexCount: Int) -> [UInt32]? {
        guard faces.primitive == .triangle,
              faces.buffer.storageMode != .private,
              [2, 4].contains(faces.bytesPerIndex),
              faces.count > 0,
              faces.count <= faces.buffer.length / (3 * faces.bytesPerIndex) else {
            return nil
        }
        let base = faces.buffer.contents()
        var indices: [UInt32] = []
        indices.reserveCapacity(faces.count * 3)
        for k in 0..<(faces.count * 3) {
            let index = readIndex(base: base, index: k, bytesPerIndex: faces.bytesPerIndex)
            guard Int(index) < vertexCount else { return nil }
            indices.append(index)
        }
        return indices
    }

    private static func readIndex(base: UnsafeMutableRawPointer, index: Int, bytesPerIndex: Int) -> UInt32 {
        let offset = index * bytesPerIndex
        if bytesPerIndex == 2 {
            return UInt32(base.loadUnaligned(fromByteOffset: offset, as: UInt16.self))
        }
        return base.loadUnaligned(fromByteOffset: offset, as: UInt32.self)
    }

    private static func isValidSource(_ source: GeometrySource, elementWidth: Int) -> Bool {
        guard source.buffer.storageMode != .private,
              source.count > 0,
              source.offset >= 0,
              source.stride >= elementWidth,
              source.offset <= source.buffer.length - elementWidth else {
            return false
        }
        return source.count - 1 <= (source.buffer.length - elementWidth - source.offset) / source.stride
    }

    private static func isFiniteTransform(_ m: simd_float4x4) -> Bool {
        [m.columns.0, m.columns.1, m.columns.2, m.columns.3].allSatisfy { col in
            col.x.isFinite && col.y.isFinite && col.z.isFinite && col.w.isFinite
        }
    }
}
