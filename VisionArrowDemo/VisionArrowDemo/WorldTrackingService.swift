import ARKit
import Foundation
import Metal
import QuartzCore
import simd

/// ARKit adapter. Each start owns fresh providers; stop never deletes persisted anchors.
@MainActor
final class WorldTrackingService: TrackingSource {
    private var session: ARKitSession?
    private var provider: WorldTrackingProvider?
    private var planeProvider: PlaneDetectionProvider?
    private var meshProvider: SceneReconstructionProvider?
    private var tasks: [Task<Void, Never>] = []
    private var meshSyncTask: Task<Void, Never>?
    private var prepared: [UUID: WorldAnchor] = [:]
    private var generation = 0
    var onInput: ((TrackingInput) -> Void)?
    var isRunning: Bool { provider?.state == .running }

    func start() async throws {
        try await start(includeMesh: SceneReconstructionProvider.isSupported)
    }

    private func start(includeMesh: Bool, meshUnavailable: String = "场景网格不受支持") async throws {
        stop()
        guard WorldTrackingProvider.isSupported else { throw TrackingError.unsupported }
        generation += 1
        let token = generation
        let session = ARKitSession()
        let world = WorldTrackingProvider()
        let planes = PlaneDetectionProvider.isSupported ? PlaneDetectionProvider(alignments: [.horizontal]) : nil
        let mesh = includeMesh ? SceneReconstructionProvider(modes: [.classification]) : nil
        self.session = session
        provider = world
        planeProvider = planes
        meshProvider = mesh
        // Subscribe before run, so early restored anchors and authorization events are retained.
        tasks.append(Task { [weak self] in
            for await update in world.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                let event: ObservationEvent
                switch update.event { case .added: event = .added; case .updated: event = .updated; case .removed: event = .removed }
                self.onInput?(.waypoint(WaypointObservation(id: update.anchor.id, event: event,
                    pose: event == .removed ? nil : update.anchor.originFromAnchorTransform,
                    isTracked: update.anchor.isTracked, sourceTimestamp: update.timestamp)))
            }
        })
        if let planes {
            tasks.append(Task { [weak self] in
                for await update in planes.anchorUpdates {
                    guard let self, !Task.isCancelled, token == self.generation else { return }
                    let anchor = update.anchor
                    let isFloor: Bool
                    let isStairs: Bool
                    let classification: String
                    if #available(visionOS 26.0, *) {
                        isFloor = anchor.surfaceClassification == .floor
                        isStairs = anchor.surfaceClassification == .stairs
                        classification = String(describing: anchor.surfaceClassification)
                    } else {
                        isFloor = anchor.classification == .floor
                        isStairs = false
                        classification = String(describing: anchor.classification)
                    }
                    let event: ObservationEvent
                    switch update.event { case .added: event = .added; case .updated: event = .updated; case .removed: event = .removed }
                    var rawExtent: FloorSurface?
                    if event != .removed {
                        let extent = anchor.geometry.extent
                        rawExtent = FloorSurface(id: anchor.id,
                            transform: anchor.originFromAnchorTransform * extent.anchorFromExtentTransform,
                            width: extent.width, depth: extent.height, sourceTimestamp: update.timestamp, isStairs: isStairs)
                    }
                    let observation = PlaneObservation(id: anchor.id, event: event, timestamp: update.timestamp,
                        alignment: String(describing: anchor.alignment), classification: classification, extent: rawExtent)
                    self.onInput?(.floor(observation, accepted: anchor.alignment == .horizontal && (isFloor || isStairs) ? rawExtent : nil))
                }
            })
        } else { onInput?(.provider(world: false, running: false, description: "地面检测不受支持")) }
        if let mesh {
            subscribe(to: mesh, generation: token)
        } else {
            onInput?(.meshProvider(running: false, description: meshUnavailable))
        }
        tasks.append(Task { [weak self] in
            for await event in session.events {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                switch event {
                case .authorizationChanged(let type, let status):
                    if type == .worldSensing, status != .notDetermined {
                        self.onInput?(.authorization(allowed: status == .allowed, description: String(describing: status)))
                    }
                case .dataProviderStateChanged(let providers, let state, let error):
                    for changed in providers {
                        let description = "\(state)\(error.map { ": \($0.localizedDescription)" } ?? "")"
                        if changed is SceneReconstructionProvider {
                            self.onInput?(.meshProvider(running: state == .running, description: description))
                        } else {
                            self.onInput?(.provider(world: changed is WorldTrackingProvider, running: state == .running,
                                                    description: description))
                        }
                    }
                @unknown default: break
                }
            }
        })
        var providers: [any DataProvider] = [world]
        if let planes { providers.append(planes) }
        if let mesh { providers.append(mesh) }
        do { try await session.run(providers) }
        catch {
            guard generation == token, !Task.isCancelled else { throw CancellationError() }
            if mesh != nil {
                try await start(includeMesh: false, meshUnavailable: "场景网格启动失败")
                return
            }
            stop()
            throw error
        }
        guard token == generation else { throw CancellationError() }
    }

    private func subscribe(to mesh: SceneReconstructionProvider, generation token: Int) {
        tasks.append(Task { [weak self] in
            var lastUpdate: [UUID: TimeInterval] = [:]
            for await update in mesh.anchorUpdates {
                guard let self, !Task.isCancelled, token == self.generation else { return }
                let anchor = update.anchor
                if update.event == .removed {
                    lastUpdate.removeValue(forKey: anchor.id)
                    self.onInput?(.mesh(anchor.id, nil))
                    continue
                }
                if let previous = lastUpdate[anchor.id], update.timestamp - previous < 0.25 { continue }
                lastUpdate[anchor.id] = update.timestamp
                let chunk = await Task.detached(priority: .utility) { MeshGeometryReader.read(anchor) }.value
                guard !Task.isCancelled, token == self.generation else { return }
                guard mesh.state == .running else { continue }
                if let chunk, !chunk.triangles.isEmpty, let device = self.devicePosition(),
                   chunk.horizontalDistanceToBounds(from: device) > 25 {
                    continue
                }
                self.onInput?(.mesh(anchor.id, chunk))
            }
        })
    }

    func syncMeshSnapshots() {
        guard #available(visionOS 2.0, *), let mesh = meshProvider, mesh.state == .running else { return }
        let token = generation
        let anchors = mesh.allAnchors
        guard !anchors.isEmpty else { return }
        let device = devicePosition()
        meshSyncTask?.cancel()
        meshSyncTask = Task { [weak self] in
            let chunks = await Task.detached(priority: .utility) {
                anchors.compactMap { anchor -> (UUID, MeshPatchChunk)? in
                    guard let chunk = MeshGeometryReader.read(anchor), !chunk.triangles.isEmpty else { return nil }
                    if let device, chunk.horizontalDistanceToBounds(from: device) > 25 { return nil }
                    return (anchor.id, chunk)
                }
            }.value
            guard let self, !Task.isCancelled, token == self.generation, mesh.state == .running else { return }
            for (id, chunk) in chunks {
                self.onInput?(.mesh(id, chunk))
            }
        }
    }

    func sample() -> DeviceTrackingSample {
        let time = CACurrentMediaTime()
        guard let provider, provider.state == .running else { return .init(pose: nil, queryTime: time, reason: "providerNotRunning") }
        guard let device = provider.queryDeviceAnchor(atTimestamp: time) else { return .init(pose: nil, queryTime: time, reason: "deviceAnchorNil") }
        guard device.isTracked else { return .init(pose: nil, queryTime: time, reason: "deviceUntracked") }
        return .init(pose: device.originFromAnchorTransform, queryTime: time, reason: "tracked")
    }
    func devicePose() -> simd_float4x4? { sample().pose }
    func devicePosition() -> SIMD3<Float>? { sample().pose?.translation }
    func prepareAnchor(at pose: simd_float4x4) -> UUID {
        let anchor = WorldAnchor(originFromAnchorTransform: pose)
        prepared[anchor.id] = anchor
        return anchor.id
    }
    func addAnchor(id: UUID) async throws {
        guard let provider, let anchor = prepared.removeValue(forKey: id), isRunning else { throw TrackingError.notRunning }
        try await provider.addAnchor(anchor)
    }
    func removeAnchor(id: UUID) async throws {
        prepared.removeValue(forKey: id)
        guard let provider, isRunning else { throw TrackingError.notRunning }
        try await provider.removeAnchor(forID: id)
    }
    func stop() {
        generation += 1
        tasks.forEach { $0.cancel() }
        tasks.removeAll()
        meshSyncTask?.cancel()
        meshSyncTask = nil
        session?.stop()
        session = nil
        provider = nil
        planeProvider = nil
        meshProvider = nil
        prepared.removeAll()
    }
}

private enum MeshGeometryReader {
    static func read(_ anchor: MeshAnchor) -> MeshPatchChunk? {
        let geometry = anchor.geometry
        let transform = anchor.originFromAnchorTransform
        let vertices = geometry.vertices
        let faces = geometry.faces
        guard transform.isFinite, vertices.format == .float3, valid(vertices, width: 12),
              faces.primitive == .triangle, faces.buffer.storageMode != .private,
              [2, 4].contains(faces.bytesPerIndex),
              faces.count <= faces.buffer.length / (3 * faces.bytesPerIndex) else { return nil }
        let positions = (0..<vertices.count).map { index -> SIMD3<Float> in
            let position = vector(vertices, at: index)
            let world = transform * SIMD4(position, 1)
            return SIMD3(world.x, world.y, world.z)
        }
        let normals = geometry.normals
        let hasNormals = normals.format == .float3 && normals.count == vertices.count && valid(normals, width: 12)
        let classifications = geometry.classifications.flatMap {
            valid($0, width: 1) && $0.count == faces.count ? $0 : nil
        }
        let indices = faces.buffer.contents()
        let bytes = faces.bytesPerIndex
        func vertexIndex(_ index: Int) -> Int {
            let offset = index * bytes
            return bytes == 2 ? Int(indices.loadUnaligned(fromByteOffset: offset, as: UInt16.self))
                : Int(indices.loadUnaligned(fromByteOffset: offset, as: UInt32.self))
        }
        var triangles: [WalkableTriangle] = []
        for index in 0..<faces.count {
            if let classifications {
                let raw = classifications.buffer.contents().loadUnaligned(
                    fromByteOffset: classifications.offset + index * classifications.stride, as: UInt8.self)
                // Exclude non-walkable overhead/opening/fixture classes (.ceiling=3, .window=6, .door=7, .tv=12, .plant=13).
                guard raw != 3 && raw != 6 && raw != 7 && raw != 12 && raw != 13 else { continue }
            }
            let a = vertexIndex(index * 3), b = vertexIndex(index * 3 + 1), c = vertexIndex(index * 3 + 2)
            guard positions.indices.contains(a), positions.indices.contains(b), positions.indices.contains(c) else { continue }
            var outward: SIMD3<Float>?
            if hasNormals {
                let normal = vector(normals, at: a) + vector(normals, at: b) + vector(normals, at: c)
                let world = transform * SIMD4(normal, 0)
                outward = SIMD3(world.x, world.y, world.z)
            }
            if let triangle = WalkableTriangle(positions[a], positions[b], positions[c], outwardNormal: outward) {
                triangles.append(triangle)
            }
        }
        return MeshPatchChunk(id: anchor.id, center: transform.translation, triangles: triangles)
    }

    private static func valid(_ source: GeometrySource, width: Int) -> Bool {
        guard source.buffer.storageMode != .private, source.count > 0, source.offset >= 0, source.stride >= width,
              source.offset <= source.buffer.length - width else { return false }
        return source.count - 1 <= (source.buffer.length - width - source.offset) / source.stride
    }

    private static func vector(_ source: GeometrySource, at index: Int) -> SIMD3<Float> {
        let buffer = source.buffer.contents().advanced(by: source.offset + index * source.stride)
        return SIMD3(buffer.loadUnaligned(as: Float.self), buffer.loadUnaligned(fromByteOffset: 4, as: Float.self),
                     buffer.loadUnaligned(fromByteOffset: 8, as: Float.self))
    }
}

enum TrackingError: LocalizedError {
    case unsupported, notRunning
    var errorDescription: String? {
        switch self {
        case .unsupported: return "当前设备不支持世界追踪；请在 Vision Pro 真机运行。"
        case .notRunning: return "世界追踪尚未运行。"
        }
    }
}
