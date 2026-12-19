import Foundation
import simd

/// Atomic multi-map directory bundle persistence (`manifest.json` + `planes.json` + compact `geometry.bin`).
public struct BuildingMapStore: Sendable {
    public enum StoreError: LocalizedError {
        case mapNotFound(UUID)
        case corruptedGeometry(String)

        public var errorDescription: String? {
            switch self {
            case .mapNotFound(let id):
                return "未找到地图数据（\(id.uuidString.prefix(8))）。"
            case .corruptedGeometry(let detail):
                return "地图几何文件损坏：\(detail)"
            }
        }
    }

    public let rootDirectory: URL

    public init(baseDirectory: URL? = nil) {
        let base = baseDirectory ?? FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        self.rootDirectory = base.appendingPathComponent("SavedMaps", isDirectory: true)
    }

    public func mapDirectory(for mapID: UUID) -> URL {
        rootDirectory.appendingPathComponent(mapID.uuidString, isDirectory: true)
    }

    @discardableResult
    public func save(
        manifest: BuildingMapManifest,
        chunks: [CapturedMeshChunk],
        planes: [CapturedFloorPlane]
    ) throws -> BuildingMapManifest {
        let dir = mapDirectory(for: manifest.mapID)
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)

        var binaryData = Data()
        var chunkTable: [MeshChunkRecord] = []
        chunkTable.reserveCapacity(chunks.count)

        for chunk in chunks {
            let vertexOffset = binaryData.count
            for v in chunk.vertices {
                appendFloat32(v.x, to: &binaryData)
                appendFloat32(v.y, to: &binaryData)
                appendFloat32(v.z, to: &binaryData)
            }

            let indexOffset = binaryData.count
            for idx in chunk.triangleIndices {
                var little = idx.littleEndian
                withUnsafeBytes(of: &little) { binaryData.append(contentsOf: $0) }
            }

            let classOffset = binaryData.count
            let faceCount = chunk.faceCount
            if chunk.faceClassifications.count >= faceCount {
                binaryData.append(contentsOf: chunk.faceClassifications.prefix(faceCount))
            } else {
                binaryData.append(contentsOf: chunk.faceClassifications)
                binaryData.append(contentsOf: repeatElement(UInt8(0), count: faceCount - chunk.faceClassifications.count))
            }

            chunkTable.append(
                MeshChunkRecord(
                    chunkID: chunk.id,
                    vertexByteOffset: vertexOffset,
                    vertexCount: chunk.vertices.count,
                    indexByteOffset: indexOffset,
                    indexCount: chunk.triangleIndices.count,
                    classificationByteOffset: classOffset,
                    faceCount: faceCount,
                    approximateFloorArea: chunk.approximateFloorArea
                )
            )
        }

        var updatedManifest = manifest
        updatedManifest.updatedAt = Date()
        updatedManifest.chunkTable = chunkTable

        let geometryURL = dir.appendingPathComponent("geometry.bin")
        let planesURL = dir.appendingPathComponent("planes.json")
        let manifestURL = dir.appendingPathComponent("manifest.json")

        try binaryData.write(to: geometryURL, options: .atomic)

        let encoder = Self.makeEncoder()
        try encoder.encode(planes).write(to: planesURL, options: .atomic)
        try encoder.encode(updatedManifest).write(to: manifestURL, options: .atomic)

        return updatedManifest
    }

    public func listSavedMaps() -> [SavedMapListItem] {
        guard let urls = try? FileManager.default.contentsOfDirectory(
            at: rootDirectory,
            includingPropertiesForKeys: [.isDirectoryKey],
            options: [.skipsHiddenFiles]
        ) else {
            return []
        }

        let decoder = Self.makeDecoder()
        var items: [SavedMapListItem] = []

        for dir in urls {
            let manifestURL = dir.appendingPathComponent("manifest.json")
            guard let data = try? Data(contentsOf: manifestURL),
                  let manifest = try? decoder.decode(BuildingMapManifest.self, from: data) else {
                continue
            }
            items.append(SavedMapListItem(manifest: manifest))
        }

        return items.sorted { $0.updatedAt > $1.updatedAt }
    }

    public func load(mapID: UUID) throws -> LoadedBuildingMap {
        try Self.load(directory: mapDirectory(for: mapID), mapID: mapID)
    }

    /// Loads a map bundle (`manifest.json` + `geometry.bin` + `planes.json`) from any directory,
    /// e.g. a `SavedMaps/<UUID>` folder copied off the device for offline benchmarking.
    public static func load(directory: URL) throws -> LoadedBuildingMap {
        try load(directory: directory, mapID: UUID(uuidString: directory.lastPathComponent) ?? UUID())
    }

    private static func load(directory dir: URL, mapID: UUID) throws -> LoadedBuildingMap {
        let manifestURL = dir.appendingPathComponent("manifest.json")
        let geometryURL = dir.appendingPathComponent("geometry.bin")
        let planesURL = dir.appendingPathComponent("planes.json")

        guard FileManager.default.fileExists(atPath: manifestURL.path) else {
            throw StoreError.mapNotFound(mapID)
        }

        let decoder = makeDecoder()
        let manifest = try decodeManifest(Data(contentsOf: manifestURL))
        let planes = (try? decoder.decode([CapturedFloorPlane].self, from: Data(contentsOf: planesURL))) ?? []
        let binaryData = try Data(contentsOf: geometryURL)

        var chunks: [CapturedMeshChunk] = []
        chunks.reserveCapacity(manifest.chunkTable.count)

        try binaryData.withUnsafeBytes { rawBuf in
            let totalBytes = rawBuf.count
            for record in manifest.chunkTable {
                let vertexBytes = record.vertexCount * 12
                let indexBytes = record.indexCount * 4
                let classBytes = record.faceCount

                guard record.vertexByteOffset >= 0, record.vertexByteOffset + vertexBytes <= totalBytes,
                      record.indexByteOffset >= 0, record.indexByteOffset + indexBytes <= totalBytes,
                      record.classificationByteOffset >= 0, record.classificationByteOffset + classBytes <= totalBytes else {
                    throw StoreError.corruptedGeometry("chunk \(record.chunkID) out of bounds")
                }

                var vertices: [SIMD3<Float>] = []
                vertices.reserveCapacity(record.vertexCount)
                for i in 0..<record.vertexCount {
                    let off = record.vertexByteOffset + i * 12
                    let x = readFloat32(rawBuf, at: off)
                    let y = readFloat32(rawBuf, at: off + 4)
                    let z = readFloat32(rawBuf, at: off + 8)
                    vertices.append(SIMD3(x, y, z))
                }

                var indices: [UInt32] = []
                indices.reserveCapacity(record.indexCount)
                for i in 0..<record.indexCount {
                    let off = record.indexByteOffset + i * 4
                    let v = rawBuf.loadUnaligned(fromByteOffset: off, as: UInt32.self)
                    indices.append(UInt32(littleEndian: v))
                }

                var classes: [UInt8] = []
                classes.reserveCapacity(record.faceCount)
                for i in 0..<record.faceCount {
                    classes.append(rawBuf[record.classificationByteOffset + i])
                }

                chunks.append(
                    CapturedMeshChunk(
                        id: record.chunkID,
                        vertices: vertices,
                        triangleIndices: indices,
                        faceClassifications: classes,
                        approximateFloorArea: record.approximateFloorArea
                    )
                )
            }
        }

        return LoadedBuildingMap(manifest: manifest, chunks: chunks, planes: planes)
    }

    /// Manifest only (POIs, anchors, trajectory) — no geometry decode. Used by navigation together with
    /// the NavMesh cache, so starting navigation does not re-clean and re-bake the whole map.
    /// Just the captured floor / stairs planes (`planes.json`, small) — e.g. tread heights for stairs guidance
    /// without loading the mesh. Empty when missing.
    public func loadPlanes(mapID: UUID) -> [CapturedFloorPlane] {
        let url = mapDirectory(for: mapID).appendingPathComponent("planes.json")
        return (try? Self.makeDecoder().decode([CapturedFloorPlane].self, from: Data(contentsOf: url))) ?? []
    }

    public func loadManifest(mapID: UUID) throws -> BuildingMapManifest {
        let manifestURL = mapDirectory(for: mapID).appendingPathComponent("manifest.json")
        guard FileManager.default.fileExists(atPath: manifestURL.path) else {
            throw StoreError.mapNotFound(mapID)
        }
        return try Self.decodeManifest(Data(contentsOf: manifestURL))
    }

    /// Decodes `manifest.json`; maps saved before floor analysis (schema < 5) get it on the fly, so their
    /// trajectory / anchors / POIs carry real floor IDs too. It is written back on the next manifest update.
    public static func decodeManifest(_ data: Data) throws -> BuildingMapManifest {
        let manifest = try makeDecoder().decode(BuildingMapManifest.self, from: data)
        return manifest.floorConnections == nil ? FloorTopology.annotate(manifest) : manifest
    }

    /// Identifies the geometry a NavMesh was baked from: changes when the map is (re)scanned or the
    /// cleaning / baking pipeline version changes, but not when only POIs or the name are edited.
    public func navMeshSourceKey(mapID: UUID, manifest: BuildingMapManifest) -> String {
        let geometryURL = mapDirectory(for: mapID).appendingPathComponent("geometry.bin")
        let attributes = try? FileManager.default.attributesOfItem(atPath: geometryURL.path)
        let size = (attributes?[.size] as? NSNumber)?.int64Value ?? -1
        let modified = (attributes?[.modificationDate] as? Date)?.timeIntervalSince1970 ?? 0
        return "v\(NavMeshCache.pipelineVersion)-\(size)-\(Int(modified))-\(manifest.chunkTable.count)-\(manifest.walkedTrajectory.count)"
    }

    public func saveNavMeshCache(_ cache: NavMeshCache, mapID: UUID) {
        let url = mapDirectory(for: mapID).appendingPathComponent("navmesh-cache.json")
        if let data = try? JSONEncoder().encode(cache) {
            try? data.write(to: url, options: .atomic)
        }
    }

    /// Cached NavMesh when it was baked from the current geometry, else `nil`.
    public func loadNavMeshCache(mapID: UUID, sourceKey: String) -> NavMeshCache? {
        let url = mapDirectory(for: mapID).appendingPathComponent("navmesh-cache.json")
        guard let data = try? Data(contentsOf: url),
              let cache = try? JSONDecoder().decode(NavMeshCache.self, from: data),
              cache.sourceKey == sourceKey else { return nil }
        return cache
    }

    /// Updates only `manifest.json` (POIs / display name) without rewriting `geometry.bin`.
    @discardableResult
    public func updateManifest(mapID: UUID, mutate: (inout BuildingMapManifest) -> Void) throws -> BuildingMapManifest {
        let manifestURL = mapDirectory(for: mapID).appendingPathComponent("manifest.json")
        guard FileManager.default.fileExists(atPath: manifestURL.path) else {
            throw StoreError.mapNotFound(mapID)
        }
        var manifest = try Self.decodeManifest(Data(contentsOf: manifestURL))
        mutate(&manifest)
        manifest.updatedAt = Date()
        try Self.makeEncoder().encode(manifest).write(to: manifestURL, options: .atomic)
        return manifest
    }

    public func delete(mapID: UUID) throws {
        let dir = mapDirectory(for: mapID)
        if FileManager.default.fileExists(atPath: dir.path) {
            try FileManager.default.removeItem(at: dir)
        }
    }

    private func appendFloat32(_ value: Float, to data: inout Data) {
        var bits = value.bitPattern.littleEndian
        withUnsafeBytes(of: &bits) { data.append(contentsOf: $0) }
    }

    private static func readFloat32(_ buf: UnsafeRawBufferPointer, at offset: Int) -> Float {
        let bits = UInt32(littleEndian: buf.loadUnaligned(fromByteOffset: offset, as: UInt32.self))
        return Float(bitPattern: bits)
    }

    private static func makeEncoder() -> JSONEncoder {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        encoder.dateEncodingStrategy = .iso8601
        return encoder
    }

    private static func makeDecoder() -> JSONDecoder {
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601
        return decoder
    }
}


/// Baked NavMesh polygons saved next to a map, so navigation can start without cleaning and baking.
public struct NavMeshCache: Codable, Sendable {
    /// Bump when MeshCleaner / bake settings change in a way that alters the NavMesh.
    /// 2: hole fills take their height from their own storey.
    public static let pipelineVersion = 2

    public let sourceKey: String
    public let vertices: [Float]
    public let polygons: [[Int]]
    public let floorElevations: [Float]

    public init(sourceKey: String, vertices: [SIMD3<Float>], polygons: [[Int]], floorElevations: [Float]) {
        self.sourceKey = sourceKey
        self.vertices = vertices.flatMap { [$0.x, $0.y, $0.z] }
        self.polygons = polygons
        self.floorElevations = floorElevations
    }

    public var vertexPositions: [SIMD3<Float>] {
        stride(from: 0, to: vertices.count - 2, by: 3).map { SIMD3(vertices[$0], vertices[$0 + 1], vertices[$0 + 2]) }
    }
}
