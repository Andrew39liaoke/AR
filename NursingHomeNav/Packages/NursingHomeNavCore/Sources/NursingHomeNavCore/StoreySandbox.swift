import Foundation
import simd

/// The scanned building cut up for the hand-held miniature (沙盘): per storey the floor, walls, doors, windows and
/// furniture up to `wallHeight` above its floor, and the stairs between the storeys. Map space, metres.
///
/// Walls are cut level so one can look into the rooms, and what was scanned through glass or an open door, further
/// than `reach` from any floor one can walk on, is left out. Built once per map and cached (`BuildingMapStore`),
/// because cleaning the scan takes about a second and navigation starts without it.
public struct StoreySandbox: Sendable, Equatable {
    /// Bump when the cut below or the visual part of `MeshCleaner` changes.
    static let pipelineVersion = 1
    /// Walls are cut this far above the floor (m).
    public static let wallHeight: Float = 1.25
    /// Surfaces further than this from walkable floor and stairs are dropped (m).
    static let reach: Float = 1.25
    /// Floors are uneven and have thickness: this far below its floor still belongs to a storey (m).
    static let below: Float = 0.4

    public struct Layer: Sendable, Equatable {
        public let layer: MapVisualLayer
        public let mesh: SmoothMeshBuffers
    }

    public struct Storey: Sendable, Equatable {
        public let floorID: Int
        public let layers: [Layer]
    }

    /// Same storeys in the same order as `StackedFloorModel.storeys`.
    public let storeys: [Storey]
    public let stairs: SmoothMeshBuffers

    public var triangleCount: Int {
        stairs.triangleCount + storeys.reduce(0) { $0 + $1.layers.reduce(0) { $0 + $1.mesh.triangleCount } }
    }

    init(storeys: [Storey], stairs: SmoothMeshBuffers) {
        self.storeys = storeys
        self.stairs = stairs
    }

    /// `model` says which storeys there are and where one can walk on them.
    public init(layers: [MapVisualLayer: SmoothMeshBuffers], model: StackedFloorModel, region: NavMeshWalkableRegion,
                connections: [FloorConnection]) {
        var near = model.storeys.map { storey in
            CellSet(polygons: storey.polygonIDs.map { region.polygons[$0].vertices })
        }
        for connection in connections {
            for p in Self.dense(connection.path) {
                // A staircase is seen from both ends.
                for i in near.indices { near[i].insert(p) }
            }
        }
        near = near.map { $0.grown(by: Self.reach) }
        storeys = model.storeys.enumerated().map { i, storey in
            let kept = MapVisualLayer.allCases.compactMap { layer -> Layer? in
                guard layer != .ceiling, layer != .stairs, let mesh = layers[layer] else { return nil }
                let cut = Self.cut(mesh, from: storey.baseY - Self.below, to: storey.baseY + Self.wallHeight, near: near[i])
                return cut.isEmpty ? nil : Layer(layer: layer, mesh: cut)
            }
            return Storey(floorID: storey.floorID, layers: kept)
        }
        let anywhere = near.dropFirst().reduce(near.first ?? CellSet()) { $0.union($1) }
        stairs = layers[.stairs].map { Self.cut($0, from: -.greatestFiniteMagnitude, to: .greatestFiniteMagnitude, near: anywhere) }
            ?? SmoothMeshBuffers()
    }

    // MARK: - Cutting

    /// The part of `mesh` between two heights, cut straight at the top; triangles reaching below `bottom` or away
    /// from `near` (nil: anywhere) are dropped whole.
    static func cut(_ mesh: SmoothMeshBuffers, from bottom: Float, to top: Float, near: CellSet?) -> SmoothMeshBuffers {
        var out = SmoothMeshBuffers()
        var kept: [UInt32: UInt32] = [:]
        var split: [UInt64: UInt32] = [:]
        func vertex(_ i: UInt32) -> UInt32 {
            if let known = kept[i] { return known }
            let new = UInt32(out.vertices.count)
            out.vertices.append(mesh.vertices[Int(i)])
            out.normals.append(Int(i) < mesh.normals.count ? mesh.normals[Int(i)] : SIMD3(0, 1, 0))
            kept[i] = new
            return new
        }
        /// Where the edge crosses the cut; shared by the two triangles of the edge.
        func crossing(_ i: UInt32, _ j: UInt32) -> UInt32 {
            let (a, b) = i < j ? (i, j) : (j, i)
            let key = UInt64(a) << 32 | UInt64(b)
            if let known = split[key] { return known }
            let pa = mesh.vertices[Int(a)], pb = mesh.vertices[Int(b)]
            let f = (top - pa.y) / (pb.y - pa.y)
            let na = Int(a) < mesh.normals.count ? mesh.normals[Int(a)] : SIMD3(0, 1, 0)
            let nb = Int(b) < mesh.normals.count ? mesh.normals[Int(b)] : SIMD3(0, 1, 0)
            let n = na + (nb - na) * f
            let new = UInt32(out.vertices.count)
            var p = pa + (pb - pa) * f
            p.y = top
            out.vertices.append(p)
            out.normals.append(simd_length(n) > 1e-4 ? simd_normalize(n) : na)
            split[key] = new
            return new
        }
        for t in stride(from: 0, to: mesh.triangleIndices.count - 2, by: 3) {
            let corners = [mesh.triangleIndices[t], mesh.triangleIndices[t + 1], mesh.triangleIndices[t + 2]]
            let p = corners.map { mesh.vertices[Int($0)] }
            let low = min(p[0].y, p[1].y, p[2].y)
            guard low >= bottom, low < top, near?.contains((p[0] + p[1] + p[2]) / 3) ?? true else { continue }
            var face: [UInt32] = []
            for k in 0..<3 {
                let next = (k + 1) % 3
                let inside = p[k].y <= top, nextInside = p[next].y <= top
                if inside { face.append(vertex(corners[k])) }
                if inside != nextInside { face.append(crossing(corners[k], corners[next])) }
            }
            guard face.count >= 3 else { continue }
            for k in 1..<(face.count - 1) { out.triangleIndices += [face[0], face[k], face[k + 1]] }
        }
        return out
    }

    private static func dense(_ path: [SIMD3<Float>]) -> [SIMD3<Float>] {
        zip(path, path.dropFirst()).flatMap { a, b in
            let n = max(1, Int((simd_distance(a, b) / CellSet.cell).rounded(.up)))
            return (0...n).map { a + (b - a) * (Float($0) / Float(n)) }
        }
    }

    /// Squares of the map seen from above.
    struct CellSet: Sendable {
        static let cell: Float = 0.25
        private(set) var cells: Set<SIMD2<Int32>> = []

        init() {}

        init(polygons: [[SIMD3<Float>]]) {
            for polygon in polygons where polygon.count >= 3 {
                let points = polygon.map { SIMD2($0.x, $0.z) }
                let lo = Self.index(points.reduce(points[0]) { simd_min($0, $1) })
                let hi = Self.index(points.reduce(points[0]) { simd_max($0, $1) })
                for x in lo.x...hi.x {
                    for z in lo.y...hi.y where Self.contains(points, SIMD2(Float(x), Float(z)) * Self.cell) { cells.insert(SIMD2(x, z)) }
                }
                for p in polygon { insert(p) }   // narrow ones may miss every cell centre
            }
        }

        mutating func insert(_ p: SIMD3<Float>) { cells.insert(Self.index(SIMD2(p.x, p.z))) }

        func contains(_ p: SIMD3<Float>) -> Bool { cells.contains(Self.index(SIMD2(p.x, p.z))) }

        func union(_ other: CellSet) -> CellSet {
            var out = self
            out.cells.formUnion(other.cells)
            return out
        }

        func grown(by distance: Float) -> CellSet {
            let r = Int32((distance / Self.cell).rounded())
            var disc: [SIMD2<Int32>] = []
            for x in -r...r { for z in -r...r where x * x + z * z <= r * r { disc.append(SIMD2(x, z)) } }
            var out = CellSet()
            out.cells.reserveCapacity(cells.count * 2)
            for c in cells { for d in disc { out.cells.insert(c &+ d) } }
            return out
        }

        private static func index(_ p: SIMD2<Float>) -> SIMD2<Int32> {
            SIMD2(Int32((p.x / cell).rounded()), Int32((p.y / cell).rounded()))
        }

        private static func contains(_ polygon: [SIMD2<Float>], _ p: SIMD2<Float>) -> Bool {
            var inside = false
            var j = polygon.count - 1
            for i in polygon.indices {
                let a = polygon[i], b = polygon[j]
                if (a.y > p.y) != (b.y > p.y), p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x { inside.toggle() }
                j = i
            }
            return inside
        }
    }
}

// MARK: - In the miniature

extension StackedFloorModel {
    /// A sandbox mesh of one storey on that storey's slab: the slab at y = 0, heights to scale.
    public func sandboxMesh(_ mesh: SmoothMeshBuffers, storey index: Int) -> SmoothMeshBuffers {
        let baseY = storeys[index].baseY
        var out = mesh
        out.vertices = mesh.vertices.map { SIMD3(($0.x - center.x) * scale, ($0.y - baseY) * scale, ($0.z - center.y) * scale) }
        return out
    }

    /// The stairs drawn out between the slabs, like routes (`modelPoint`).
    public func sandboxStairs(_ mesh: SmoothMeshBuffers) -> SmoothMeshBuffers {
        var out = mesh
        out.vertices = mesh.vertices.map(modelPoint)
        let stretch = storeys.count > 1
            ? (storeys[storeys.count - 1].modelY - storeys[0].modelY) / max(1e-3, (storeys[storeys.count - 1].baseY - storeys[0].baseY) * scale)
            : 1
        out.normals = mesh.normals.map { n in
            let turned = SIMD3(n.x, n.y / max(stretch, 1e-3), n.z)
            return simd_length(turned) > 1e-5 ? simd_normalize(turned) : n
        }
        return out
    }
}

// MARK: - File

extension StoreySandbox {
    private static let magic: UInt32 = 0x4E48_5342   // "NHSB"

    func encoded(sourceKey: String) -> Data {
        var data = Data()
        func put(_ v: Int) { withUnsafeBytes(of: UInt32(v).littleEndian) { data.append(contentsOf: $0) } }
        func put(_ s: String) {
            put(s.utf8.count)
            data.append(contentsOf: s.utf8)
        }
        func put(_ points: [SIMD3<Float>]) {
            points.flatMap { [$0.x, $0.y, $0.z] }.withUnsafeBytes { data.append(contentsOf: $0) }
        }
        func put(_ mesh: SmoothMeshBuffers) {
            put(mesh.vertices.count)
            put(mesh.triangleIndices.count)
            put(mesh.vertices)
            put(mesh.normals)
            mesh.triangleIndices.withUnsafeBytes { data.append(contentsOf: $0) }
        }
        put(Int(Self.magic))
        put(sourceKey)
        put(storeys.count)
        for storey in storeys {
            put(storey.floorID)
            put(storey.layers.count)
            for layer in storey.layers {
                put(layer.layer.rawValue)
                put(layer.mesh)
            }
        }
        put(stairs)
        return data
    }

    /// `nil` when the file is of another map version or damaged.
    init?(data: Data, sourceKey: String) {
        var at = 0
        func int() -> Int? {
            guard at + 4 <= data.count else { return nil }
            defer { at += 4 }
            return Int(UInt32(littleEndian: data.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: at, as: UInt32.self) }))
        }
        func string() -> String? {
            guard let n = int(), at + n <= data.count else { return nil }
            defer { at += n }
            return data.withUnsafeBytes { String(decoding: $0[at..<(at + n)], as: UTF8.self) }
        }
        func points(_ n: Int) -> [SIMD3<Float>]? {
            guard at + n * 12 <= data.count else { return nil }
            defer { at += n * 12 }
            return data.withUnsafeBytes { raw in
                (0..<n).map { i in
                    let o = at + i * 12
                    return SIMD3(raw.loadUnaligned(fromByteOffset: o, as: Float.self), raw.loadUnaligned(fromByteOffset: o + 4, as: Float.self),
                                 raw.loadUnaligned(fromByteOffset: o + 8, as: Float.self))
                }
            }
        }
        func mesh() -> SmoothMeshBuffers? {
            guard let nv = int(), let ni = int(), let vertices = points(nv), let normals = points(nv), at + ni * 4 <= data.count else { return nil }
            defer { at += ni * 4 }
            let indices = data.withUnsafeBytes { raw in (0..<ni).map { raw.loadUnaligned(fromByteOffset: at + $0 * 4, as: UInt32.self) } }
            guard ni % 3 == 0, indices.allSatisfy({ $0 < nv }) else { return nil }
            return SmoothMeshBuffers(vertices: vertices, normals: normals, triangleIndices: indices)
        }
        guard int() == Int(Self.magic), string() == sourceKey, let count = int(), count <= 1000 else { return nil }
        var storeys: [Storey] = []
        for _ in 0..<count {
            guard let floorID = int(), let n = int(), n <= MapVisualLayer.allCases.count else { return nil }
            var layers: [Layer] = []
            for _ in 0..<n {
                guard let name = string(), let layer = MapVisualLayer(rawValue: name), let mesh = mesh() else { return nil }
                layers.append(Layer(layer: layer, mesh: mesh))
            }
            storeys.append(Storey(floorID: floorID, layers: layers))
        }
        guard let stairs = mesh(), at == data.count else { return nil }
        self.init(storeys: storeys, stairs: stairs)
    }
}

extension BuildingMapStore {
    /// Changes with the scanned geometry, like the NavMesh it is cut around; not with POIs or the name.
    private func sandboxKey(mapID: UUID, manifest: BuildingMapManifest) -> String {
        "s\(StoreySandbox.pipelineVersion)-" + navMeshSourceKey(mapID: mapID, manifest: manifest)
    }

    private func sandboxURL(_ mapID: UUID) -> URL { mapDirectory(for: mapID).appendingPathComponent("sandbox-cache.bin") }

    public func loadSandbox(mapID: UUID, manifest: BuildingMapManifest) -> StoreySandbox? {
        guard let data = try? Data(contentsOf: sandboxURL(mapID)) else { return nil }
        return StoreySandbox(data: data, sourceKey: sandboxKey(mapID: mapID, manifest: manifest))
    }

    public func saveSandbox(_ sandbox: StoreySandbox, mapID: UUID, manifest: BuildingMapManifest) {
        try? sandbox.encoded(sourceKey: sandboxKey(mapID: mapID, manifest: manifest)).write(to: sandboxURL(mapID), options: .atomic)
    }
}
