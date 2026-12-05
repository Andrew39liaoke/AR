import Foundation
import simd

/// Removes stale geometry from a resumed map: wherever the fresh (resume) session re-observed a
/// surface, the inherited faces describing that same surface are dropped so the saved bundle does not
/// keep two overlapping copies of it.
///
/// Matching is per face, not per chunk: an inherited face is dropped only if fresh geometry with a similar
/// orientation covers the same spot. The tolerance is anisotropic: generous along the surface normal
/// (two registrations of one wall/floor sit a few cm apart) but only one fine voxel tangentially, so the
/// rim of the re-scanned area does not cut a slit into the saved mesh. Places the fresh session saw only
/// partially keep the inherited faces, so the union still fills holes the fresh session left open.
public struct ResumeScanDeduplicator: Sendable {
    public struct Result: Sendable {
        /// Inherited chunks with covered faces removed (empty chunks dropped), followed by all fresh chunks.
        public let chunks: [CapturedMeshChunk]
        public let removedInheritedFaces: Int
        public let removedInheritedChunks: Int
        public let keptInheritedFaces: Int
        public let freshFaces: Int
    }

    /// Voxel edge used to rasterise fresh faces (also the tangential match tolerance).
    public var voxelSize: Float
    /// Fresh cells are dilated this many voxels along their normal axis only
    /// (0.05 m × 3 ≈ 0.15–0.20 m), enough for residual relocalisation offsets between sessions.
    public var normalDilationVoxels: Int32
    /// A fresh face counts for every axis direction whose normal component is at least this large.
    public var secondaryAxisMinComponent: Float

    public init(voxelSize: Float = 0.05, normalDilationVoxels: Int32 = 3, secondaryAxisMinComponent: Float = 0.5) {
        self.voxelSize = voxelSize
        self.normalDilationVoxels = normalDilationVoxels
        self.secondaryAxisMinComponent = secondaryAxisMinComponent
    }

    private struct VoxelKey: Hashable {
        let x: Int32
        let y: Int32
        let z: Int32
        let axis: UInt8
    }

    public func deduplicate(inherited: [CapturedMeshChunk], fresh: [CapturedMeshChunk]) -> Result {
        let freshFaces = fresh.reduce(0) { $0 + $1.faceCount }
        guard !inherited.isEmpty, freshFaces > 0 else {
            return Result(
                chunks: inherited + fresh,
                removedInheritedFaces: 0,
                removedInheritedChunks: 0,
                keptInheritedFaces: inherited.reduce(0) { $0 + $1.faceCount },
                freshFaces: freshFaces
            )
        }

        // 1. Unique (voxel, normal-axis) cells covered by fresh faces (rasterised, not just centroids,
        //    so large fresh triangles cover their whole interior).
        var freshCells = Set<VoxelKey>()
        freshCells.reserveCapacity(freshFaces * 2)
        for chunk in fresh {
            forEachFace(of: chunk) { face, _, normal in
                let faceAxes = axes(of: normal, minComponent: secondaryAxisMinComponent)
                guard !faceAxes.isEmpty else { return }
                let (a, b, c) = corners(of: chunk, face: face)
                let longest = max(simd_distance(a, b), max(simd_distance(b, c), simd_distance(c, a)))
                let steps = max(1, Int((longest / (voxelSize * 0.7)).rounded(.up)))
                let inv = 1 / Float(steps)
                for i in 0...steps {
                    for j in 0...(steps - i) {
                        let u = Float(i) * inv, v = Float(j) * inv
                        let (vx, vy, vz) = voxel(of: a + (b - a) * u + (c - a) * v)
                        for axis in faceAxes {
                            freshCells.insert(VoxelKey(x: vx, y: vy, z: vz, axis: axis))
                        }
                    }
                }
            }
        }

        // 2. Dilate along each cell's normal axis only.
        let r = normalDilationVoxels
        var covered = Set<VoxelKey>()
        covered.reserveCapacity(freshCells.count * Int(2 * r + 1))
        for cell in freshCells {
            for d in -r...r {
                switch cell.axis {
                case 0, 1: covered.insert(VoxelKey(x: cell.x + d, y: cell.y, z: cell.z, axis: cell.axis))
                case 2, 3: covered.insert(VoxelKey(x: cell.x, y: cell.y + d, z: cell.z, axis: cell.axis))
                default: covered.insert(VoxelKey(x: cell.x, y: cell.y, z: cell.z + d, axis: cell.axis))
                }
            }
        }

        // 3. Drop inherited faces whose dominant-axis cell is covered.
        var output: [CapturedMeshChunk] = []
        output.reserveCapacity(inherited.count + fresh.count)
        var removedFaces = 0
        var removedChunks = 0
        var keptFaces = 0

        for chunk in inherited {
            var keep = [Bool](repeating: true, count: chunk.faceCount)
            var dropped = 0
            forEachFace(of: chunk) { face, centroid, normal in
                guard let axis = dominantAxis(of: normal) else { return }
                let (vx, vy, vz) = voxel(of: centroid)
                if covered.contains(VoxelKey(x: vx, y: vy, z: vz, axis: axis)) {
                    keep[face] = false
                    dropped += 1
                }
            }

            if dropped == 0 {
                output.append(chunk)
                keptFaces += chunk.faceCount
                continue
            }
            removedFaces += dropped
            if dropped == chunk.faceCount {
                removedChunks += 1
                continue
            }
            let compacted = compact(chunk, keep: keep)
            keptFaces += compacted.faceCount
            output.append(compacted)
        }

        output.append(contentsOf: fresh)
        return Result(
            chunks: output,
            removedInheritedFaces: removedFaces,
            removedInheritedChunks: removedChunks,
            keptInheritedFaces: keptFaces,
            freshFaces: freshFaces
        )
    }

    // MARK: - Helpers

    private func voxel(of p: SIMD3<Float>) -> (Int32, Int32, Int32) {
        (
            Int32((p.x / voxelSize).rounded(.down)),
            Int32((p.y / voxelSize).rounded(.down)),
            Int32((p.z / voxelSize).rounded(.down))
        )
    }

    /// Axis code 0...5 = +X, −X, +Y, −Y, +Z, −Z.
    private func dominantAxis(of n: SIMD3<Float>) -> UInt8? {
        let a = simd_abs(n)
        let m = max(a.x, max(a.y, a.z))
        guard m > 1e-6 else { return nil }
        if m == a.y { return n.y >= 0 ? 2 : 3 }
        if m == a.x { return n.x >= 0 ? 0 : 1 }
        return n.z >= 0 ? 4 : 5
    }

    private func axes(of n: SIMD3<Float>, minComponent: Float) -> [UInt8] {
        guard let dominant = dominantAxis(of: n) else { return [] }
        var result: [UInt8] = [dominant]
        let comps: [(Float, UInt8, UInt8)] = [(n.x, 0, 1), (n.y, 2, 3), (n.z, 4, 5)]
        for (c, pos, neg) in comps where abs(c) >= minComponent {
            let axis = c >= 0 ? pos : neg
            if axis != dominant { result.append(axis) }
        }
        return result
    }

    private func corners(of chunk: CapturedMeshChunk, face: Int) -> (SIMD3<Float>, SIMD3<Float>, SIMD3<Float>) {
        (
            chunk.vertices[Int(chunk.triangleIndices[face * 3])],
            chunk.vertices[Int(chunk.triangleIndices[face * 3 + 1])],
            chunk.vertices[Int(chunk.triangleIndices[face * 3 + 2])]
        )
    }

    /// Calls `body(faceIndex, centroid, unitNormal)` for every valid face.
    private func forEachFace(
        of chunk: CapturedMeshChunk,
        _ body: (Int, SIMD3<Float>, SIMD3<Float>) -> Void
    ) {
        let vertices = chunk.vertices
        let indices = chunk.triangleIndices
        let vertexCount = vertices.count
        for face in 0..<chunk.faceCount {
            let i0 = Int(indices[face * 3]), i1 = Int(indices[face * 3 + 1]), i2 = Int(indices[face * 3 + 2])
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let a = vertices[i0], b = vertices[i1], c = vertices[i2]
            let cross = simd_cross(b - a, c - a)
            let len = simd_length(cross)
            guard len > 1e-9 else { continue }
            body(face, (a + b + c) / 3, cross / len)
        }
    }

    private func compact(_ chunk: CapturedMeshChunk, keep: [Bool]) -> CapturedMeshChunk {
        var remap = [Int32](repeating: -1, count: chunk.vertices.count)
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        var keptUpArea: Float = 0
        var totalUpArea: Float = 0
        let hasClasses = chunk.faceClassifications.count >= chunk.faceCount

        for face in 0..<chunk.faceCount {
            let tri = (0..<3).map { Int(chunk.triangleIndices[face * 3 + $0]) }
            guard tri.allSatisfy({ $0 < chunk.vertices.count }) else { continue }
            let a = chunk.vertices[tri[0]], b = chunk.vertices[tri[1]], c = chunk.vertices[tri[2]]
            let cross = simd_cross(b - a, c - a)
            let len = simd_length(cross)
            let upArea: Float = (len > 1e-9 && cross.y / len >= 0.85) ? len * 0.5 : 0
            totalUpArea += upArea
            guard keep[face] else { continue }
            keptUpArea += upArea
            for v in tri {
                if remap[v] < 0 {
                    remap[v] = Int32(vertices.count)
                    vertices.append(chunk.vertices[v])
                }
                indices.append(UInt32(remap[v]))
            }
            classes.append(hasClasses ? chunk.faceClassifications[face] : 0)
        }

        let floorScale = totalUpArea > 1e-6 ? keptUpArea / totalUpArea : 1
        return CapturedMeshChunk(
            id: chunk.id,
            vertices: vertices,
            triangleIndices: indices,
            faceClassifications: classes,
            approximateFloorArea: chunk.approximateFloorArea * floorScale
        )
    }
}
