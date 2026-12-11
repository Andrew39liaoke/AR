import Foundation
import simd

/// The building as a stack of storey floor plans, for the hand-held miniature shown while navigating
/// (叠层小楼模型). Built from the navigation mesh only (the walkable floor of each storey's main island), so
/// navigation does not need to load the scanned geometry for it, and every point of a slab is walkable.
///
/// Model space: metres of the miniature, centred on the building, y up. Storeys are pulled apart vertically
/// (`storeyGap` between neighbouring slabs, far more than their scaled height) so the lower ones stay visible
/// and can be tapped; heights between two storeys (stairs) are mapped linearly between their slabs.
public struct StackedFloorModel: Sendable, Equatable {
    public struct Storey: Sendable, Equatable {
        public let floorID: Int
        public let label: String
        /// Map-space floor height.
        public let baseY: Float
        /// Model-space height of the slab.
        public let modelY: Float
        /// Walkable floor in model space (flat at `modelY`): vertices and a triangle list.
        public let positions: [SIMD3<Float>]
        public let indices: [UInt32]
        /// Walkable area in map space (m²).
        public let area: Float
        /// Model-space bounds of the slab (x, z).
        public let minXZ: SIMD2<Float>
        public let maxXZ: SIMD2<Float>
    }

    public let storeys: [Storey]
    /// Map-space X, Z at the model's origin.
    public let center: SIMD2<Float>
    /// Model metres per map metre.
    public let scale: Float
    public let storeyGap: Float

    /// - Parameters:
    ///   - size: the longer horizontal side of the miniature (m).
    ///   - maxSlabOffset: navigation-mesh polygons further than this above / below every storey floor (stairs,
    ///     ramps) are not part of a slab.
    public init?(
        region: NavMeshWalkableRegion,
        floors: [FloorCluster],
        size: Float = 0.36,
        storeyGap: Float = 0.10,
        maxSlabOffset: Float = 0.6
    ) {
        let sorted = floors.sorted { $0.baseElevationY < $1.baseElevationY }
        guard !sorted.isEmpty else { return nil }
        // Main-island polygons by storey (nearest floor).
        var byStorey: [[NavMeshWalkableRegion.Polygon]] = Array(repeating: [], count: sorted.count)
        var lo = SIMD2<Float>(repeating: .greatestFiniteMagnitude), hi = -lo
        for polygon in region.polygons where region.islands[polygon.island].kind == .main && polygon.vertices.count >= 3 {
            let y = polygon.centroid.y
            guard let i = sorted.indices.min(by: { abs(sorted[$0].baseElevationY - y) < abs(sorted[$1].baseElevationY - y) }),
                  abs(sorted[i].baseElevationY - y) <= maxSlabOffset else { continue }
            byStorey[i].append(polygon)
            for v in polygon.vertices {
                lo = simd_min(lo, SIMD2(v.x, v.z))
                hi = simd_max(hi, SIMD2(v.x, v.z))
            }
        }
        guard byStorey.contains(where: { !$0.isEmpty }) else { return nil }
        let span = max(hi.x - lo.x, hi.y - lo.y, 1)
        let center = (lo + hi) / 2
        let scale = size / span
        self.center = center
        self.scale = scale
        self.storeyGap = storeyGap

        var storeys: [Storey] = []
        for (i, floor) in sorted.enumerated() where !byStorey[i].isEmpty {
            let modelY = Float(storeys.count) * storeyGap
            var positions: [SIMD3<Float>] = []
            var indices: [UInt32] = []
            var area: Float = 0
            var minXZ = SIMD2<Float>(repeating: .greatestFiniteMagnitude), maxXZ = -minXZ
            for polygon in byStorey[i] {
                let first = UInt32(positions.count)
                for v in polygon.vertices {
                    let p = SIMD2((v.x - center.x) * scale, (v.z - center.y) * scale)
                    positions.append(SIMD3(p.x, modelY, p.y))
                    minXZ = simd_min(minXZ, p)
                    maxXZ = simd_max(maxXZ, p)
                }
                for k in 1..<(polygon.vertices.count - 1) {
                    indices += [first, first + UInt32(k), first + UInt32(k + 1)]
                }
                area += polygon.area
            }
            storeys.append(Storey(floorID: floor.id, label: floor.label, baseY: floor.baseElevationY, modelY: modelY,
                                  positions: positions, indices: indices, area: area, minXZ: minXZ, maxXZ: maxXZ))
        }
        self.storeys = storeys
    }

    // MARK: - Map ↔ model

    /// Model-space height of a map height: on a storey's slab at its floor, linear in between (stairs).
    public func modelHeight(_ y: Float) -> Float {
        guard let first = storeys.first, let last = storeys.last else { return 0 }
        if y <= first.baseY { return first.modelY + (y - first.baseY) * scale }
        if y >= last.baseY { return last.modelY + (y - last.baseY) * scale }
        for (a, b) in zip(storeys, storeys.dropFirst()) where y <= b.baseY {
            let f = (y - a.baseY) / max(1e-3, b.baseY - a.baseY)
            return a.modelY + (b.modelY - a.modelY) * f
        }
        return last.modelY
    }

    public func modelPoint(_ p: SIMD3<Float>) -> SIMD3<Float> {
        SIMD3((p.x - center.x) * scale, modelHeight(p.y), (p.z - center.y) * scale)
    }

    /// A map polyline in model space, split every `step` map metres so a stair run bends where it meets a slab.
    public func modelPath(_ points: [SIMD3<Float>], step: Float = 0.5) -> [SIMD3<Float>] {
        guard let first = points.first else { return [] }
        var out = [modelPoint(first)]
        for (a, b) in zip(points, points.dropFirst()) {
            let n = max(1, Int((simd_distance(a, b) / step).rounded(.up)))
            for k in 1...n { out.append(modelPoint(a + (b - a) * (Float(k) / Float(n)))) }
        }
        return out
    }

    /// Index of the storey whose floor is nearest a map height.
    public func storeyIndex(forMapY y: Float) -> Int? {
        storeys.indices.min { abs(storeys[$0].baseY - y) < abs(storeys[$1].baseY - y) }
    }

    /// Map point at a model-space X, Z on a storey's slab (its floor height).
    public func mapPoint(storey index: Int, model p: SIMD3<Float>) -> SIMD3<Float>? {
        guard storeys.indices.contains(index) else { return nil }
        return SIMD3(p.x / scale + center.x, storeys[index].baseY, p.z / scale + center.y)
    }

    /// A tapped spot as a navigation goal: on the walkable floor of that storey's main island, at most
    /// `maxDistance` map metres away; nil when there is no walkable floor that close (a gap in the slab).
    public func destination(storey index: Int, model p: SIMD3<Float>, region: NavMeshWalkableRegion,
                            maxDistance: Float = 1.0) -> SIMD3<Float>? {
        guard let point = mapPoint(storey: index, model: p) else { return nil }
        return region.snapForNavigation(point, maxHorizontalDistance: maxDistance, maxVerticalDistance: 0.6)
    }

    /// What to call a spot picked on the miniature: "<POI>附近" when a destination of the same storey is
    /// within `nearPOI` metres, else "<storey>所选位置".
    public static func destinationName(for point: SIMD3<Float>, storeyLabel: String, pois: [NamedPOI],
                                       nearPOI: Float = 3) -> String {
        let near = pois
            .filter { abs($0.navigationTarget.y - point.y) < 1.2 }
            .map { ($0, simd_distance(SIMD2($0.navigationTarget.x, $0.navigationTarget.z), SIMD2(point.x, point.z))) }
            .filter { $0.1 <= nearPOI }
            .min { $0.1 < $1.1 }
        if let (poi, _) = near { return "\(poi.name)附近" }
        return "\(storeyLabel)所选位置"
    }
}
