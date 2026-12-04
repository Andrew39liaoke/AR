import Foundation
import simd

/// Diagnostic report produced from a baked NavMesh polygon graph and the map's POIs
/// so users immediately know whether multi-room doorways are connected for navigation.
public struct NavMeshHealthReport: Sendable, Equatable {
    public let polygonCount: Int
    public let islandCount: Int
    public let largestIslandCoverageRatio: Float
    public let totalPOICount: Int
    public let connectedPOICount: Int
    public let unreachablePOINames: [String]
    public let offMeshPOINames: [String]
    public let isHealthy: Bool
    public let summaryText: String

    public init(
        polygonCount: Int,
        islandCount: Int,
        largestIslandCoverageRatio: Float,
        totalPOICount: Int,
        connectedPOICount: Int,
        unreachablePOINames: [String],
        offMeshPOINames: [String],
        isHealthy: Bool,
        summaryText: String
    ) {
        self.polygonCount = polygonCount
        self.islandCount = islandCount
        self.largestIslandCoverageRatio = largestIslandCoverageRatio
        self.totalPOICount = totalPOICount
        self.connectedPOICount = connectedPOICount
        self.unreachablePOINames = unreachablePOINames
        self.offMeshPOINames = offMeshPOINames
        self.isHealthy = isHealthy
        self.summaryText = summaryText
    }
}

/// Fast offline polygon-graph analyzer (< 2ms) checking NavMesh island connectivity
/// and pairwise POI reachability across doorways and corridors.
public struct NavMeshConnectivityAnalyzer: Sendable {
    public var edgeQuantizeScale: Float
    public var maxPOISnapHorizontalMeters: Float
    public var maxPOISnapVerticalMeters: Float

    public init(
        edgeQuantizeScale: Float = 25.0, // 4cm tolerance bridges NavMesh tile boundary seams
        maxPOISnapHorizontalMeters: Float = 1.6,
        maxPOISnapVerticalMeters: Float = 0.85
    ) {
        self.edgeQuantizeScale = edgeQuantizeScale
        self.maxPOISnapHorizontalMeters = maxPOISnapHorizontalMeters
        self.maxPOISnapVerticalMeters = maxPOISnapVerticalMeters
    }

    private struct QuantPoint: Hashable, Comparable {
        let x: Int
        let y: Int
        let z: Int

        init(_ p: SIMD3<Float>, scale: Float) {
            self.x = Int(Foundation.round(p.x * scale))
            self.y = Int(Foundation.round(p.y * scale))
            self.z = Int(Foundation.round(p.z * scale))
        }

        static func < (lhs: QuantPoint, rhs: QuantPoint) -> Bool {
            if lhs.x != rhs.x { return lhs.x < rhs.x }
            if lhs.y != rhs.y { return lhs.y < rhs.y }
            return lhs.z < rhs.z
        }
    }

    private struct UndirectedEdgeKey: Hashable {
        let a: QuantPoint
        let b: QuantPoint

        init(_ p0: QuantPoint, _ p1: QuantPoint) {
            if p0 <= p1 {
                self.a = p0
                self.b = p1
            } else {
                self.a = p1
                self.b = p0
            }
        }
    }

    private struct PolygonInfo {
        let vertices: [SIMD3<Float>]
        let centroid: SIMD3<Float>
        let area: Float
    }

    public func analyze(
        vertices: [SIMD3<Float>],
        polygonIndices: [[Int]],
        pois: [NamedPOI]
    ) -> NavMeshHealthReport {
        var polys: [PolygonInfo] = []
        polys.reserveCapacity(polygonIndices.count)

        for poly in polygonIndices {
            guard poly.count >= 3 else { continue }
            var pts: [SIMD3<Float>] = []
            pts.reserveCapacity(poly.count)
            for idx in poly where vertices.indices.contains(idx) {
                let v = vertices[idx]
                if v.isAllFinite {
                    pts.append(v)
                }
            }
            guard pts.count >= 3 else { continue }

            let centroid = pts.reduce(SIMD3<Float>.zero, +) / Float(pts.count)
            var area: Float = 0
            for i in 1..<(pts.count - 1) {
                area += simd_length(simd_cross(pts[i] - pts[0], pts[i + 1] - pts[0])) * 0.5
            }
            polys.append(PolygonInfo(vertices: pts, centroid: centroid, area: max(1e-4, area)))
        }

        guard !polys.isEmpty else {
            return NavMeshHealthReport(
                polygonCount: 0,
                islandCount: 0,
                largestIslandCoverageRatio: 0,
                totalPOICount: pois.count,
                connectedPOICount: 0,
                unreachablePOINames: [],
                offMeshPOINames: pois.map(\.name),
                isHealthy: false,
                summaryText: "未生成可通行 NavMesh，请继续补充扫描地面区域。"
            )
        }

        let n = polys.count
        var parent = Array(0..<n)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r {
                parent[r] = parent[parent[r]]
                r = parent[r]
            }
            return r
        }
        func union(_ a: Int, _ b: Int) {
            let ra = find(a)
            let rb = find(b)
            if ra != rb { parent[rb] = ra }
        }

        // Connect adjacent NavMesh polygons by shared boundary edges (4cm quantized).
        var edgeOwner: [UndirectedEdgeKey: Int] = [:]
        edgeOwner.reserveCapacity(n * 3)
        for polyIdx in 0..<n {
            let pts = polys[polyIdx].vertices
            let count = pts.count
            for i in 0..<count {
                let qa = QuantPoint(pts[i], scale: edgeQuantizeScale)
                let qb = QuantPoint(pts[(i + 1) % count], scale: edgeQuantizeScale)
                guard qa != qb else { continue }
                let edge = UndirectedEdgeKey(qa, qb)
                if let other = edgeOwner[edge] {
                    union(polyIdx, other)
                } else {
                    edgeOwner[edge] = polyIdx
                }
            }
        }

        var islandArea: [Int: Float] = [:]
        var totalArea: Float = 0
        for i in 0..<n {
            let root = find(i)
            islandArea[root, default: 0] += polys[i].area
            totalArea += polys[i].area
        }

        let islandCount = islandArea.count
        let largestEntry = islandArea.max { $0.value < $1.value }
        let largestRoot = largestEntry?.key ?? find(0)
        let coverageRatio: Float = totalArea > 1e-4 ? ((largestEntry?.value ?? 0) / totalArea) : 0
        let coveragePct = Int(Foundation.round(coverageRatio * 100.0))

        // Map each POI to its nearest NavMesh polygon within snap tolerance.
        var poiIslandByIndex: [Int: Int] = [:]
        var offMeshPOINames: [String] = []

        for (poiIdx, poi) in pois.enumerated() {
            var bestPoly: Int?
            var bestHorizDist = Float.greatestFiniteMagnitude
            for (polyIdx, poly) in polys.enumerated() {
                let dy = abs(poly.centroid.y - poi.positionInMap.y)
                guard dy <= maxPOISnapVerticalMeters else { continue }
                let dist = minHorizontalDistance(from: poi.positionInMap, to: poly)
                if dist < bestHorizDist {
                    bestHorizDist = dist
                    bestPoly = polyIdx
                }
            }
            if let bestPoly, bestHorizDist <= maxPOISnapHorizontalMeters {
                poiIslandByIndex[poiIdx] = find(bestPoly)
            } else {
                offMeshPOINames.append(poi.name)
            }
        }

        if pois.isEmpty {
            let healthy = coverageRatio >= 0.70
            let summary = healthy
                ? "可通行区已生成（\(n) 区 · 主连通域 \(coveragePct)%）；跨房间标注 ≥2 个 POI 即可自动检验门洞连通"
                : "可通行区存在 \(islandCount) 处分段（主连通域 \(coveragePct)%），建议对门洞/窄道继续补扫"
            return NavMeshHealthReport(
                polygonCount: n,
                islandCount: islandCount,
                largestIslandCoverageRatio: coverageRatio,
                totalPOICount: 0,
                connectedPOICount: 0,
                unreachablePOINames: [],
                offMeshPOINames: [],
                isHealthy: healthy,
                summaryText: summary
            )
        }

        // Choose the primary island (most POIs; tie-broken by largest NavMesh area).
        var poisPerIsland: [Int: Int] = [:]
        for root in poiIslandByIndex.values {
            poisPerIsland[root, default: 0] += 1
        }
        let primaryPOIIsland = poisPerIsland.max { lhs, rhs in
            if lhs.value != rhs.value { return lhs.value < rhs.value }
            return (islandArea[lhs.key] ?? 0) < (islandArea[rhs.key] ?? 0)
        }?.key ?? largestRoot

        var connectedPOICount = 0
        var unreachablePOINames: [String] = []
        for (poiIdx, poi) in pois.enumerated() {
            guard let root = poiIslandByIndex[poiIdx] else { continue }
            if root == primaryPOIIsland {
                connectedPOICount += 1
            } else {
                unreachablePOINames.append(poi.name)
            }
        }

        let allConnected = unreachablePOINames.isEmpty && offMeshPOINames.isEmpty
        let summaryText: String
        if pois.count == 1 {
            if allConnected {
                summaryText = "1 个 POI 已落在可通行区（主连通域 \(coveragePct)%）；再跨房标 1 个 POI 可检验门洞连通"
            } else {
                summaryText = "POI「\(offMeshPOINames[0])」偏离可通行地面，建议去附近地面补扫"
            }
        } else if allConnected {
            summaryText = "全部 \(pois.count) 个 POI 门洞连通 ✓（主连通域 \(coveragePct)%）"
        } else {
            let problemNames = (unreachablePOINames + offMeshPOINames).joined(separator: "、")
            summaryText = "发现 \(unreachablePOINames.count + offMeshPOINames.count) 个未连通 POI（\(problemNames)），建议去门洞/该区域继续补扫"
        }

        return NavMeshHealthReport(
            polygonCount: n,
            islandCount: islandCount,
            largestIslandCoverageRatio: coverageRatio,
            totalPOICount: pois.count,
            connectedPOICount: connectedPOICount,
            unreachablePOINames: unreachablePOINames,
            offMeshPOINames: offMeshPOINames,
            isHealthy: allConnected && coverageRatio >= 0.50,
            summaryText: summaryText
        )
    }

    private func minHorizontalDistance(from point: SIMD3<Float>, to poly: PolygonInfo) -> Float {
        // First check if point is inside the polygon's XZ projection (distance = 0).
        if pointInPolygonXZ(point: point, vertices: poly.vertices) {
            return 0
        }
        var best = point.horizontalDistance(to: poly.centroid)
        let count = poly.vertices.count
        for i in 0..<count {
            let a = poly.vertices[i]
            let b = poly.vertices[(i + 1) % count]
            best = min(best, horizontalDistanceToSegment(point: point, a: a, b: b))
        }
        return best
    }

    private func pointInPolygonXZ(point p: SIMD3<Float>, vertices: [SIMD3<Float>]) -> Bool {
        let count = vertices.count
        guard count >= 3 else { return false }
        var inside = false
        var j = count - 1
        for i in 0..<count {
            let xi = vertices[i].x, zi = vertices[i].z
            let xj = vertices[j].x, zj = vertices[j].z
            let intersects = ((zi > p.z) != (zj > p.z)) &&
                (p.x < (xj - xi) * (p.z - zi) / ((zj - zi) + (zj == zi ? 1e-6 : 0)) + xi)
            if intersects { inside.toggle() }
            j = i
        }
        return inside
    }

    private func horizontalDistanceToSegment(point p: SIMD3<Float>, a: SIMD3<Float>, b: SIMD3<Float>) -> Float {
        let px = p.x - a.x
        let pz = p.z - a.z
        let vx = b.x - a.x
        let vz = b.z - a.z
        let lenSq = vx * vx + vz * vz
        if lenSq < 1e-6 { return hypot(px, pz) }
        let t = simd_clamp((px * vx + pz * vz) / lenSq, 0, 1)
        return hypot(px - vx * t, pz - vz * t)
    }
}
