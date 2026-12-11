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

    public func analyze(
        vertices: [SIMD3<Float>],
        polygonIndices: [[Int]],
        pois: [NamedPOI]
    ) -> NavMeshHealthReport {
        analyze(
            region: NavMeshWalkableRegion(vertices: vertices, polygonIndices: polygonIndices, edgeQuantizeScale: edgeQuantizeScale),
            pois: pois
        )
    }

    /// Health report on a classified region: furniture-top islands are ignored, POIs only snap to
    /// floor-level islands, and the walked-trajectory island is the reference when available.
    /// - Parameter connections: stairs between floors; POIs on another storey's main island that these
    ///   reach count as connected.
    public func analyze(region: NavMeshWalkableRegion, pois: [NamedPOI], connections: [FloorConnection] = []) -> NavMeshHealthReport {
        guard !region.polygons.isEmpty else {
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

        let n = region.polygons.count
        let floorIslands = region.islands.filter { $0.kind != .elevated }
        let islandCount = floorIslands.count
        let coverageRatio = region.mainCoverageRatio
        let coveragePct = Int(Foundation.round(coverageRatio * 100.0))

        // Map each POI to the nearest floor-level island within snap tolerance.
        var poiIslandByIndex: [Int: Int] = [:]
        var offMeshPOINames: [String] = []
        for (poiIdx, poi) in pois.enumerated() {
            if let snap = region.nearestPoint(
                to: poi.navigationTarget,
                kinds: [.main, .disconnectedFloor],
                maxHorizontalDistance: maxPOISnapHorizontalMeters,
                maxVerticalDistance: maxPOISnapVerticalMeters
            ) {
                poiIslandByIndex[poiIdx] = snap.island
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

        // Primary island: the one the walked trajectory lies on; without a trajectory, the island with
        // the most POIs (tie-broken by area).
        let primaryPOIIsland: Int?
        if region.isMainSupportedByTrajectory {
            primaryPOIIsland = region.mainIslandID
        } else {
            var poisPerIsland: [Int: Int] = [:]
            for island in poiIslandByIndex.values {
                poisPerIsland[island, default: 0] += 1
            }
            primaryPOIIsland = poisPerIsland.max { lhs, rhs in
                if lhs.value != rhs.value { return lhs.value < rhs.value }
                return region.islands[lhs.key].area < region.islands[rhs.key].area
            }?.key ?? region.mainIslandID
        }

        let reachable = primaryPOIIsland.map { region.islandsReachable(from: $0, via: connections) } ?? []
        var connectedPOICount = 0
        var unreachablePOINames: [String] = []
        for (poiIdx, poi) in pois.enumerated() {
            guard let root = poiIslandByIndex[poiIdx] else { continue }
            if reachable.contains(root) {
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
            } else if let name = offMeshPOINames.first {
                summaryText = "POI「\(name)」偏离可通行地面，建议去附近地面补扫"
            } else {
                // With a walked trajectory a single POI can sit on a floor island cut off from the main area.
                summaryText = "POI「\(unreachablePOINames.first ?? "")」所在区域与主通道不连通，建议去门洞补扫"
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
}
