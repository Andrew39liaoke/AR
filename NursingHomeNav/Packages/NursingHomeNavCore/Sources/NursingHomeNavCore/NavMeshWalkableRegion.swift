import Foundation
import simd

/// Splits a baked NavMesh polygon soup into connected islands and classifies them, so navigation only
/// ever starts, ends and previews on the floor area people actually walk on.
///
/// Recast marks every flat, wide, unobstructed surface as walkable, including tops of lab benches and
/// tables (the ceiling is excluded from the NavMesh input, so there is always "headroom"). Those tops
/// become islands that are not connected to the floor. Without filtering, a POI tagged next to a bench
/// or a user standing beside one can be snapped onto the bench top, and no route is found.
///
/// - `.main`: per mapped floor, the island the walked trajectory on that floor supports most (fallback when
///   nothing was walked: the largest floor island). A single-floor map has exactly one; on a multi-floor map
///   each storey keeps its walked area even when the stairs are not connected inside the NavMesh (they are
///   bridged by off-mesh links instead), so one floor's island never makes another storey disappear.
/// - `.disconnectedFloor`: other islands at floor height — usually rooms cut off by an unscanned or
///   pinched doorway. Shown in the preview so the user knows where to rescan.
/// - `.elevated`: islands clearly above the floor (furniture tops). Never used for navigation.
public struct NavMeshWalkableRegion: Sendable {
    public enum IslandKind: Sendable, Equatable, Hashable {
        case main
        case disconnectedFloor
        case elevated
    }

    public struct Island: Sendable, Equatable {
        public let id: Int
        public let area: Float
        public let meanY: Float
        /// Height above the nearest floor cluster, `nil` when no floor elevations were provided.
        public let heightAboveFloor: Float?
        public let trajectorySupport: Int
        public let kind: IslandKind
    }

    public struct Polygon: Sendable, Equatable {
        public let indices: [Int]
        public let vertices: [SIMD3<Float>]
        public let centroid: SIMD3<Float>
        public let area: Float
        public let island: Int
    }

    public struct Snap: Sendable, Equatable {
        public let point: SIMD3<Float>
        public let polygon: Int
        public let island: Int
        public let kind: IslandKind
        public let horizontalDistance: Float
    }

    public let vertices: [SIMD3<Float>]
    public let polygons: [Polygon]
    public let islands: [Island]
    /// The primary main island: the one with the most walked trajectory on it (floor-agnostic).
    public let mainIslandID: Int?
    /// Every `.main` island (one per walked floor, fewer when the NavMesh already joins floors), primary first.
    public let mainIslandIDs: [Int]
    /// True when the main island was chosen because the walked trajectory lies on it.
    public let isMainSupportedByTrajectory: Bool

    private let gridCell: Float
    private let grid: [GridKey: [Int]]

    private struct GridKey: Hashable {
        let x: Int32
        let z: Int32
    }

    public init(
        vertices: [SIMD3<Float>],
        polygonIndices: [[Int]],
        floorElevations: [Float] = [],
        trajectory: [SIMD3<Float>] = [],
        elevatedThreshold: Float = 0.35,
        edgeQuantizeScale: Float = 25.0, // 4 cm tolerance bridges NavMesh tile seams
        gridCell: Float = 0.5
    ) {
        self.vertices = vertices
        self.gridCell = gridCell

        // 1. Valid polygons.
        var rawPolys: [(indices: [Int], pts: [SIMD3<Float>], centroid: SIMD3<Float>, area: Float)] = []
        rawPolys.reserveCapacity(polygonIndices.count)
        for poly in polygonIndices where poly.count >= 3 {
            let valid = poly.filter { vertices.indices.contains($0) && vertices[$0].isAllFinite }
            guard valid.count >= 3 else { continue }
            let pts = valid.map { vertices[$0] }
            let centroid = pts.reduce(SIMD3<Float>.zero, +) / Float(pts.count)
            var area: Float = 0
            for i in 1..<(pts.count - 1) {
                area += simd_length(simd_cross(pts[i] - pts[0], pts[i + 1] - pts[0])) * 0.5
            }
            rawPolys.append((valid, pts, centroid, max(1e-4, area)))
        }

        // 2. Islands via shared (quantised) edges.
        let n = rawPolys.count
        var parent = Array(0..<n)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r {
                parent[r] = parent[parent[r]]
                r = parent[r]
            }
            return r
        }
        func quant(_ p: SIMD3<Float>) -> SIMD3<Int32> {
            SIMD3(Int32((p.x * edgeQuantizeScale).rounded()), Int32((p.y * edgeQuantizeScale).rounded()), Int32((p.z * edgeQuantizeScale).rounded()))
        }
        struct EdgeKey: Hashable {
            let a: SIMD3<Int32>
            let b: SIMD3<Int32>
        }
        var edgeOwner: [EdgeKey: Int] = [:]
        edgeOwner.reserveCapacity(n * 3)
        for (i, poly) in rawPolys.enumerated() {
            let count = poly.pts.count
            for k in 0..<count {
                let qa = quant(poly.pts[k]), qb = quant(poly.pts[(k + 1) % count])
                guard qa != qb else { continue }
                let lexLess = qa.x != qb.x ? qa.x < qb.x : (qa.y != qb.y ? qa.y < qb.y : qa.z < qb.z)
                let key = lexLess ? EdgeKey(a: qa, b: qb) : EdgeKey(a: qb, b: qa)
                if let other = edgeOwner[key] {
                    let ra = find(i), rb = find(other)
                    if ra != rb { parent[rb] = ra }
                } else {
                    edgeOwner[key] = i
                }
            }
        }

        var islandIndexByRoot: [Int: Int] = [:]
        var polys: [Polygon] = []
        polys.reserveCapacity(n)
        var islandArea: [Float] = []
        var islandWeightedY: [Float] = []
        for (i, poly) in rawPolys.enumerated() {
            let root = find(i)
            let island: Int
            if let existing = islandIndexByRoot[root] {
                island = existing
            } else {
                island = islandArea.count
                islandIndexByRoot[root] = island
                islandArea.append(0)
                islandWeightedY.append(0)
            }
            islandArea[island] += poly.area
            islandWeightedY[island] += poly.centroid.y * poly.area
            polys.append(Polygon(indices: poly.indices, vertices: poly.pts, centroid: poly.centroid, area: poly.area, island: island))
        }
        self.polygons = polys

        // 3. Spatial grid over polygon XZ bounds.
        var grid: [GridKey: [Int]] = [:]
        for (i, poly) in polys.enumerated() {
            var minX = Float.greatestFiniteMagnitude, maxX = -Float.greatestFiniteMagnitude
            var minZ = Float.greatestFiniteMagnitude, maxZ = -Float.greatestFiniteMagnitude
            for p in poly.vertices {
                minX = min(minX, p.x); maxX = max(maxX, p.x)
                minZ = min(minZ, p.z); maxZ = max(maxZ, p.z)
            }
            let x0 = Int32((minX / gridCell).rounded(.down)), x1 = Int32((maxX / gridCell).rounded(.down))
            let z0 = Int32((minZ / gridCell).rounded(.down)), z1 = Int32((maxZ / gridCell).rounded(.down))
            for gx in x0...x1 {
                for gz in z0...z1 {
                    grid[GridKey(x: gx, z: gz), default: []].append(i)
                }
            }
        }
        self.grid = grid

        // 4. Trajectory support: walked floor points lying on an island, also counted per mapped floor
        //    (nearest floor elevation to the walked point; one bucket when no floors are given).
        let islandCount = islandArea.count
        var support = [Int](repeating: 0, count: islandCount)
        var supportByFloor: [Int: [Int: Int]] = [:]
        func floorIndex(forY y: Float) -> Int {
            floorElevations.indices.min { abs(floorElevations[$0] - y) < abs(floorElevations[$1] - y) } ?? 0
        }
        for p in trajectory where p.isAllFinite {
            let key = GridKey(x: Int32((p.x / gridCell).rounded(.down)), z: Int32((p.z / gridCell).rounded(.down)))
            var best: (island: Int, dy: Float)?
            for pi in grid[key] ?? [] where Self.pointInPolygonXZ(p, polys[pi].vertices) {
                let dy = abs(Self.heightOnPolygon(p, polys[pi].vertices) - p.y)
                if dy <= 0.45, dy < (best?.dy ?? .greatestFiniteMagnitude) {
                    best = (polys[pi].island, dy)
                }
            }
            if let best {
                support[best.island] += 1
                supportByFloor[floorIndex(forY: p.y), default: [:]][best.island, default: 0] += 1
            }
        }

        // 5. Classify.
        var meanY: [Float] = []
        var heightAbove: [Float?] = []
        var elevated: [Bool] = []
        for i in 0..<islandCount {
            let y = islandWeightedY[i] / max(1e-4, islandArea[i])
            meanY.append(y)
            if let nearest = floorElevations.min(by: { abs($0 - y) < abs($1 - y) }) {
                let h = y - nearest
                heightAbove.append(h)
                // Trajectory points on it mean people walked there: never treat as furniture.
                elevated.append(h > elevatedThreshold && support[i] == 0)
            } else {
                heightAbove.append(nil)
                elevated.append(false)
            }
        }

        let floorIslands = (0..<islandCount).filter { !elevated[$0] }
        // One main island per floor the trajectory walked on: the floor-level island with the most walked
        // points of that floor (tie: larger area).
        var mains: [Int] = []
        for floor in supportByFloor.keys.sorted() {
            let counts = supportByFloor[floor] ?? [:]
            let best = counts.keys.filter { !elevated[$0] }.max { a, b in
                counts[a]! != counts[b]! ? counts[a]! < counts[b]! : islandArea[a] < islandArea[b]
            }
            if let best, !mains.contains(best) { mains.append(best) }
        }
        // Primary first: most walked overall.
        mains.sort { support[$0] != support[$1] ? support[$0] > support[$1] : islandArea[$0] > islandArea[$1] }
        if mains.isEmpty, let largest = floorIslands.max(by: { islandArea[$0] < islandArea[$1] }) {
            mains = [largest]
            isMainSupportedByTrajectory = false
        } else {
            isMainSupportedByTrajectory = !mains.isEmpty
        }
        mainIslandIDs = mains
        mainIslandID = mains.first
        let mainSet = Set(mains)

        islands = (0..<islandCount).map { i in
            Island(
                id: i,
                area: islandArea[i],
                meanY: meanY[i],
                heightAboveFloor: heightAbove[i],
                trajectorySupport: support[i],
                kind: elevated[i] ? .elevated : (mainSet.contains(i) ? .main : .disconnectedFloor)
            )
        }
    }

    // MARK: - Queries

    public var floorArea: Float {
        islands.filter { $0.kind != .elevated }.reduce(0) { $0 + $1.area }
    }

    /// Area of all main islands (every walked floor).
    public var mainArea: Float {
        mainIslandIDs.reduce(0) { $0 + islands[$1].area }
    }

    /// Main islands' share of all floor-level NavMesh area (furniture tops excluded).
    public var mainCoverageRatio: Float {
        let total = floorArea
        return total > 1e-4 ? mainArea / total : 0
    }

    public func kind(ofPolygon index: Int) -> IslandKind {
        islands[polygons[index].island].kind
    }

    /// Original NavMesh polygon index lists whose island kind is in `kinds` (for previews).
    public func polygonIndices(of kinds: Set<IslandKind>) -> [[Int]] {
        polygons.filter { kinds.contains(islands[$0.island].kind) }.map(\.indices)
    }

    /// Nearest point on a polygon of the requested island kinds. Inside a polygon's footprint the point
    /// keeps its XZ and takes the polygon's height; otherwise it lands just inside the nearest edge.
    public func nearestPoint(
        to p: SIMD3<Float>,
        kinds: Set<IslandKind> = [.main],
        maxHorizontalDistance: Float = 1.6,
        maxVerticalDistance: Float = 0.85,
        within allowed: Set<Int>? = nil
    ) -> Snap? {
        guard p.isAllFinite, !polygons.isEmpty else { return nil }
        let cx = Int32((p.x / gridCell).rounded(.down)), cz = Int32((p.z / gridCell).rounded(.down))
        let rings = Int32((maxHorizontalDistance / gridCell).rounded(.up))
        var seen = Set<Int>()
        var best: Snap?
        var bestDy = Float.greatestFiniteMagnitude

        for dx in -rings...rings {
            for dz in -rings...rings {
                for pi in grid[GridKey(x: cx + dx, z: cz + dz)] ?? [] where seen.insert(pi).inserted {
                    if let allowed, !allowed.contains(pi) { continue }
                    let poly = polygons[pi]
                    let kind = islands[poly.island].kind
                    guard kinds.contains(kind) else { continue }
                    let candidate: SIMD3<Float>
                    let horizontal: Float
                    if Self.pointInPolygonXZ(p, poly.vertices) {
                        candidate = SIMD3(p.x, Self.heightOnPolygon(p, poly.vertices), p.z)
                        horizontal = 0
                    } else {
                        let (edgePoint, dist) = Self.closestBoundaryPointXZ(p, poly.vertices)
                        // Nudge 5 cm towards the centroid so the point is strictly inside the polygon.
                        let toCentroid = poly.centroid - edgePoint
                        let len = simd_length(SIMD2(toCentroid.x, toCentroid.z))
                        candidate = len > 1e-4 ? edgePoint + toCentroid * (min(0.05, len * 0.5) / len) : edgePoint
                        horizontal = dist
                    }
                    let dy = abs(candidate.y - p.y)
                    guard horizontal <= maxHorizontalDistance, dy <= maxVerticalDistance else { continue }
                    let better = best.map { horizontal < $0.horizontalDistance - 1e-4 || (abs(horizontal - $0.horizontalDistance) <= 1e-4 && dy < bestDy) } ?? true
                    if better {
                        best = Snap(point: candidate, polygon: pi, island: poly.island, kind: kind, horizontalDistance: horizontal)
                        bestDy = dy
                    }
                }
            }
        }
        return best
    }

    /// Navigation endpoint on the main floor island (start, goal, POI target). `nil` when the point is
    /// not within reach of the main island, e.g. it is only near a furniture top or a cut-off room.
    public func snapForNavigation(
        _ p: SIMD3<Float>,
        maxHorizontalDistance: Float = 1.6,
        maxVerticalDistance: Float = 0.85
    ) -> SIMD3<Float>? {
        nearestPoint(to: p, kinds: [.main], maxHorizontalDistance: maxHorizontalDistance, maxVerticalDistance: maxVerticalDistance)?.point
    }

    // MARK: - Geometry helpers

    static func pointInPolygonXZ(_ p: SIMD3<Float>, _ vertices: [SIMD3<Float>]) -> Bool {
        let count = vertices.count
        guard count >= 3 else { return false }
        var inside = false
        var j = count - 1
        for i in 0..<count {
            let xi = vertices[i].x, zi = vertices[i].z
            let xj = vertices[j].x, zj = vertices[j].z
            if (zi > p.z) != (zj > p.z) {
                let xCross = (xj - xi) * (p.z - zi) / (zj - zi) + xi
                if p.x < xCross { inside.toggle() }
            }
            j = i
        }
        return inside
    }

    /// Height of the polygon (triangle fan) under `p`'s XZ; falls back to the mean height.
    static func heightOnPolygon(_ p: SIMD3<Float>, _ v: [SIMD3<Float>]) -> Float {
        for k in 1..<(v.count - 1) {
            let a = v[0], b = v[k], c = v[k + 1]
            let d = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)
            guard abs(d) > 1e-9 else { continue }
            let w0 = ((b.z - c.z) * (p.x - c.x) + (c.x - b.x) * (p.z - c.z)) / d
            let w1 = ((c.z - a.z) * (p.x - c.x) + (a.x - c.x) * (p.z - c.z)) / d
            let w2 = 1 - w0 - w1
            if w0 >= -1e-4, w1 >= -1e-4, w2 >= -1e-4 {
                return w0 * a.y + w1 * b.y + w2 * c.y
            }
        }
        return v.reduce(0) { $0 + $1.y } / Float(v.count)
    }

    static func closestBoundaryPointXZ(_ p: SIMD3<Float>, _ v: [SIMD3<Float>]) -> (SIMD3<Float>, Float) {
        var best = v[0]
        var bestDist = Float.greatestFiniteMagnitude
        for i in 0..<v.count {
            let a = v[i], b = v[(i + 1) % v.count]
            let abx = b.x - a.x, abz = b.z - a.z
            let lenSq = abx * abx + abz * abz
            let t: Float = lenSq < 1e-9 ? 0 : simd_clamp(((p.x - a.x) * abx + (p.z - a.z) * abz) / lenSq, 0, 1)
            let q = a + (b - a) * t
            let d = hypot(p.x - q.x, p.z - q.z)
            if d < bestDist {
                bestDist = d
                best = q
            }
        }
        return (best, bestDist)
    }
}
