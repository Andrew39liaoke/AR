import Foundation
import simd

/// 10 cm raster of one main NavMesh island with, per cell, the distance to the nearest non-walkable cell.
///
/// The raster is 2.5D (one floor height per XZ cell), so it must only ever cover one storey: stacking the
/// 1st and 2nd floor into one raster would mark cells walkable on the 1st floor wherever the 2nd floor is
/// open. `NavMeshPathfinder` therefore builds one grid per main island.
///
/// Shortest paths on the NavMesh hug one side of every aisle and doorway (they touch polygon corners), so
/// a small 1:1 alignment error already puts the guidance next to a desk or chair. Searching on this grid
/// with a cost that grows near the NavMesh edge keeps routes in the middle of aisles and doors, and as
/// far from obstacles as the space allows — what a person (and an older walker) would actually do.
public struct ClearanceGrid: Sendable {
    public let cell: Float
    public let originX: Float
    public let originZ: Float
    public let width: Int
    public let height: Int
    /// Floor height of walkable cells (`nan` when not walkable).
    let floorY: [Float]
    /// Meters from the cell centre to the nearest non-walkable cell centre (0 when not walkable).
    let clearance: [Float]

    /// Clearance beyond which extra distance from obstacles no longer matters.
    public var desiredClearance: Float = 0.7
    /// How strongly routes avoid the NavMesh edge (0 = plain shortest path).
    public var clearanceWeight: Float = 4.0

    /// - Parameter island: the main island to rasterise; `nil` rasterises all main islands together, which is
    ///   only correct for single-floor maps.
    public init?(region: NavMeshWalkableRegion, island: Int? = nil, cell: Float = 0.1) {
        let mainPolys = region.polygons.filter {
            region.islands[$0.island].kind == .main && (island == nil || $0.island == island)
        }
        guard !mainPolys.isEmpty else { return nil }
        var minX = Float.greatestFiniteMagnitude, maxX = -Float.greatestFiniteMagnitude
        var minZ = Float.greatestFiniteMagnitude, maxZ = -Float.greatestFiniteMagnitude
        for poly in mainPolys {
            for p in poly.vertices {
                minX = min(minX, p.x); maxX = max(maxX, p.x)
                minZ = min(minZ, p.z); maxZ = max(maxZ, p.z)
            }
        }
        // One empty ring of cells around the island so every walkable cell has a non-walkable neighbour path.
        let ox = minX - cell, oz = minZ - cell
        let w = Int(((maxX - ox) / cell).rounded(.up)) + 2
        let h = Int(((maxZ - oz) / cell).rounded(.up)) + 2
        guard w > 0, h > 0, w * h < 4_000_000 else { return nil }
        self.cell = cell
        self.originX = ox
        self.originZ = oz
        self.width = w
        self.height = h

        var floorY = [Float](repeating: .nan, count: w * h)
        for poly in mainPolys {
            var pMinX = Float.greatestFiniteMagnitude, pMaxX = -Float.greatestFiniteMagnitude
            var pMinZ = Float.greatestFiniteMagnitude, pMaxZ = -Float.greatestFiniteMagnitude
            for p in poly.vertices {
                pMinX = min(pMinX, p.x); pMaxX = max(pMaxX, p.x)
                pMinZ = min(pMinZ, p.z); pMaxZ = max(pMaxZ, p.z)
            }
            let i0 = max(0, Int(((pMinX - ox) / cell).rounded(.down)))
            let i1 = min(w - 1, Int(((pMaxX - ox) / cell).rounded(.up)))
            let j0 = max(0, Int(((pMinZ - oz) / cell).rounded(.down)))
            let j1 = min(h - 1, Int(((pMaxZ - oz) / cell).rounded(.up)))
            guard i0 <= i1, j0 <= j1 else { continue }
            for j in j0...j1 {
                for i in i0...i1 {
                    let c = SIMD3<Float>(ox + (Float(i) + 0.5) * cell, 0, oz + (Float(j) + 0.5) * cell)
                    if NavMeshWalkableRegion.pointInPolygonXZ(c, poly.vertices) {
                        floorY[j * w + i] = NavMeshWalkableRegion.heightOnPolygon(c, poly.vertices)
                    }
                }
            }
        }
        self.floorY = floorY

        // Two-pass chamfer distance transform (1, √2) in cell units.
        let big = Float.greatestFiniteMagnitude / 4
        var d = floorY.map { $0.isNaN ? Float(0) : big }
        let diag: Float = 1.41421356
        for j in 0..<h {
            for i in 0..<w where d[j * w + i] > 0 {
                var v = d[j * w + i]
                if i > 0 { v = min(v, d[j * w + i - 1] + 1) }
                if j > 0 {
                    v = min(v, d[(j - 1) * w + i] + 1)
                    if i > 0 { v = min(v, d[(j - 1) * w + i - 1] + diag) }
                    if i < w - 1 { v = min(v, d[(j - 1) * w + i + 1] + diag) }
                }
                d[j * w + i] = v
            }
        }
        for j in stride(from: h - 1, through: 0, by: -1) {
            for i in stride(from: w - 1, through: 0, by: -1) where d[j * w + i] > 0 {
                var v = d[j * w + i]
                if i < w - 1 { v = min(v, d[j * w + i + 1] + 1) }
                if j < h - 1 {
                    v = min(v, d[(j + 1) * w + i] + 1)
                    if i < w - 1 { v = min(v, d[(j + 1) * w + i + 1] + diag) }
                    if i > 0 { v = min(v, d[(j + 1) * w + i - 1] + diag) }
                }
                d[j * w + i] = v
            }
        }
        self.clearance = d.map { $0 * cell }
    }

    // MARK: - Cells

    func index(_ i: Int, _ j: Int) -> Int { j * width + i }

    func isWalkable(_ i: Int, _ j: Int) -> Bool {
        i >= 0 && j >= 0 && i < width && j < height && !floorY[index(i, j)].isNaN
    }

    func cellOf(_ p: SIMD3<Float>) -> (Int, Int) {
        (Int(((p.x - originX) / cell).rounded(.down)), Int(((p.z - originZ) / cell).rounded(.down)))
    }

    func center(_ i: Int, _ j: Int) -> SIMD3<Float> {
        SIMD3(originX + (Float(i) + 0.5) * cell, floorY[index(i, j)], originZ + (Float(j) + 0.5) * cell)
    }

    /// Clearance (m) at a map point, 0 off the main island.
    public func clearance(at p: SIMD3<Float>) -> Float {
        let (i, j) = cellOf(p)
        return isWalkable(i, j) ? clearance[index(i, j)] : 0
    }

    /// Nearest walkable cell within `maxRings` cells.
    func nearestWalkableCell(to p: SIMD3<Float>, maxRings: Int = 6) -> (Int, Int)? {
        let (ci, cj) = cellOf(p)
        if isWalkable(ci, cj) { return (ci, cj) }
        for r in 1...maxRings {
            var best: (Int, Int)?
            var bestD = Float.greatestFiniteMagnitude
            for dj in -r...r {
                for di in -r...r where abs(di) == r || abs(dj) == r {
                    let i = ci + di, j = cj + dj
                    guard isWalkable(i, j) else { continue }
                    let dd = Float(di * di + dj * dj)
                    if dd < bestD { bestD = dd; best = (i, j) }
                }
            }
            if let best { return best }
        }
        return nil
    }

    // MARK: - Search

    private func stepCost(_ length: Float, toCell k: Int) -> Float {
        let shortfall = max(0, desiredClearance - clearance[k]) / desiredClearance
        return length * (1 + clearanceWeight * shortfall * shortfall)
    }

    /// Clearance-aware route between two walkable map points (already on the main island), simplified to
    /// a few corner waypoints that stay as central as the raw search path. `nil` when not connected.
    public func findPath(from start: SIMD3<Float>, to goal: SIMD3<Float>) -> [SIMD3<Float>]? {
        guard let (si, sj) = nearestWalkableCell(to: start), let (gi, gj) = nearestWalkableCell(to: goal) else { return nil }
        let startIndex = index(si, sj), goalIndex = index(gi, gj)
        if startIndex == goalIndex { return [start, goal] }

        let n = width * height
        var g = [Float](repeating: .greatestFiniteMagnitude, count: n)
        var came = [Int32](repeating: -1, count: n)
        var closed = [Bool](repeating: false, count: n)
        var heap = GridHeap()
        let goalCenter = SIMD2<Float>(Float(gi), Float(gj))
        func heuristic(_ i: Int, _ j: Int) -> Float { simd_distance(SIMD2(Float(i), Float(j)), goalCenter) * cell }

        g[startIndex] = 0
        heap.push(heuristic(si, sj), startIndex)
        let neighbours: [(Int, Int, Float)] = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                                               (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356)]
        while let current = heap.pop() {
            if closed[current] { continue }
            if current == goalIndex { break }
            closed[current] = true
            let ci = current % width, cj = current / width
            for (di, dj, len) in neighbours {
                let ni = ci + di, nj = cj + dj
                guard isWalkable(ni, nj) else { continue }
                // No diagonal corner cutting.
                if di != 0 && dj != 0 && (!isWalkable(ci + di, cj) || !isWalkable(ci, cj + dj)) { continue }
                let k = index(ni, nj)
                if closed[k] { continue }
                let tentative = g[current] + stepCost(len * cell, toCell: k)
                if tentative < g[k] {
                    g[k] = tentative
                    came[k] = Int32(current)
                    heap.push(tentative + heuristic(ni, nj), k)
                }
            }
        }
        guard came[goalIndex] >= 0 else { return nil }

        var cells: [Int] = [goalIndex]
        var node = goalIndex
        while node != startIndex {
            node = Int(came[node])
            cells.append(node)
        }
        cells.reverse()
        return simplify(cells: cells, start: start, goal: goal)
    }

    /// Greedy line-of-sight simplification that never trades away clearance: a shortcut is accepted only if
    /// every cell it crosses is at least as clear as the narrowest cell of the stretch it replaces
    /// (capped at `desiredClearance`).
    func simplify(cells: [Int], start: SIMD3<Float>, goal: SIMD3<Float>) -> [SIMD3<Float>] {
        let points = cells.map { center($0 % width, $0 / width) }
        var result: [SIMD3<Float>] = [start]
        var anchor = 0
        while anchor < points.count - 1 {
            var best = anchor + 1
            var minAlong = clearance[cells[anchor + 1]]
            var j = anchor + 2
            while j < points.count {
                minAlong = min(minAlong, clearance[cells[j]])
                let required = min(desiredClearance, minAlong) - cell * 0.75
                if lineIsClear(from: points[anchor], to: points[j], required: required) {
                    best = j
                } else if j - best > 40 {
                    break // far past the last visible cell; stop scanning
                }
                j += 1
            }
            if best < points.count - 1 { result.append(points[best]) }
            anchor = best
        }
        result.append(goal)
        return result
    }

    func lineIsClear(from a: SIMD3<Float>, to b: SIMD3<Float>, required: Float) -> Bool {
        let length = simd_distance(SIMD2(a.x, a.z), SIMD2(b.x, b.z))
        let steps = max(1, Int(length / (cell * 0.5)))
        for k in 0...steps {
            let p = a + (b - a) * (Float(k) / Float(steps))
            let (i, j) = cellOf(p)
            guard isWalkable(i, j), clearance[index(i, j)] >= required else { return false }
        }
        return true
    }
}

private struct GridHeap {
    private var items: [(Float, Int)] = []

    mutating func push(_ priority: Float, _ value: Int) {
        items.append((priority, value))
        var i = items.count - 1
        while i > 0 {
            let parent = (i - 1) / 2
            if items[parent].0 <= items[i].0 { break }
            items.swapAt(parent, i)
            i = parent
        }
    }

    mutating func pop() -> Int? {
        guard !items.isEmpty else { return nil }
        let top = items[0].1
        let last = items.removeLast()
        if !items.isEmpty {
            items[0] = last
            var i = 0
            while true {
                let l = 2 * i + 1, r = l + 1
                var m = i
                if l < items.count && items[l].0 < items[m].0 { m = l }
                if r < items.count && items[r].0 < items[m].0 { m = r }
                if m == i { break }
                items.swapAt(m, i)
                i = m
            }
        }
        return top
    }
}
