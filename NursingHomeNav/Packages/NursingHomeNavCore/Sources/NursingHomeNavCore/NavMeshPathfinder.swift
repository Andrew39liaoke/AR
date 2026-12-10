import Foundation
import simd

/// Detour-style pathfinding on the baked NavMesh polygons: A* over the polygon adjacency graph of the
/// main floor island, then the "simple stupid funnel" string-pulling pass.
///
/// The NavMesh is already eroded by the agent radius (≈0.30 m), so a path that stays inside its polygons
/// keeps that clearance from every wall and obstacle. On top of that, each portal (shared edge) is shrunk
/// by `cornerClearance`, so the route does not shave corners and door jambs either.
/// Runs on macOS too, so routes can be verified offline against a NavMesh exported from the device.
public struct NavMeshPathfinder: Sendable {
    struct Link: Sendable {
        let neighbor: Int
        let a: SIMD3<Float>
        let b: SIMD3<Float>
    }

    public let region: NavMeshWalkableRegion
    /// Extra distance kept from portal ends (corners, door jambs), capped at 35 % of the portal width.
    public var cornerClearance: Float
    let links: [[Link]]
    /// Quantized vertices on the NavMesh outline (walls, obstacles); only these portal ends get the inset,
    /// so interior polygon seams in open areas do not bend straight routes.
    let boundaryVertices: Set<SIMD3<Int32>>
    let edgeQuantizeScale: Float
    /// Clearance raster per main island (one per storey); when present, routes are searched on it so they
    /// stay in the middle of aisles and doorways (the polygon funnel below is the fallback).
    public let clearanceGrids: [Int: ClearanceGrid]
    /// Clearance raster of the primary main island.
    public var clearanceGrid: ClearanceGrid? { region.mainIslandID.flatMap { clearanceGrids[$0] } }

    public init(region: NavMeshWalkableRegion, cornerClearance: Float = 0.20, edgeQuantizeScale: Float = 25) {
        self.region = region
        self.cornerClearance = cornerClearance
        self.edgeQuantizeScale = edgeQuantizeScale
        var grids: [Int: ClearanceGrid] = [:]
        for island in region.mainIslandIDs {
            grids[island] = ClearanceGrid(region: region, island: island)
        }
        self.clearanceGrids = grids

        func quant(_ p: SIMD3<Float>) -> SIMD3<Int32> {
            SIMD3(Int32((p.x * edgeQuantizeScale).rounded()), Int32((p.y * edgeQuantizeScale).rounded()), Int32((p.z * edgeQuantizeScale).rounded()))
        }
        struct EdgeKey: Hashable { let a: SIMD3<Int32>; let b: SIMD3<Int32> }
        var owners: [EdgeKey: [(poly: Int, a: SIMD3<Float>, b: SIMD3<Float>)]] = [:]
        for (i, poly) in region.polygons.enumerated() {
            let count = poly.vertices.count
            for k in 0..<count {
                let pa = poly.vertices[k], pb = poly.vertices[(k + 1) % count]
                let qa = quant(pa), qb = quant(pb)
                guard qa != qb else { continue }
                let lexLess = qa.x != qb.x ? qa.x < qb.x : (qa.y != qb.y ? qa.y < qb.y : qa.z < qb.z)
                owners[lexLess ? EdgeKey(a: qa, b: qb) : EdgeKey(a: qb, b: qa), default: []].append((i, pa, pb))
            }
        }
        var boundary = Set<SIMD3<Int32>>()
        for (key, list) in owners where list.count == 1 {
            boundary.insert(key.a)
            boundary.insert(key.b)
        }
        self.boundaryVertices = boundary
        var links = [[Link]](repeating: [], count: region.polygons.count)
        for list in owners.values where list.count >= 2 {
            for x in list {
                for y in list where y.poly != x.poly {
                    links[x.poly].append(Link(neighbor: y.poly, a: x.a, b: x.b))
                }
            }
        }
        self.links = links
    }

    /// Route between two map-space points, both snapped onto the main floor island. `nil` when either end
    /// cannot be snapped or no polygon chain connects them.
    public func findPath(
        from start: SIMD3<Float>,
        to goal: SIMD3<Float>,
        startSnapHorizontal: Float = 2.0,
        startSnapVertical: Float = 1.0,
        goalSnapHorizontal: Float = 1.6,
        goalSnapVertical: Float = 0.85
    ) -> [SIMD3<Float>]? {
        guard let s = region.nearestPoint(to: start, kinds: [.main], maxHorizontalDistance: startSnapHorizontal, maxVerticalDistance: startSnapVertical),
              let g = region.nearestPoint(to: goal, kinds: [.main], maxHorizontalDistance: goalSnapHorizontal, maxVerticalDistance: goalSnapVertical)
        else { return nil }
        // Different main islands (e.g. two storeys whose stairs are not joined in the NavMesh): no route
        // until an off-mesh stair link connects them.
        guard s.island == g.island else { return nil }
        if let grid = clearanceGrids[s.island], let path = grid.findPath(from: s.point, to: g.point), path.count >= 2 {
            return path
        }
        if s.polygon == g.polygon { return [s.point, g.point] }
        guard let corridor = polygonCorridor(from: s.polygon, startPoint: s.point, to: g.polygon, goalPoint: g.point) else { return nil }
        return shortcut(stringPull(corridor: corridor, start: s.point, goal: g.point))
    }

    // MARK: - Shortcut smoothing

    /// The polygon chain from A* is not always the one the straightest route would use, which leaves
    /// needless corners. Greedily drop corners whose bypass stays on the main floor with a side margin.
    func shortcut(_ path: [SIMD3<Float>]) -> [SIMD3<Float>] {
        guard path.count > 2 else { return path }
        var result = [path[0]]
        var i = 0
        while i < path.count - 1 {
            var j = path.count - 1
            while j > i + 1 && !isClear(from: path[i], to: path[j]) { j -= 1 }
            result.append(path[j])
            i = j
        }
        return result
    }

    /// Segment and two parallel lines `sideMargin` to either side lie on main-island polygons.
    func isClear(from a: SIMD3<Float>, to b: SIMD3<Float>, sideMargin: Float = 0.12) -> Bool {
        let flat = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
        let length = simd_length(flat)
        guard length > 1e-4 else { return true }
        let side = SIMD3<Float>(-flat.z, 0, flat.x) / length * sideMargin
        let steps = max(1, Int(length / 0.05))
        for k in 0...steps {
            let p = a + (b - a) * (Float(k) / Float(steps))
            for offset in [SIMD3<Float>.zero, side, -side] {
                guard region.nearestPoint(to: p + offset, kinds: [.main], maxHorizontalDistance: 0.02, maxVerticalDistance: 0.5) != nil else {
                    return false
                }
            }
        }
        return true
    }

    // MARK: - A* over polygons

    /// Polygon chain plus the shared edge used to step from each polygon to the next.
    struct Corridor {
        var polygons: [Int]
        var portals: [(a: SIMD3<Float>, b: SIMD3<Float>)]
        /// Polygons A* closed before reaching the goal (search effort, for tests and diagnostics).
        var expandedPolygons = 0
    }

    func polygonCorridor(from startPoly: Int, startPoint: SIMD3<Float>, to goalPoly: Int, goalPoint: SIMD3<Float>) -> Corridor? {
        let n = region.polygons.count
        var gScore = [Float](repeating: .greatestFiniteMagnitude, count: n)
        var entry = [SIMD3<Float>](repeating: .zero, count: n)
        var cameFrom = [Int](repeating: -1, count: n)
        var cameVia = [Int](repeating: -1, count: n)
        var closed = [Bool](repeating: false, count: n)
        var heap = MinHeap()
        var expanded = 0

        gScore[startPoly] = 0
        entry[startPoly] = startPoint
        heap.push(simd_distance(startPoint, goalPoint), startPoly)

        while let current = heap.pop() {
            if closed[current] { continue }
            if current == goalPoly { break }
            closed[current] = true
            expanded += 1
            for (linkIndex, link) in links[current].enumerated() where !closed[link.neighbor] {
                let mid = (link.a + link.b) * 0.5
                // Cost to reach the next polygon's portal midpoint; the goal polygon also pays the last leg.
                var tentative = gScore[current] + simd_distance(entry[current], mid)
                if link.neighbor == goalPoly { tentative += simd_distance(mid, goalPoint) }
                if tentative < gScore[link.neighbor] {
                    gScore[link.neighbor] = tentative
                    entry[link.neighbor] = mid
                    cameFrom[link.neighbor] = current
                    cameVia[link.neighbor] = linkIndex
                    // f = g + h. The goal polygon's g already includes the last leg, so its h is 0.
                    let h: Float = link.neighbor == goalPoly ? 0 : simd_distance(mid, goalPoint)
                    heap.push(tentative + h, link.neighbor)
                }
            }
        }
        guard cameFrom[goalPoly] >= 0 else { return nil }

        var polys: [Int] = [goalPoly]
        var portals: [(SIMD3<Float>, SIMD3<Float>)] = []
        var node = goalPoly
        while node != startPoly {
            let prev = cameFrom[node]
            let link = links[prev][cameVia[node]]
            portals.append((link.a, link.b))
            polys.append(prev)
            node = prev
        }
        return Corridor(polygons: polys.reversed(), portals: portals.reversed(), expandedPolygons: expanded)
    }

    // MARK: - Funnel

    func isBoundary(_ p: SIMD3<Float>) -> Bool {
        boundaryVertices.contains(SIMD3(Int32((p.x * edgeQuantizeScale).rounded()), Int32((p.y * edgeQuantizeScale).rounded()), Int32((p.z * edgeQuantizeScale).rounded())))
    }

    /// Positive when `p` is to the left of the ray `a → b` seen from above (+Y).
    static func leftness(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ p: SIMD3<Float>) -> Float {
        let d = b - a, e = p - a
        return d.z * e.x - d.x * e.z
    }

    static func same(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> Bool {
        abs(a.x - b.x) < 1e-5 && abs(a.z - b.z) < 1e-5
    }

    func stringPull(corridor: Corridor, start: SIMD3<Float>, goal: SIMD3<Float>) -> [SIMD3<Float>] {
        // Orient each portal as (left, right) for the direction of travel and pull its ends inwards.
        var lefts: [SIMD3<Float>] = [start]
        var rights: [SIMD3<Float>] = [start]
        for (k, portal) in corridor.portals.enumerated() {
            let from = region.polygons[corridor.polygons[k]].centroid
            let to = region.polygons[corridor.polygons[k + 1]].centroid
            let mid = (portal.a + portal.b) * 0.5
            var travel = to - from
            if simd_length(SIMD2(travel.x, travel.z)) < 1e-4 { travel = mid - from }
            let aIsLeft = Self.leftness(mid - travel, mid, portal.a) > 0
            var left = aIsLeft ? portal.a : portal.b
            var right = aIsLeft ? portal.b : portal.a
            let width = simd_distance(SIMD2(left.x, left.z), SIMD2(right.x, right.z))
            let inset = min(cornerClearance, width * 0.35)
            if width > 1e-4 {
                let dir = (right - left) / width
                if isBoundary(left) { left += dir * inset }
                if isBoundary(right) { right -= dir * inset }
            }
            lefts.append(left)
            rights.append(right)
        }
        lefts.append(goal)
        rights.append(goal)

        var path: [SIMD3<Float>] = [start]
        var apex = start, left = lefts[0], right = rights[0]
        var apexIndex = 0, leftIndex = 0, rightIndex = 0
        var i = 1
        while i < lefts.count {
            let l = lefts[i], r = rights[i]

            // Tighten the right side.
            if Self.leftness(apex, right, r) >= 0 {
                if Self.same(apex, right) || Self.leftness(apex, left, r) < 0 {
                    right = r
                    rightIndex = i
                } else {
                    // Right crossed over left: the left point becomes a corner of the path.
                    if !Self.same(path.last!, left) { path.append(left) }
                    apex = left
                    apexIndex = leftIndex
                    left = apex; right = apex
                    leftIndex = apexIndex; rightIndex = apexIndex
                    i = apexIndex + 1
                    continue
                }
            }

            // Tighten the left side.
            if Self.leftness(apex, left, l) <= 0 {
                if Self.same(apex, left) || Self.leftness(apex, right, l) > 0 {
                    left = l
                    leftIndex = i
                } else {
                    if !Self.same(path.last!, right) { path.append(right) }
                    apex = right
                    apexIndex = rightIndex
                    left = apex; right = apex
                    leftIndex = apexIndex; rightIndex = apexIndex
                    i = apexIndex + 1
                    continue
                }
            }
            i += 1
        }
        if !Self.same(path.last!, goal) { path.append(goal) }

        // Put every corner on the floor (portal ends carry polygon vertex heights).
        return path.map { p in
            region.nearestPoint(to: p, kinds: [.main], maxHorizontalDistance: 0.3, maxVerticalDistance: 0.6).map { SIMD3(p.x, $0.point.y, p.z) } ?? p
        }
    }
}

/// Small binary min-heap of (priority, polygon index).
private struct MinHeap {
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
