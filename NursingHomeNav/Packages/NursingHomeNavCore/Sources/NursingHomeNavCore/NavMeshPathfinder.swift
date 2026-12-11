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

    /// A floor connection whose two ends snapped onto two different main islands (one per storey).
    struct Bridge: Sendable {
        let connection: FloorConnection
        let lower: NavMeshWalkableRegion.Snap
        let upper: NavMeshWalkableRegion.Snap
        /// Walking line bottom → top, simplified so landings become clear corners for turn prompts.
        let path: [SIMD3<Float>]
    }
    /// Stairs (later elevators) that join main islands; routes between storeys go through them.
    let bridges: [Bridge]
    /// Floor connections usable for routing (both ends on different main islands).
    public var bridgeCount: Int { bridges.count }
    /// Cost of walking a metre of stairs relative to a metre of flat floor: routes avoid stairs unless they
    /// save this much distance (elderly users; an elevator, once mapped, will be preferred).
    public var stairsCostFactor: Float = 3

    public init(
        region: NavMeshWalkableRegion,
        connections: [FloorConnection] = [],
        cornerClearance: Float = 0.20,
        edgeQuantizeScale: Float = 25
    ) {
        self.region = region
        self.cornerClearance = cornerClearance
        self.edgeQuantizeScale = edgeQuantizeScale
        self.bridges = connections.compactMap { c in
            guard let (lower, upper) = region.bridgeEnds(of: c) else { return nil }
            return Bridge(connection: c, lower: lower, upper: upper, path: Self.simplify(c.path, tolerance: 0.15))
        }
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
        if s.island == g.island { return pathOnIsland(from: s, to: g) }
        // Different main islands (two storeys whose stairs are not joined in the NavMesh): go via stairs.
        return routeAcrossFloors(from: s, to: g)?.points
    }

    /// One floor change on a route.
    public struct FloorChange: Sendable, Equatable {
        public let connectionID: UUID
        public let kind: FloorConnection.Kind
        public let fromFloorID: Int
        public let toFloorID: Int
        /// The stairs run from `points[startIndex]` to `points[endIndex]` of the route.
        public let startIndex: Int
        public let endIndex: Int
        public var isUp: Bool { toFloorID > fromFloorID }
    }

    public struct Route: Sendable {
        public let points: [SIMD3<Float>]
        public let floorChanges: [FloorChange]
    }

    /// Like `findPath`, also telling where the route changes floor.
    public func findRoute(
        from start: SIMD3<Float>,
        to goal: SIMD3<Float>,
        startSnapHorizontal: Float = 2.0,
        startSnapVertical: Float = 1.0,
        goalSnapHorizontal: Float = 1.6,
        goalSnapVertical: Float = 0.85
    ) -> Route? {
        guard let s = region.nearestPoint(to: start, kinds: [.main], maxHorizontalDistance: startSnapHorizontal, maxVerticalDistance: startSnapVertical),
              let g = region.nearestPoint(to: goal, kinds: [.main], maxHorizontalDistance: goalSnapHorizontal, maxVerticalDistance: goalSnapVertical)
        else { return nil }
        if s.island == g.island { return pathOnIsland(from: s, to: g).map { Route(points: $0, floorChanges: []) } }
        return routeAcrossFloors(from: s, to: g)
    }

    /// Route between two snapped points of the same main island.
    func pathOnIsland(from s: NavMeshWalkableRegion.Snap, to g: NavMeshWalkableRegion.Snap) -> [SIMD3<Float>]? {
        if let grid = clearanceGrids[s.island], let path = grid.findPath(from: s.point, to: g.point), path.count >= 2 {
            return path
        }
        if s.polygon == g.polygon { return [s.point, g.point] }
        guard let corridor = polygonCorridor(from: s.polygon, startPoint: s.point, to: g.polygon, goalPoint: g.point) else { return nil }
        return shortcut(stringPull(corridor: corridor, start: s.point, goal: g.point))
    }

    // MARK: - Floor connections

    /// Dijkstra over {start, goal, both ends of every bridge}: legs on one island are routed with
    /// `pathOnIsland` (lazily, memoised), bridges cost their walking length × `stairsCostFactor`.
    func routeAcrossFloors(from s: NavMeshWalkableRegion.Snap, to g: NavMeshWalkableRegion.Snap) -> Route? {
        guard !bridges.isEmpty else { return nil }
        // Node 0 = start, 1 = goal, 2 + 2k = bridge k lower end, 3 + 2k = upper end.
        var nodes = [s, g]
        for b in bridges { nodes += [b.lower, b.upper] }
        var legCache: [Int: [SIMD3<Float>]?] = [:]
        func leg(_ a: Int, _ b: Int) -> [SIMD3<Float>]? {
            let key = a * nodes.count + b
            if let cached = legCache[key] { return cached }
            let path = pathOnIsland(from: nodes[a], to: nodes[b])
            legCache[key] = .some(path)
            return path
        }
        func length(_ p: [SIMD3<Float>]) -> Float { zip(p, p.dropFirst()).reduce(0) { $0 + simd_distance($1.0, $1.1) } }

        enum Edge { case walk, bridge(Int, up: Bool) }
        var dist = [Float](repeating: .greatestFiniteMagnitude, count: nodes.count)
        var previous = [(node: Int, edge: Edge)?](repeating: nil, count: nodes.count)
        var done = Set<Int>()
        dist[0] = 0
        while let u = (0..<nodes.count).filter({ !done.contains($0) && dist[$0] < .greatestFiniteMagnitude }).min(by: { dist[$0] < dist[$1] }) {
            if u == 1 { break }
            done.insert(u)
            var edges: [(Int, Float, Edge)] = []
            for v in 0..<nodes.count where v != u && v != 0 && !done.contains(v) && nodes[v].island == nodes[u].island {
                if let p = leg(u, v) { edges.append((v, length(p), .walk)) }
            }
            if u >= 2 {
                let k = (u - 2) / 2
                let isLower = (u - 2) % 2 == 0
                let other = isLower ? u + 1 : u - 1
                edges.append((other, bridges[k].connection.length * stairsCostFactor, .bridge(k, up: isLower)))
            }
            for (v, cost, edge) in edges where dist[u] + cost < dist[v] {
                dist[v] = dist[u] + cost
                previous[v] = (u, edge)
            }
        }
        guard dist[1] < .greatestFiniteMagnitude else { return nil }

        var hops: [(from: Int, to: Int, edge: Edge)] = []
        var v = 1
        while let p = previous[v] {
            hops.insert((p.node, v, p.edge), at: 0)
            v = p.node
        }
        var points: [SIMD3<Float>] = []
        var changes: [FloorChange] = []
        func append(_ segment: [SIMD3<Float>]) {
            for q in segment {
                if let last = points.last, simd_distance(last, q) < 0.05 { continue }
                points.append(q)
            }
        }
        /// At a walk ↔ stairs junction the NavMesh snap and the stairs end are two takes on the same spot
        /// (the snap may sit on the lowest steps): keep only the stairs' own point.
        func joinStairs(_ stairsEnd: SIMD3<Float>) {
            if let last = points.last,
               simd_distance(SIMD2(last.x, last.z), SIMD2(stairsEnd.x, stairsEnd.z)) < 0.8,
               abs(last.y - stairsEnd.y) < 0.5 {
                points.removeLast()
            }
        }
        var afterStairs = false
        for hop in hops {
            switch hop.edge {
            case .walk:
                guard var p = leg(hop.from, hop.to) else { return nil }
                if afterStairs, let last = points.last, let first = p.first,
                   simd_distance(SIMD2(last.x, last.z), SIMD2(first.x, first.z)) < 0.8, abs(last.y - first.y) < 0.5 {
                    p.removeFirst()
                }
                append(p)
                afterStairs = false
            case .bridge(let k, let up):
                let b = bridges[k]
                let line = up ? b.path : Array(b.path.reversed())
                joinStairs(line[0])
                let before = points.count
                let startIndex = before > 0 && simd_distance(points[before - 1], line[0]) < 0.05 ? before - 1 : before
                append(line)
                afterStairs = true
                changes.append(FloorChange(
                    connectionID: b.connection.id,
                    kind: b.connection.kind,
                    fromFloorID: up ? b.connection.lowerFloorID : b.connection.upperFloorID,
                    toFloorID: up ? b.connection.upperFloorID : b.connection.lowerFloorID,
                    startIndex: startIndex,
                    endIndex: points.count - 1
                ))
            }
        }
        return points.count >= 2 ? Route(points: points, floorChanges: changes) : nil
    }

    /// Douglas–Peucker in 3D.
    static func simplify(_ points: [SIMD3<Float>], tolerance: Float) -> [SIMD3<Float>] {
        guard points.count > 2 else { return points }
        var keep = [Bool](repeating: false, count: points.count)
        keep[0] = true
        keep[points.count - 1] = true
        var stack = [(0, points.count - 1)]
        while let (a, b) = stack.popLast() {
            guard b > a + 1 else { continue }
            let ab = points[b] - points[a]
            let lenSq = max(simd_length_squared(ab), 1e-8)
            var worst = a, worstDistance: Float = 0
            for i in (a + 1)..<b {
                let t = simd_clamp(simd_dot(points[i] - points[a], ab) / lenSq, 0, 1)
                let d = simd_distance(points[i], points[a] + ab * t)
                if d > worstDistance { worstDistance = d; worst = i }
            }
            if worstDistance > tolerance {
                keep[worst] = true
                stack.append((a, worst))
                stack.append((worst, b))
            }
        }
        return points.indices.filter { keep[$0] }.map { points[$0] }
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

public extension NavMeshWalkableRegion {
    /// Both ends of a floor connection snapped onto main islands, when they land on two different ones
    /// (stairs that the NavMesh itself already joins need no bridge).
    func bridgeEnds(of connection: FloorConnection) -> (lower: Snap, upper: Snap)? {
        guard let lower = nearestPoint(to: connection.bottom, kinds: [.main], maxHorizontalDistance: 1.5, maxVerticalDistance: 0.6),
              let upper = nearestPoint(to: connection.top, kinds: [.main], maxHorizontalDistance: 1.5, maxVerticalDistance: 0.6),
              lower.island != upper.island else { return nil }
        return (lower, upper)
    }

    /// Main islands reachable from `island` on foot, crossing floors over `connections`.
    func islandsReachable(from island: Int, via connections: [FloorConnection]) -> Set<Int> {
        let pairs = connections.compactMap { bridgeEnds(of: $0).map { ($0.lower.island, $0.upper.island) } }
        var reached: Set<Int> = [island]
        var frontier = [island]
        while let i = frontier.popLast() {
            for (a, b) in pairs {
                for (from, to) in [(a, b), (b, a)] where from == i && reached.insert(to).inserted { frontier.append(to) }
            }
        }
        return reached
    }
}
