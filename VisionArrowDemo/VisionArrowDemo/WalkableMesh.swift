import Foundation
import simd

struct WalkableTriangle: Sendable {
    let a: SIMD3<Float>
    let b: SIMD3<Float>
    let c: SIMD3<Float>
    let normal: SIMD3<Float>

    init?(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ c: SIMD3<Float>,
          outwardNormal: SIMD3<Float>? = nil) {
        let cross = simd_cross(b - a, c - a)
        let length = simd_length(cross)
        guard length.isFinite, length > 0.000001 else { return nil }
        var normal = cross / length
        if let outwardNormal, simd_dot(normal, outwardNormal) < 0 { normal = -normal }
        // Accept up to ~49 deg slopes so TSDF-smoothed stair flights remain indexable while rejecting vertical risers.
        guard normal.y >= 0.65 else { return nil }
        self.a = a
        self.b = b
        self.c = c
        self.normal = normal
    }

    func contact(at point: SIMD2<Float>, radius: Float) -> (height: Float, distance: Float)? {
        let x = SIMD2(a.x, a.z), y = SIMD2(b.x, b.z), z = SIMD2(c.x, c.z)
        let u = y - x, v = z - x, p = point - x
        let determinant = u.x * v.y - u.y * v.x
        guard abs(determinant) > 0.000001 else { return nil }
        let bWeight = (p.x * v.y - p.y * v.x) / determinant
        let cWeight = (u.x * p.y - u.y * p.x) / determinant
        if bWeight >= -0.00001, cWeight >= -0.00001, bWeight + cWeight <= 1.00001 {
            return (a.y + bWeight * (b.y - a.y) + cWeight * (c.y - a.y), 0)
        }
        var nearest: (height: Float, distance: Float)?
        for (first, second) in [(a, b), (b, c), (c, a)] {
            let start = SIMD2(first.x, first.z), end = SIMD2(second.x, second.z)
            let edge = end - start
            let edgeLengthSq = simd_length_squared(edge)
            guard edgeLengthSq > 0.0000001 else { continue }
            let fraction = min(max(simd_dot(point - start, edge) / edgeLengthSq, 0), 1)
            let distance = simd_distance(point, start + edge * fraction)
            if distance <= radius, nearest.map({ distance < $0.distance }) ?? true {
                nearest = (first.y + fraction * (second.y - first.y), distance)
            }
        }
        return nearest
    }
}

struct MeshPatchChunk: Sendable {
    let id: UUID
    let center: SIMD3<Float>
    let minBounds: SIMD3<Float>
    let maxBounds: SIMD3<Float>
    let triangles: [WalkableTriangle]

    init(id: UUID, center: SIMD3<Float>? = nil, triangles: [WalkableTriangle]) {
        self.id = id
        self.triangles = triangles
        if let first = triangles.first {
            var low = simd_min(first.a, simd_min(first.b, first.c))
            var high = simd_max(first.a, simd_max(first.b, first.c))
            for triangle in triangles.dropFirst() {
                low = simd_min(low, simd_min(triangle.a, simd_min(triangle.b, triangle.c)))
                high = simd_max(high, simd_max(triangle.a, simd_max(triangle.b, triangle.c)))
            }
            self.minBounds = low
            self.maxBounds = high
            self.center = (low + high) * 0.5
        } else {
            let fallback = center ?? .zero
            self.minBounds = fallback
            self.maxBounds = fallback
            self.center = fallback
        }
    }

    func horizontalDistanceToBounds(from point: SIMD3<Float>) -> Float {
        let dx = max(max(minBounds.x - point.x, 0), point.x - maxBounds.x)
        let dz = max(max(minBounds.z - point.z, 0), point.z - maxBounds.z)
        return hypot(dx, dz)
    }
}

struct StairDiagnostics: Equatable, Codable {
    var stepArrows = 0
    var slopeArrows = 0
    var stairPlaneArrows = 0
    var rejectNoHit = 0
    var rejectHeight = 0
    var rejectNormal = 0
}

struct WalkableMeshIndex {
    struct Surface {
        let height: Float
        let normal: SIMD3<Float>
    }

    enum SurfaceLookup {
        case hit(Surface)
        case noHit
        case heightRejected

        var surface: Surface? {
            if case .hit(let value) = self { return value }
            return nil
        }

        var isHeightRejected: Bool {
            if case .heightRejected = self { return true }
            return false
        }
    }

    private typealias Cell = SIMD2<Int>
    private struct Patch {
        let center: SIMD3<Float>
        let minBounds: SIMD3<Float>
        let maxBounds: SIMD3<Float>
        let cells: [Cell]
        let count: Int

        func horizontalDistanceToBounds(from point: SIMD3<Float>) -> Float {
            let dx = max(max(minBounds.x - point.x, 0), point.x - maxBounds.x)
            let dz = max(max(minBounds.z - point.z, 0), point.z - maxBounds.z)
            return hypot(dx, dz)
        }

        func intersectsHorizontal(minX: Float, maxX: Float, minZ: Float, maxZ: Float) -> Bool {
            maxBounds.x >= minX && minBounds.x <= maxX && maxBounds.z >= minZ && minBounds.z <= maxZ
        }
    }
    private var patches: [UUID: Patch] = [:]
    private var cells: [Cell: [UUID: [WalkableTriangle]]] = [:]
    private(set) var triangleCount = 0
    var patchCount: Int { patches.count }

    mutating func update(_ id: UUID, with chunk: MeshPatchChunk?) {
        if let previous = patches.removeValue(forKey: id) {
            for cell in previous.cells {
                cells[cell]?[id] = nil
                if cells[cell]?.isEmpty == true { cells[cell] = nil }
            }
            triangleCount -= previous.count
        }
        guard let chunk, !chunk.triangles.isEmpty else { return }
        var buckets: [Cell: [WalkableTriangle]] = [:]
        var count = 0
        for triangle in chunk.triangles {
            let x = [triangle.a.x, triangle.b.x, triangle.c.x]
            let z = [triangle.a.z, triangle.b.z, triangle.c.z]
            guard let low = cell(x.min() ?? 0, z.min() ?? 0),
                  let high = cell(x.max() ?? 0, z.max() ?? 0),
                  high.x - low.x <= 64, high.y - low.y <= 64 else { continue }
            for i in low.x...high.x {
                for j in low.y...high.y { buckets[Cell(i, j), default: []].append(triangle) }
            }
            count += 1
        }
        guard count > 0 else { return }
        for (cell, triangles) in buckets { cells[cell, default: [:]][id] = triangles }
        patches[id] = Patch(center: chunk.center, minBounds: chunk.minBounds, maxBounds: chunk.maxBounds,
                            cells: Array(buckets.keys), count: count)
        triangleCount += count
    }

    mutating func prune(around position: SIMD3<Float>, keeping routePoints: [SIMD3<Float>] = [],
                        maxDistance: Float = 18) {
        var routeBox: (minX: Float, maxX: Float, minZ: Float, maxZ: Float)?
        if let first = routePoints.first {
            var minX = first.x, maxX = first.x, minZ = first.z, maxZ = first.z
            for point in routePoints.dropFirst() {
                minX = min(minX, point.x); maxX = max(maxX, point.x)
                minZ = min(minZ, point.z); maxZ = max(maxZ, point.z)
            }
            routeBox = (minX - 3, maxX + 3, minZ - 3, maxZ + 3)
        }
        let distant = patches.filter { _, patch in
            guard patch.horizontalDistanceToBounds(from: position) > maxDistance else { return false }
            if let box = routeBox,
               patch.intersectsHorizontal(minX: box.minX, maxX: box.maxX, minZ: box.minZ, maxZ: box.maxZ) {
                return false
            }
            return true
        }.keys
        for id in distant { update(id, with: nil) }
    }

    func lookup(at point: SIMD3<Float>, eyeHeight: Float, radius: Float = 0.045,
                heightTolerance: Float = 0.45, heightRange: ClosedRange<Float>? = nil,
                preferredNormalY: Float? = nil) -> SurfaceLookup {
        guard let low = cell(point.x - radius, point.z - radius),
              let high = cell(point.x + radius, point.z + radius) else { return .noHit }
        let position = SIMD2(point.x, point.z)
        let expected = point.y - eyeHeight
        let clearanceRange: ClosedRange<Float> = heightRange == nil ? (0.45...2.40) : (0.40...2.60)
        var hadContact = false
        var hits: [(surface: Surface, distance: Float)] = []
        for x in low.x...high.x {
            for z in low.y...high.y {
                guard let bucket = cells[Cell(x, z)] else { continue }
                for triangles in bucket.values {
                    for triangle in triangles {
                        // Count a triangle only once when the query reaches several cells.
                        if low != high, let origin = cell(min(triangle.a.x, triangle.b.x, triangle.c.x),
                                                          min(triangle.a.z, triangle.b.z, triangle.c.z)),
                           x != max(low.x, origin.x) || z != max(low.y, origin.y) { continue }
                        guard let contact = triangle.contact(at: position, radius: radius) else { continue }
                        hadContact = true
                        guard clearanceRange.contains(point.y - contact.height),
                              heightRange.map({ $0.contains(contact.height) }) ?? true,
                              abs(contact.height - expected) <= heightTolerance else { continue }
                        hits.append((Surface(height: contact.height, normal: triangle.normal), contact.distance))
                    }
                }
            }
        }
        guard let distance = hits.map(\.distance).min() else { return hadContact ? .heightRejected : .noHit }
        let nearest = hits.filter { $0.distance <= distance + 0.001 }.map(\.surface)
        guard let representative = nearest.min(by: {
            abs($0.height - expected) < abs($1.height - expected)
        }) else { return .noHit }
        let rawLayer = nearest.filter { abs($0.height - representative.height) <= 0.10 }
        let layer: [Surface]
        if let preferredNormalY {
            let flat = rawLayer.filter { $0.normal.y >= preferredNormalY }
            layer = (flat.isEmpty ? rawLayer : flat).sorted { $0.height < $1.height }
        } else {
            layer = rawLayer.sorted { $0.height < $1.height }
        }
        let normal = layer.reduce(SIMD3<Float>.zero) { $0 + $1.normal }
        let normalized = simd_length(normal) > 0.001 ? simd_normalize(normal) : SIMD3<Float>(0, 1, 0)
        return .hit(Surface(height: (layer[(layer.count - 1) / 2].height + layer[layer.count / 2].height) / 2,
                            normal: normalized))
    }

    func surface(at point: SIMD3<Float>, eyeHeight: Float, radius: Float = 0.045,
                 heightTolerance: Float = 0.45, heightRange: ClosedRange<Float>? = nil,
                 preferredNormalY: Float? = nil) -> Surface? {
        lookup(at: point, eyeHeight: eyeHeight, radius: radius, heightTolerance: heightTolerance,
               heightRange: heightRange, preferredNormalY: preferredNormalY).surface
    }

    private func cell(_ x: Float, _ z: Float) -> Cell? {
        guard abs(x) < 100_000, abs(z) < 100_000 else { return nil }
        return Cell(Int(floor(x * 2)), Int(floor(z * 2)))
    }
}

extension RouteLayout {
    struct StairProfile {
        private struct Sample {
            let index: Int
            let surface: WalkableMeshIndex.Surface
            let source: GroundMatch.Source
        }

        let arrows: [ArrowPlacement]
        let missing: Int
        let diagnostics: StairDiagnostics

        init(ground: SegmentGround, mesh: WalkableMeshIndex, lower: Float, upper: Float,
             clearance: Float, active: Bool) {
            let scope = ground.scope
            let direction = simd_normalize(SIMD3(scope.b.x - scope.a.x, 0, scope.b.z - scope.a.z))
            let side = SIMD3<Float>(-direction.z, 0, direction.x)
            let spacing: Float = 0.04
            let treadNormalThreshold: Float = 0.90
            let eyeHeight = ground.expectedEyeHeight ?? 1.60
            let heightRange = ground.verticalHeightRange
            let heightTolerance = ground.verticalHeightTolerance
            // A waypoint can lie at a tread edge. Keep those samples when calculating its center.
            let first = max(0, Int(ceil((lower - 0.60) / spacing)))
            let last = Int(floor(min(scope.length, upper + 0.60) / spacing))
            guard first <= last else { arrows = []; missing = 0; diagnostics = StairDiagnostics(); return }

            let minStairSpan = max(0.50, abs(scope.b.y - scope.a.y) / 0.72)
            let maxBufferSpan = max(0.65, scope.length - minStairSpan)
            let startBufferEnd = ground.contiguousFlatBufferEnd(fromStart: true, maxSpan: maxBufferSpan, spacing: spacing)
            let endBufferStart = ground.contiguousFlatBufferEnd(fromStart: false, maxSpan: maxBufferSpan, spacing: spacing)

            var stats = StairDiagnostics()
            var plateaus: [[Sample]] = []
            var current: [Sample] = []
            for index in first...last {
                let distance = Float(index) * spacing
                let point = scope.point(at: distance)
                let centerLookup = mesh.lookup(at: point, eyeHeight: eyeHeight,
                                               heightTolerance: heightTolerance, heightRange: heightRange,
                                               preferredNormalY: treadNormalThreshold)
                let centerSurface = centerLookup.surface
                var horizontalMesh: WalkableMeshIndex.Surface?
                if let centerSurface, centerSurface.normal.y >= treadNormalThreshold {
                    horizontalMesh = centerSurface
                } else {
                    let sides = [-Float(0.08), Float(0.08)].compactMap { offset -> WalkableMeshIndex.Surface? in
                        guard let hit = mesh.surface(at: point + side * offset, eyeHeight: eyeHeight,
                                                     heightTolerance: heightTolerance, heightRange: heightRange,
                                                     preferredNormalY: treadNormalThreshold),
                              hit.normal.y >= treadNormalThreshold else { return nil }
                        return hit
                    }
                    if sides.count == 2, abs(sides[0].height - sides[1].height) <= 0.045 {
                        let normal = simd_normalize(sides[0].normal + sides[1].normal)
                        horizontalMesh = WalkableMeshIndex.Surface(height: (sides[0].height + sides[1].height) / 2,
                                                                   normal: normal)
                    }
                }

                let sampleSurface: WalkableMeshIndex.Surface?
                let sampleSource: GroundMatch.Source
                if let horizontalMesh {
                    sampleSurface = horizontalMesh
                    sampleSource = .mesh
                } else if let stairPlane = ground.stairPlaneSurface(at: point, direction: direction,
                                                                    heightRange: heightRange) {
                    sampleSurface = stairPlane
                    sampleSource = .stairPlane
                } else if let buffer = ground.bufferPlatformSurface(at: point, distance: distance,
                                                                    startBufferEnd: startBufferEnd,
                                                                    endBufferStart: endBufferStart),
                          centerSurface.map({ abs($0.height - buffer.height) <= 0.08 }) ?? true {
                    sampleSurface = buffer
                    sampleSource = .detected
                } else {
                    sampleSurface = nil
                    sampleSource = .mesh
                }

                guard let surface = sampleSurface else {
                    if (lower...upper).contains(distance) {
                        if centerSurface != nil { stats.rejectNormal += 1 }
                        else if centerLookup.isHeightRejected { stats.rejectHeight += 1 }
                        else { stats.rejectNoHit += 1 }
                    }
                    continue
                }

                if let previous = current.last, let leading = current.first,
                   index - previous.index > 2 || abs(surface.height - leading.surface.height) > 0.045 {
                    plateaus.append(current)
                    current = []
                }
                current.append(Sample(index: index, surface: surface, source: sampleSource))
            }
            if !current.isEmpty { plateaus.append(current) }

            var placed: [(distance: Float, arrow: ArrowPlacement)] = []
            var observed: [ClosedRange<Float>] = []
            for samples in plateaus where samples.count >= 3 {
                let start = Float(samples[0].index) * spacing
                let end = Float(samples[samples.count - 1].index) * spacing
                guard end >= lower, start <= upper else { continue }
                observed.append(max(start, lower)...min(end, upper))
                let heights = samples.map { $0.surface.height }.sorted()
                let height = heights[heights.count / 2]
                let isStep = end - start <= 0.54
                let distances: [Float]
                if isStep {
                    distances = [(start + end) / 2]
                } else {
                    let firstStation = ceil((start + 0.12 - 0.25) / 0.50) * 0.50 + 0.25
                    distances = Array(stride(from: firstStation, through: end - 0.12, by: 0.50))
                }
                let source: GroundMatch.Source
                if samples.contains(where: { $0.source == .mesh }) { source = .mesh }
                else if samples.contains(where: { $0.source == .stairPlane }) { source = .stairPlane }
                else { source = .detected }
                for distance in distances where (lower...upper).contains(distance) {
                    let point = scope.point(at: distance)
                    let id = Int((distance / spacing).rounded())
                    let scale: Float = isStep ? min(0.72, (end - start + spacing) / 0.24) : 1
                    placed.append((distance, ArrowPlacement(id: "\(scope.startID)-\(scope.endID)-step-\(id)",
                        segment: scope.index, position: [point.x, height + clearance, point.z],
                        direction: direction, isActive: active,
                        ground: GroundMatch(height: height, source: source), scale: scale,
                        style: isStep ? .stairs : .straight)))
                    if isStep && (source == .mesh || source == .stairPlane) { stats.stepArrows += 1 }
                    if source == .stairPlane { stats.stairPlaneArrows += 1 }
                }
            }

            // L2: Fill gaps where TSDF reconstructed a smooth sloped flight instead of discrete flat treads.
            var gaps: [ClosedRange<Float>] = []
            var cursor = lower
            for interval in observed.sorted(by: { $0.lowerBound < $1.lowerBound }) {
                if interval.lowerBound - cursor >= 0.45 { gaps.append(cursor...interval.lowerBound) }
                cursor = max(cursor, interval.upperBound)
            }
            if upper - cursor >= 0.45 { gaps.append(cursor...upper) }

            let l1Distances = placed.map(\.distance)
            for gap in gaps {
                let firstStation = ceil((gap.lowerBound + 0.18 - 0.25) / 0.50) * 0.50 + 0.25
                var stations = Array(stride(from: firstStation, through: gap.upperBound - 0.18, by: 0.50))
                if stations.isEmpty { stations = [(gap.lowerBound + gap.upperBound) / 2] }
                for distance in stations where (lower...upper).contains(distance) {
                    guard !l1Distances.contains(where: { abs($0 - distance) < 0.24 }) else { continue }
                    let point = scope.point(at: distance)
                    guard let surface = mesh.surface(at: point, eyeHeight: eyeHeight, radius: 0.08,
                                                     heightTolerance: heightTolerance, heightRange: heightRange)
                    else { continue }
                    let rawTangent = direction - surface.normal * simd_dot(direction, surface.normal)
                    let tangent = simd_length(rawTangent) > 0.001 ? simd_normalize(rawTangent) : direction
                    let id = Int((distance / spacing).rounded())
                    placed.append((distance, ArrowPlacement(id: "\(scope.startID)-\(scope.endID)-slope-\(id)",
                        segment: scope.index, position: [point.x, surface.height + clearance, point.z],
                        direction: tangent, isActive: active,
                        ground: GroundMatch(height: surface.height, source: .mesh),
                        scale: 0.85, surfaceNormal: surface.normal, style: .stairs)))
                    stats.slopeArrows += 1
                    observed.append(max(lower, distance - 0.25)...min(upper, distance + 0.25))
                }
            }

            var unobserved = 0
            cursor = lower
            for interval in observed.sorted(by: { $0.lowerBound < $1.lowerBound }) {
                let gap = interval.lowerBound - cursor
                if gap >= 0.38 { unobserved += max(1, Int(gap / 0.28)) }
                cursor = max(cursor, interval.upperBound)
            }
            if upper - cursor >= 0.38 { unobserved += max(1, Int((upper - cursor) / 0.28)) }
            arrows = placed.sorted { $0.distance < $1.distance }.map(\.arrow)
            missing = unobserved
            diagnostics = stats
        }
    }
}
