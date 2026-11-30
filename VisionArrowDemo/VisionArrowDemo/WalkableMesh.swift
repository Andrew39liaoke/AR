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
        guard normal.y >= 0.85 else { return nil }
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
            let fraction = min(max(simd_dot(point - start, edge) / simd_length_squared(edge), 0), 1)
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
    let triangles: [WalkableTriangle]
}

struct WalkableMeshIndex {
    struct Surface {
        let height: Float
        let normal: SIMD3<Float>
    }

    private typealias Cell = SIMD2<Int>
    private struct Patch {
        let center: SIMD3<Float>
        let cells: [Cell]
        let count: Int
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
        patches[id] = Patch(center: chunk.center, cells: Array(buckets.keys), count: count)
        triangleCount += count
    }

    mutating func prune(around position: SIMD3<Float>) {
        let distant = patches.filter { horizontalDistance($0.value.center, position) > 9 }.keys
        for id in distant { update(id, with: nil) }
    }

    func surface(at point: SIMD3<Float>, eyeHeight: Float, radius: Float = 0.045,
                 heightTolerance: Float = 0.45) -> Surface? {
        guard let low = cell(point.x - radius, point.z - radius),
              let high = cell(point.x + radius, point.z + radius) else { return nil }
        let position = SIMD2(point.x, point.z)
        let expected = point.y - eyeHeight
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
                        guard let contact = triangle.contact(at: position, radius: radius),
                              (0.45...2.40).contains(point.y - contact.height),
                              abs(contact.height - expected) <= heightTolerance else { continue }
                        hits.append((Surface(height: contact.height, normal: triangle.normal), contact.distance))
                    }
                }
            }
        }
        guard let distance = hits.map(\.distance).min() else { return nil }
        let nearest = hits.filter { $0.distance <= distance + 0.001 }.map(\.surface)
        guard let representative = nearest.min(by: {
            abs($0.height - expected) < abs($1.height - expected)
        }) else { return nil }
        let layer = nearest.filter { abs($0.height - representative.height) <= 0.10 }
            .sorted { $0.height < $1.height }
        let normal = layer.reduce(SIMD3<Float>.zero) { $0 + $1.normal }
        return Surface(height: (layer[(layer.count - 1) / 2].height + layer[layer.count / 2].height) / 2,
                       normal: simd_normalize(normal))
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
            let fromMesh: Bool
        }

        let arrows: [ArrowPlacement]
        let missing: Int

        init(ground: SegmentGround, mesh: WalkableMeshIndex, lower: Float, upper: Float,
             clearance: Float, active: Bool) {
            let scope = ground.scope
            let direction = simd_normalize(SIMD3(scope.b.x - scope.a.x, 0, scope.b.z - scope.a.z))
            let side = SIMD3<Float>(-direction.z, 0, direction.x)
            let spacing: Float = 0.04
            // A waypoint can lie at a tread edge. Keep those samples when calculating its center.
            let first = max(0, Int(ceil((lower - 0.60) / spacing)))
            let last = Int(floor(min(scope.length, upper + 0.60) / spacing))
            guard first <= last else { arrows = []; missing = 0; return }

            var plateaus: [[Sample]] = []
            var current: [Sample] = []
            for index in first...last {
                let point = scope.point(at: Float(index) * spacing)
                let eyeHeight = ground.expectedEyeHeight ?? 1.60
                let center = mesh.surface(at: point, eyeHeight: eyeHeight)
                let sides = center == nil ? [-Float(0.06), Float(0.06)].compactMap {
                    mesh.surface(at: point + side * $0, eyeHeight: eyeHeight)
                } : []
                // Avoid placing an arrow on a seam or edge supported only on one side of the route.
                let crossSection = sides.count == 2 && abs(sides[0].height - sides[1].height) <= 0.045 ? sides[0] : nil
                let sensed = center ?? crossSection
                guard let surface = sensed ?? ground.platformSurface(at: point),
                      surface.normal.y >= 0.97 else { continue }
                if let last = current.last, let first = current.first,
                   index - last.index > 2 || abs(surface.height - first.surface.height) > 0.045 {
                    plateaus.append(current)
                    current = []
                }
                current.append(Sample(index: index, surface: surface, fromMesh: sensed != nil))
            }
            if !current.isEmpty { plateaus.append(current) }

            var placements: [ArrowPlacement] = []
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
                let source: GroundMatch.Source = samples.contains { $0.fromMesh } ? .mesh : .detected
                for distance in distances where (lower...upper).contains(distance) {
                    let point = scope.point(at: distance)
                    let id = Int((distance / spacing).rounded())
                    placements.append(ArrowPlacement(id: "\(scope.startID)-\(scope.endID)-step-\(id)", segment: scope.index,
                        position: [point.x, height + clearance, point.z], direction: direction, isActive: active,
                        ground: GroundMatch(height: height, source: source),
                        scale: isStep ? min(0.72, (end - start + spacing) / 0.24) : 1))
                }
            }
            var unobserved = 0
            var cursor = lower
            for interval in observed {
                let gap = interval.lowerBound - cursor
                if gap >= 0.38 { unobserved += max(1, Int(gap / 0.28)) }
                cursor = max(cursor, interval.upperBound)
            }
            if upper - cursor >= 0.38 { unobserved += max(1, Int((upper - cursor) / 0.28)) }
            arrows = placements
            missing = unobserved
        }
    }
}
