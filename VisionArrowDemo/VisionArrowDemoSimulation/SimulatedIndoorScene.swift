#if targetEnvironment(simulator)
import RealityKit
import simd
import UIKit

struct SimulatedFloor: Identifiable {
    let id = UUID()
    let center: SIMD3<Float>
    let width: Float
    let depth: Float

    func contains(_ point: SIMD3<Float>) -> Bool {
        abs(point.x - center.x) <= width / 2 && abs(point.z - center.z) <= depth / 2
    }

    func distance(to point: SIMD3<Float>) -> Float {
        let dx = max(abs(point.x - center.x) - width / 2, 0)
        let dz = max(abs(point.z - center.z) - depth / 2, 0)
        return simd_length(SIMD3(dx, point.y - center.y, dz))
    }

    func observation(at timestamp: TimeInterval) -> FloorSurface {
        var transform = matrix_identity_float4x4
        transform.columns.3 = SIMD4(center, 1)
        return FloorSurface(id: id, transform: transform, width: width, depth: depth, sourceTimestamp: timestamp)
    }
}

struct SimulatedStairRun {
    let id: Int
    let x: Float
    let entryZ: Float
    let ascentDirection: Float
    let baseHeight: Float

    var exitZ: Float {
        entryZ + ascentDirection * SimulatedIndoorScene.treadDepth * Float(SimulatedIndoorScene.stepCount)
    }

    func center(of step: Int) -> SIMD3<Float> {
        let distance = (Float(step) + 0.5) * SimulatedIndoorScene.treadDepth
        return SIMD3(x, baseHeight + Float(step + 1) * SimulatedIndoorScene.riserHeight, entryZ + ascentDirection * distance)
    }

    func centerline(from start: SIMD3<Float>, to end: SIMD3<Float>) -> [SIMD3<Float>] {
        let direction: Float = end.z > start.z ? 1 : -1
        let near = max(start.z * direction, min(entryZ * direction, exitZ * direction))
        let far = min(end.z * direction, max(entryZ * direction, exitZ * direction))
        guard far > near else { return [] }

        return [near, far].map { distance in
            let z = distance * direction
            let fraction = (z - start.z) / (end.z - start.z)
            return SIMD3(x, start.y + fraction * (end.y - start.y), z)
        }
    }
}

struct SimulatorMeshPatchChunk: Identifiable {
    let runID: Int
    let step: Int
    let vertices: [SIMD3<Float>]
    // The first two triangles form the tread. The next two form the riser.
    let triangleIndices: [Int]

    var id: Int { runID * SimulatedIndoorScene.stepCount + step }
    var treadCenter: SIMD3<Float> { (vertices[0] + vertices[2]) / 2 }

    init(run: SimulatedStairRun, step: Int) {
        self.runID = run.id
        self.step = step
        let center = run.center(of: step)
        let left = center.x - SimulatedIndoorScene.stairWidth / 2
        let right = center.x + SimulatedIndoorScene.stairWidth / 2
        let nearZ = center.z - run.ascentDirection * SimulatedIndoorScene.treadDepth / 2
        let farZ = center.z + run.ascentDirection * SimulatedIndoorScene.treadDepth / 2
        let below = center.y - SimulatedIndoorScene.riserHeight
        vertices = [
            [left, center.y, nearZ], [right, center.y, nearZ],
            [right, center.y, farZ], [left, center.y, farZ],
            [left, below, nearZ], [right, below, nearZ]
        ]
        triangleIndices = run.ascentDirection < 0 ?
            [0, 1, 2, 0, 2, 3, 4, 5, 1, 4, 1, 0] :
            [0, 2, 1, 0, 3, 2, 4, 1, 5, 4, 0, 1]
    }
}

@MainActor
final class SimulatedIndoorScene {
    nonisolated static let eyeHeight: Float = 1.60
    nonisolated static let stepCount = 10
    nonisolated static let treadDepth: Float = 0.28
    nonisolated static let riserHeight: Float = 0.16
    nonisolated static let stairWidth: Float = 1.16
    private nonisolated static let lowerRun = SimulatedStairRun(
        id: 0, x: 0, entryZ: -8, ascentDirection: -1, baseHeight: 0)
    private nonisolated static let upperRun = SimulatedStairRun(
        id: 1, x: 1.20, entryZ: -10.8, ascentDirection: 1, baseHeight: 1.60)
    private nonisolated static let landingZ: Float = -11.30

    nonisolated static let start = SIMD3<Float>(lowerRun.x, eyeHeight, -0.30)
    nonisolated static let flatRoute: [SIMD3<Float>] = [
        start, [0, eyeHeight, -2.30], [0, eyeHeight, -6.80]
    ]
    nonisolated static let stairRoute: [SIMD3<Float>] = [
        start, [lowerRun.x, eyeHeight, lowerRun.entryZ - lowerRun.ascentDirection * 0.40],
        [lowerRun.x, eyeHeight + upperRun.baseHeight, landingZ],
        [upperRun.x, eyeHeight + upperRun.baseHeight, landingZ],
        [upperRun.x, eyeHeight + 3.20, upperRun.exitZ + upperRun.ascentDirection * 0.40],
        [0.97, eyeHeight + 3.20, -3.80]
    ]

    let floors: [SimulatedFloor] = [
        .init(center: [0, 0, -1.625], width: 2.2, depth: 3.25),
        .init(center: [0, 0, -5.875], width: 2.2, depth: 4.25),
        .init(center: [0.60, 1.60, -11.40], width: 2.4, depth: 1.2),
        .init(center: [1.20, 3.20, -5.50], width: 2.2, depth: 5),
        .init(center: [0, 0, 0.35], width: 2.2, depth: 0.70),
        .init(center: [1.30, 0.30, -2.30], width: 0.55, depth: 0.80)
    ]
    let runs = [SimulatedIndoorScene.lowerRun, SimulatedIndoorScene.upperRun]
    lazy var terrain = floors + runs.flatMap { run in
        (0..<Self.stepCount).map {
            SimulatedFloor(center: run.center(of: $0), width: Self.stairWidth, depth: Self.treadDepth)
        }
    }
    lazy var patches = runs.flatMap { run in
        (0..<Self.stepCount).map { SimulatorMeshPatchChunk(run: run, step: $0) }
    }

    func groundHeight(at point: SIMD3<Float>) -> Float? {
        let expected = point.y - Self.eyeHeight
        return terrain.filter { $0.contains(point) }.min {
            abs($0.center.y - expected) < abs($1.center.y - expected)
        }?.center.y
    }

    func stairRun(for segment: SegmentScope) -> SimulatedStairRun? {
        let lo = min(segment.a.y, segment.b.y) - Self.eyeHeight
        let hi = max(segment.a.y, segment.b.y) - Self.eyeHeight
        guard hi - lo > 0.35, abs(segment.a.z - segment.b.z) > abs(segment.a.x - segment.b.x) else { return nil }
        let middleX = (segment.a.x + segment.b.x) / 2
        let nearZ = max(segment.a.z, segment.b.z)
        let farZ = min(segment.a.z, segment.b.z)
        return runs.first { run in
            return abs(middleX - run.x) < Self.stairWidth / 2 &&
                nearZ > min(run.entryZ, run.exitZ) && farZ < max(run.entryZ, run.exitZ) &&
                lo >= run.baseHeight - 0.32 && hi <= run.baseHeight + 1.92 &&
                hi > run.baseHeight + 0.16
        }
    }

    func walkPath(from position: SIMD3<Float>, segments: [SegmentScope]) -> [SIMD3<Float>] {
        guard let first = segments.first else { return [] }
        var path = [position]
        var start = position
        let projection = segmentProjection(position, first.a, first.b)
        if projection.finiteDistance > 0.20 {
            start = first.point(at: min(max(projection.distance, 0), first.length))
            path.append(start)
        }

        for segment in segments {
            // Keep recorded waypoints while making the walk follow the same tread centers as the arrows.
            if let run = stairRun(for: segment) {
                path.append(contentsOf: run.centerline(from: start, to: segment.b))
            }
            path.append(segment.b)
            start = segment.b
        }
        return path
    }

    func makeEntity() -> Entity {
        let root = Entity()
        root.name = "Indoor trial course"
        for (index, floor) in floors.enumerated() {
            let isHighPlatform = index == floors.count - 1
            let thickness: Float = isHighPlatform ? 0.30 : 0.08
            box(root, size: [floor.width, thickness, floor.depth],
                center: floor.center - [0, thickness / 2, 0],
                color: isHighPlatform ? UIColor.systemBrown : UIColor(white: 0.58, alpha: 1))
            if !isHighPlatform { grid(root, floor: floor) }
        }
        for run in runs {
            for step in 0..<Self.stepCount {
                let center = run.center(of: step)
                let color = UIColor(white: step.isMultiple(of: 2) ? 0.56 : 0.45, alpha: 1)
                box(root, size: [Self.stairWidth, Self.riserHeight, Self.treadDepth],
                    center: center - [0, Self.riserHeight / 2, 0], color: color)
                let edgeZ = center.z - run.ascentDirection * (Self.treadDepth / 2 - 0.012)
                box(root, size: [Self.stairWidth, 0.004, 0.018], center: [run.x, center.y + 0.002, edgeZ],
                    color: UIColor(white: 0.26, alpha: 1))
            }
        }
        let wall = UIColor(red: 0.52, green: 0.64, blue: 0.70, alpha: 0.36)
        box(root, size: [0.045, 1.12, 8], center: [-1.12, 0.56, -4], color: wall)
        box(root, size: [0.045, 1.12, 5], center: [2.32, 3.76, -5.50], color: wall)
        box(root, size: [2.4, 1.10, 0.045], center: [0.60, 2.15, -12.02], color: wall)
        return root
    }

    private func grid(_ root: Entity, floor: SimulatedFloor) {
        let color = UIColor(white: 0.38, alpha: 1)
        let y = floor.center.y + 0.002
        for x in stride(from: -floor.width / 2 + 0.5, to: floor.width / 2, by: 0.5) {
            box(root, size: [0.005, 0.002, floor.depth], center: [floor.center.x + x, y, floor.center.z], color: color)
        }
        for z in stride(from: -floor.depth / 2 + 0.5, to: floor.depth / 2, by: 0.5) {
            box(root, size: [floor.width, 0.002, 0.005], center: [floor.center.x, y, floor.center.z + z], color: color)
        }
    }

    private func box(_ parent: Entity, size: SIMD3<Float>, center: SIMD3<Float>, color: UIColor) {
        let opacity = Float(color.cgColor.alpha)
        var material = UnlitMaterial(color: color.withAlphaComponent(1))
        if opacity < 1 { material.blending = .transparent(opacity: .init(scale: opacity)) }
        let entity = ModelEntity(mesh: .generateBox(size: size), materials: [material])
        entity.position = center
        parent.addChild(entity)
    }
}
#endif
