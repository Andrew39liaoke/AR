import RealityKit
import simd
import UIKit

/// Consumes the same layout result used by diagnostics and tests.
@MainActor
final class RouteRenderer {
    let root = Entity()
    private var glyphs: [ArrowGlyph] = []
    private var markers: [(base: ModelEntity, sphere: ModelEntity)] = []
    private let rejoinRing = ModelEntity()
    private var lastTick: Int?
    var enabledArrowCount: Int { glyphs.filter { $0.entity.isEnabled }.count }

    init() {
        // Horizontal annulus, with the front faces pointing up.
        let sides = 48
        var vertices: [SIMD3<Float>] = []
        var triangles: [UInt32] = []
        for i in 0..<sides {
            let angle = 2 * Float.pi * Float(i) / Float(sides)
            let radial = SIMD3(cos(angle), 0, sin(angle))
            vertices.append(radial * 0.15)
            vertices.append(radial * 0.19)
            let a = UInt32(2 * i), b = UInt32(2 * ((i + 1) % sides))
            triangles += [a, b + 1, a + 1, a, b, b + 1]
        }
        var descriptor = MeshDescriptor(name: "Rejoin ring")
        descriptor.positions = MeshBuffers.Positions(vertices)
        descriptor.primitives = .triangles(triangles)
        if let mesh = try? MeshResource.generate(from: [descriptor]) {
            rejoinRing.model = ModelComponent(mesh: mesh, materials: [UnlitMaterial(color: .systemOrange)])
        }
        rejoinRing.name = "rejoinRing"
        rejoinRing.isEnabled = false
        root.addChild(rejoinRing)
    }

    func sync(with route: RouteModel) {
        guard lastTick != route.renderTick else { return }
        lastTick = route.renderTick
        let placements = route.layout.placements
        while glyphs.count < placements.count {
            let glyph = ArrowGlyph()
            root.addChild(glyph.entity)
            glyphs.append(glyph)
        }
        for (index, glyph) in glyphs.enumerated() {
            glyph.entity.isEnabled = index < placements.count
            if index < placements.count {
                let placement = placements[index]
                glyph.entity.name = placement.id
                glyph.entity.position = placement.position
                if let normal = placement.surfaceNormal {
                    let right = simd_normalize(simd_cross(placement.direction, normal))
                    glyph.entity.orientation = simd_quatf(simd_float3x3(columns: (right, normal, -placement.direction)))
                } else {
                    glyph.entity.orientation = simd_quatf(from: [0, 0, -1], to: placement.direction)
                }
                glyph.entity.scale = SIMD3(repeating: placement.scale)
                glyph.setActive(placement.isActive)
            }
        }
        if let target = route.directionTarget, target.key.kind == .rejoin,
           let height = route.reliableFloorHeight(at: target.point, segment: target.key.segment) {
            rejoinRing.position = [target.point.x, height + Float(route.arrowGroundClearance), target.point.z]
            rejoinRing.isEnabled = true
        } else { rejoinRing.isEnabled = false }
        var visible: [(SIMD3<Float>, Bool)] = []
        let block = route.navigationBlockReason
        if block == .none || block == .offRoute, route.phase != .arrived, let device = route.currentPosition {
            var shown: Set<Int> = []
            for segment in route.activeSegmentIndices() {
                for index in [segment - 1, segment] where !shown.contains(index) {
                    guard let point = route.usablePosition(for: index), horizontalDistance(device, point) <= route.configuration.lookAhead,
                          let height = route.reliableFloorHeight(at: point, segment: segment) else { continue }
                    visible.append(([point.x, height + Float(route.arrowGroundClearance), point.z], route.waypoints[index].kind == .end))
                    shown.insert(index)
                }
            }
        }
        while markers.count < visible.count {
            let material = SimpleMaterial(color: .yellow, isMetallic: false)
            let base = ModelEntity(mesh: .generateCylinder(height: 0.008, radius: 0.07), materials: [material])
            let sphere = ModelEntity(mesh: .generateSphere(radius: 0.045), materials: [material])
            sphere.position.y = 0.045
            base.addChild(sphere)
            root.addChild(base)
            markers.append((base, sphere))
        }
        for (index, marker) in markers.enumerated() {
            marker.base.isEnabled = index < visible.count
            if index < visible.count {
                marker.base.position = visible[index].0
                let material = SimpleMaterial(color: visible[index].1 ? .green : .yellow, isMetallic: false)
                marker.base.model?.materials = [material]
                marker.sphere.model?.materials = [material]
            }
        }
    }
}

/// 用三个细长方块拼成的简易箭头，不依赖外部 3D 模型资源。
@MainActor
private final class ArrowGlyph {
    let entity = Entity()
    private var parts: [ModelEntity] = []

    init() {
        // 中间是箭身，另外两个旋转 45° 的方块组成箭头尖端。
        addBar(size: [0.025, 0.008, 0.18], position: [0, 0, 0.015], angle: 0)
        addBar(size: [0.025, 0.008, 0.11], position: [-0.038, 0, -0.085], angle: -.pi / 4)
        addBar(size: [0.025, 0.008, 0.11], position: [0.038, 0, -0.085], angle: .pi / 4)
    }

    /// 当前导航路段显示青色，其余已记录路段显示灰色。
    func setActive(_ active: Bool) {
        let material = SimpleMaterial(color: active ? .cyan : .gray, isMetallic: false)
        for part in parts { part.model?.materials = [material] }
    }

    /// 创建一个长方体部件，并挂到箭头根实体下。
    private func addBar(size: SIMD3<Float>, position: SIMD3<Float>, angle: Float) {
        let bar = ModelEntity(mesh: .generateBox(size: size),
                              materials: [SimpleMaterial(color: .gray, isMetallic: false)])
        bar.position = position
        bar.orientation = simd_quatf(angle: angle, axis: [0, 1, 0])
        entity.addChild(bar)
        parts.append(bar)
    }
}
