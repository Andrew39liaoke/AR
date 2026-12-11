import NursingHomeNavCore
import RealityKit
import UIKit

/// Hand-held stacked miniature of the building while navigating (叠层小楼模型): each storey's walkable floor as
/// a slab, the stairs between them, destinations, the route, the user and the chosen goal. Tapping a slab or a
/// destination pin picks where to go (`hit(_:)` + `StackedFloorModel.destination`).
@MainActor
final class FloorMiniatureRenderer {
    enum Hit: Equatable {
        case storey(Int)
        case poi(UUID)
    }

    /// Placed in the world in front of the user; `pivot` carries the user's turn / zoom.
    let root = Entity()
    private let pivot = Entity()
    private let content = Entity()
    private let routeContainer = Entity()
    private let userMarker = Entity()
    private let destinationMarker = Entity()
    private var storeyEntities: [ModelEntity] = []
    private(set) var model: StackedFloorModel?
    private var yaw: Float = 0
    private var zoom: Float = 1
    private var highlightedStorey: Int?

    private static let storeyColors: [UIColor] = [
        UIColor(red: 0.30, green: 0.62, blue: 0.95, alpha: 1),
        UIColor(red: 0.42, green: 0.80, blue: 0.55, alpha: 1),
        UIColor(red: 0.95, green: 0.72, blue: 0.30, alpha: 1),
        UIColor(red: 0.80, green: 0.52, blue: 0.95, alpha: 1)
    ]

    init() {
        root.name = "FloorMiniatureRoot"
        root.isEnabled = false
        root.addChild(pivot)
        pivot.addChild(content)
        content.addChild(routeContainer)
        content.addChild(userMarker)
        content.addChild(destinationMarker)

        let user = ModelEntity(mesh: .generateSphere(radius: 0.006), materials: [Self.unlit(UIColor(red: 0.2, green: 1, blue: 0.45, alpha: 1))])
        user.position.y = 0.006
        let nose = ModelEntity(mesh: .generateBox(size: SIMD3(0.003, 0.003, 0.012)), materials: [Self.unlit(.white)])
        nose.position = SIMD3(0, 0.006, -0.009)
        userMarker.addChild(user)
        userMarker.addChild(nose)
        userMarker.isEnabled = false

        let stem = ModelEntity(mesh: .generateCylinder(height: 0.03, radius: 0.0015), materials: [Self.unlit(.white)])
        stem.position.y = 0.015
        let head = ModelEntity(mesh: .generateSphere(radius: 0.007), materials: [Self.unlit(UIColor(red: 1, green: 0.3, blue: 0.3, alpha: 1))])
        head.position.y = 0.032
        destinationMarker.addChild(stem)
        destinationMarker.addChild(head)
        destinationMarker.isEnabled = false
    }

    var isVisible: Bool { root.isEnabled }

    func setVisible(_ visible: Bool) {
        root.isEnabled = visible && model != nil
    }

    // MARK: - Content

    func install(model: StackedFloorModel, connections: [FloorConnection], pois: [NamedPOI]) async {
        clear()
        self.model = model
        for (i, storey) in model.storeys.enumerated() {
            var descriptor = MeshDescriptor(name: "storey-\(i)")
            descriptor.positions = MeshBuffers.Positions(storey.positions)
            descriptor.primitives = .triangles(storey.indices)
            guard let mesh = try? MeshResource.generate(from: [descriptor]) else { continue }
            let slab = ModelEntity(mesh: mesh, materials: [Self.slabMaterial(i, highlighted: false)])
            slab.name = "storey-\(i)"
            if let shape = try? await ShapeResource.generateStaticMesh(from: mesh) {
                slab.components.set(CollisionComponent(shapes: [shape], isStatic: true))
                slab.components.set(InputTargetComponent())
                slab.components.set(HoverEffectComponent())
            }
            content.addChild(slab)
            storeyEntities.append(slab)

            let label = ModelEntity(
                mesh: .generateText(storey.label, extrusionDepth: 0.001, font: .systemFont(ofSize: 0.016, weight: .bold)),
                materials: [Self.unlit(.white)]
            )
            label.position = SIMD3(storey.minXZ.x, storey.modelY + 0.004, storey.maxXZ.y + 0.006)
            content.addChild(label)
        }
        // Stairs between the storeys.
        for connection in connections {
            content.addChild(Self.polyline(model.modelPath(connection.path), thickness: 0.004,
                                           color: UIColor(red: 1, green: 0.6, blue: 0.15, alpha: 1), lift: 0.002))
        }
        // Destinations: pins that can be tapped.
        for poi in pois {
            let p = model.modelPoint(poi.navigationTarget)
            let pin = ModelEntity(mesh: .generateSphere(radius: 0.0045), materials: [Self.unlit(UIColor(red: 0.25, green: 0.9, blue: 1, alpha: 1))])
            pin.name = "poi-\(poi.id.uuidString)"
            pin.position = p + SIMD3(0, 0.006, 0)
            pin.components.set(CollisionComponent(shapes: [.generateSphere(radius: 0.012)], isStatic: true))
            pin.components.set(InputTargetComponent())
            pin.components.set(HoverEffectComponent())
            let name = ModelEntity(mesh: .generateText(poi.name, extrusionDepth: 0.0005, font: .systemFont(ofSize: 0.009)),
                                   materials: [Self.unlit(.white)])
            name.position = SIMD3(0.006, 0.002, 0)
            pin.addChild(name)
            content.addChild(pin)
        }
        // Centre the stack vertically on the root.
        let top = model.storeys.last?.modelY ?? 0
        content.position = SIMD3(0, -top / 2, 0)
    }

    func clear() {
        for entity in storeyEntities { entity.removeFromParent() }
        storeyEntities = []
        for child in Array(content.children) where child !== routeContainer && child !== userMarker && child !== destinationMarker {
            child.removeFromParent()
        }
        for child in Array(routeContainer.children) { child.removeFromParent() }
        userMarker.isEnabled = false
        destinationMarker.isEnabled = false
        highlightedStorey = nil
        model = nil
        root.isEnabled = false
    }

    func setRoute(_ points: [SIMD3<Float>]?) {
        for child in Array(routeContainer.children) { child.removeFromParent() }
        guard let model, let points, points.count >= 2 else { return }
        routeContainer.addChild(Self.polyline(model.modelPath(points), thickness: 0.003,
                                              color: UIColor(red: 0.2, green: 0.95, blue: 1, alpha: 1), lift: 0.004))
    }

    /// The user's feet (map space) and walking direction; the storey they are on is drawn brighter.
    func setUser(_ feet: SIMD3<Float>?, forward: SIMD3<Float>?) {
        guard let model, let feet else {
            userMarker.isEnabled = false
            return
        }
        userMarker.isEnabled = true
        userMarker.position = model.modelPoint(feet)
        if let forward, simd_length(SIMD2(forward.x, forward.z)) > 1e-3 {
            userMarker.orientation = simd_quatf(angle: atan2(-forward.x, -forward.z), axis: SIMD3(0, 1, 0))
        }
        let storey = model.storeyIndex(forMapY: feet.y)
        if storey != highlightedStorey {
            highlightedStorey = storey
            for (i, slab) in storeyEntities.enumerated() {
                slab.model?.materials = [Self.slabMaterial(i, highlighted: i == storey)]
            }
        }
    }

    func setDestination(_ point: SIMD3<Float>?) {
        guard let model, let point else {
            destinationMarker.isEnabled = false
            return
        }
        destinationMarker.isEnabled = true
        destinationMarker.position = model.modelPoint(point)
    }

    // MARK: - Placement and gestures

    /// In front of the user at hand height, the near edge of the model towards them.
    func place(headPose: simd_float4x4) {
        let head = headPose.translation
        var forward = SIMD3<Float>(-headPose.columns.2.x, 0, -headPose.columns.2.z)
        forward = simd_length(forward) > 1e-4 ? simd_normalize(forward) : SIMD3(0, 0, -1)
        root.position = head + forward * 0.55 + SIMD3(0, -0.30, 0)
        root.orientation = simd_quatf(angle: atan2(-forward.x, -forward.z), axis: SIMD3(0, 1, 0))
    }

    /// Keeps the model with a walking user: placed again when it is far behind or off to the side.
    func follow(headPose: simd_float4x4) {
        let head = headPose.translation
        let toModel = SIMD2(root.position.x - head.x, root.position.z - head.z)
        let forward = SIMD2(-headPose.columns.2.x, -headPose.columns.2.z)
        let distance = simd_length(toModel)
        let facing = distance > 1e-3 && simd_length(forward) > 1e-3
            ? simd_dot(toModel / distance, simd_normalize(forward)) : 1
        if distance > 1.1 || facing < 0.2 { place(headPose: headPose) }
    }

    func rotate(deltaYaw: Float) {
        yaw += deltaYaw
        pivot.orientation = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))
    }

    func zoom(multiplier: Float) {
        zoom = simd_clamp(zoom * multiplier, 0.6, 2.5)
        pivot.scale = SIMD3(repeating: zoom)
    }

    func resetView() {
        yaw = 0
        zoom = 1
        pivot.orientation = simd_quatf(angle: 0, axis: SIMD3(0, 1, 0))
        pivot.scale = .one
    }

    func isPart(_ entity: Entity) -> Bool {
        var e: Entity? = entity
        while let current = e {
            if current === root { return true }
            e = current.parent
        }
        return false
    }

    func hit(_ entity: Entity) -> Hit? {
        var e: Entity? = entity
        while let current = e, current !== root {
            if current.name.hasPrefix("storey-"), let i = Int(current.name.dropFirst(7)) { return .storey(i) }
            if current.name.hasPrefix("poi-"), let id = UUID(uuidString: String(current.name.dropFirst(4))) { return .poi(id) }
            e = current.parent
        }
        return nil
    }

    /// A point in the given entity's frame (the tapped slab) in model space.
    func modelPoint(_ point: SIMD3<Float>, in entity: Entity) -> SIMD3<Float> {
        entity.convert(position: point, to: content)
    }

    // MARK: - Helpers

    private static func unlit(_ color: UIColor) -> UnlitMaterial {
        UnlitMaterial(color: color)
    }

    private static func slabMaterial(_ index: Int, highlighted: Bool) -> UnlitMaterial {
        var material = UnlitMaterial(color: storeyColors[index % storeyColors.count])
        material.blending = .transparent(opacity: .init(floatLiteral: highlighted ? 0.9 : 0.45))
        material.faceCulling = .none
        return material
    }

    private static func polyline(_ points: [SIMD3<Float>], thickness: Float, color: UIColor, lift: Float) -> Entity {
        let line = Entity()
        let material = unlit(color)
        for (a, b) in zip(points, points.dropFirst()) {
            let d = b - a
            let length = simd_length(d)
            guard length > 1e-4 else { continue }
            let segment = ModelEntity(mesh: .generateBox(size: SIMD3(thickness, thickness, length + thickness)), materials: [material])
            segment.position = (a + b) / 2 + SIMD3(0, lift, 0)
            segment.orientation = simd_quatf(from: SIMD3(0, 0, 1), to: d / length)
            line.addChild(segment)
        }
        return line
    }
}
