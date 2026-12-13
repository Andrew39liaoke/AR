import NursingHomeNavCore
import RealityKit
import UIKit

/// The building at hand while navigating (叠层小楼模型).
/// - Looking: the stacked storeys, turned by dragging and zoomed with two hands like the mapping sandbox.
/// - Choosing a destination: the same building, stairs and all, turned upright and locked, its upper storeys
///   raised just enough that none hides another. Every storey can be tapped.
@MainActor
final class FloorMiniatureRenderer {
    /// While choosing: at least this zoom, at most this height as the user sees it (m), and the free strip between
    /// two storeys as the user sees it.
    private static let choosingZoom: Float = 1.3
    private static let choosingHeight: Float = 0.50
    private static let choosingMargin: Float = 0.03
    private static let zoomRange: ClosedRange<Float> = 0.6...2
    private static let tiltRange: ClosedRange<Float> = -(20 * .pi / 180)...(55 * .pi / 180)
    /// Where the middle is put relative to the head (heading only): down-left, within arm's reach.
    private static let reachOffset = (forward: Float(0.42), left: Float(0.24), down: Float(0.40))
    /// Brought along after walking this far, or once it has been out of sight this long: further than
    /// `outOfSight` from where the head points. Turning towards it therefore never makes it move.
    private static let followDistance: Float = 1.0
    private static let outOfSight: Float = 75 * .pi / 180
    private static let outOfSightSeconds: TimeInterval = 1

    /// Placed in the world, upright, its x axis to the user's right.
    let root = Entity()
    /// Fixed frame facing the eyes: x right, y up, z towards the user. Hand movements are read in it.
    let panel = Entity()

    private let building = Entity()
    /// To take hold of the building while looking; one plate per storey while choosing.
    private let grab = Entity()
    private let routeLine = Entity()
    private let stairsLines = Entity()

    private struct StoreyNode {
        /// Slab at y = 0, in model x, z.
        let entity: Entity
        /// Tap target while choosing: its upper face is exactly the slab.
        let plate: Entity
        let label: Entity
        /// Names, shown while choosing only.
        let names: Entity
    }
    private var nodes: [StoreyNode] = []
    private var pins: [(poi: NamedPOI, storey: Int)] = []
    private let userMarker = Entity()
    private let pickMarker = Entity()
    private let pickStem = Entity()

    private(set) var model: StackedFloorModel?
    private(set) var isChoosing = false
    /// Angle at which the user looks down at the building.
    private static let elevation = atan2(reachOffset.down, simd_length(SIMD2(reachOffset.forward, reachOffset.left)))
    private var shownZoom: Float = 1
    private(set) var zoom: Float = 1
    private var yaw: Float = 0
    private var tilt: Float = 0
    private var pick: SIMD3<Float>?
    private var placedHead = SIMD3<Float>.zero
    private var outOfSightSince: TimeInterval?

    private static let storeyColors: [UIColor] = [
        UIColor(red: 0.30, green: 0.62, blue: 0.95, alpha: 1),
        UIColor(red: 0.42, green: 0.80, blue: 0.55, alpha: 1),
        UIColor(red: 0.95, green: 0.72, blue: 0.30, alpha: 1),
        UIColor(red: 0.80, green: 0.52, blue: 0.95, alpha: 1)
    ]
    private static let routeColor = UIColor(red: 0.75, green: 1, blue: 1, alpha: 1)
    private static let stairsColor = UIColor(red: 1, green: 0.6, blue: 0.15, alpha: 1)
    private static let userColor = UIColor(red: 0.2, green: 1, blue: 0.45, alpha: 1)
    private static let pickColor = UIColor(red: 1, green: 0.25, blue: 0.25, alpha: 1)
    private static let pinColor = UIColor(red: 0.1, green: 0.25, blue: 0.6, alpha: 1)
    private static let unitBox = MeshResource.generateBox(size: 1)

    init() {
        root.name = "FloorMiniatureRoot"
        root.isEnabled = false
        root.addChild(panel)
        root.addChild(building)
        building.addChild(grab)

        // The user: a dot with a nose in the walking direction (−z at no rotation).
        userMarker.addChild(ModelEntity(mesh: .generateSphere(radius: 0.005), materials: [Self.unlit(Self.userColor)]))
        let nose = ModelEntity(mesh: .generateBox(size: SIMD3(0.003, 0.002, 0.011)), materials: [Self.unlit(Self.userColor)])
        nose.position.z = -0.008
        userMarker.addChild(nose)
        // The goal: a dot in a ring on the exact spot, and a pin that can be seen from the side.
        pickMarker.addChild(ModelEntity(mesh: .generateSphere(radius: 0.0045), materials: [Self.unlit(Self.pickColor)]))
        for k in 0..<20 {
            let a = Float(k) / 20 * 2 * .pi
            let bead = ModelEntity(mesh: .generateSphere(radius: 0.0014), materials: [Self.unlit(Self.pickColor)])
            bead.position = SIMD3(cos(a), 0, sin(a)) * 0.009
            pickMarker.addChild(bead)
        }
        let stem = ModelEntity(mesh: .generateCylinder(height: 0.03, radius: 0.0015), materials: [Self.unlit(.white)])
        stem.position.y = 0.015
        let head = ModelEntity(mesh: .generateSphere(radius: 0.007), materials: [Self.unlit(Self.pickColor)])
        head.position.y = 0.032
        pickStem.addChild(stem)
        pickStem.addChild(head)
        pickMarker.addChild(pickStem)
    }

    func setVisible(_ visible: Bool) {
        root.isEnabled = visible && model != nil
    }

    // MARK: - Content

    func install(model: StackedFloorModel, connections: [FloorConnection], pois: [NamedPOI]) {
        clear()
        self.model = model
        let top = model.storeys.last?.modelY ?? 0
        for (i, storey) in model.storeys.enumerated() {
            let entity = Entity()
            let slab = ModelEntity()
            var descriptor = MeshDescriptor(name: "storey-\(i)")
            descriptor.positions = MeshBuffers.Positions(storey.positions.map { SIMD3($0.x, 0, $0.z) })
            descriptor.primitives = .triangles(storey.indices)
            if let mesh = try? MeshResource.generate(from: [descriptor]) {
                var material = Self.unlit(Self.storeyColors[i % Self.storeyColors.count])
                material.blending = .transparent(opacity: 0.85)
                material.faceCulling = .none
                slab.model = ModelComponent(mesh: mesh, materials: [material])
            }
            entity.addChild(slab)

            let plate = Entity()
            plate.components.set(InputTargetComponent())
            plate.isEnabled = false
            entity.addChild(plate)

            let label = Self.text(storey.label, size: 0.018)
            building.addChild(label)
            let names = Entity()
            names.isEnabled = false
            entity.addChild(names)
            building.addChild(entity)
            nodes.append(StoreyNode(entity: entity, plate: plate, label: label, names: names))
        }
        for poi in pois {
            guard let i = model.storeyIndex(forMapY: poi.navigationTarget.y) else { continue }
            pins.append((poi, i))
            addPoint(poi.name, at: poi.navigationTarget, storey: i, color: Self.pinColor)
        }
        for connection in connections {
            let line = Entity()
            Self.fill(line, with: pairs(model.modelPath(connection.path)), thickness: 0.004, color: Self.stairsColor)
            stairsLines.addChild(line)
            for end in [connection.path.first, connection.path.last].compactMap({ $0 }) {
                if let i = model.storeyIndex(forMapY: end.y) { addPoint("楼梯", at: end, storey: i, color: Self.stairsColor) }
            }
        }
        building.addChild(stairsLines)
        building.addChild(routeLine)

        let lo = model.storeys.reduce(SIMD2<Float>(repeating: .greatestFiniteMagnitude)) { simd_min($0, $1.minXZ) }
        let hi = model.storeys.reduce(SIMD2<Float>(repeating: -.greatestFiniteMagnitude)) { simd_max($0, $1.maxXZ) }
        grab.components.set(CollisionComponent(shapes: [.generateBox(size: SIMD3(hi.x - lo.x, top + 0.05, hi.y - lo.y))]))
        grab.components.set(InputTargetComponent())
        arrange(animated: false)
    }

    private func addPoint(_ name: String, at point: SIMD3<Float>, storey i: Int, color: UIColor) {
        guard let model else { return }
        let p = model.modelPoint(point)
        let dot = ModelEntity(mesh: .generateSphere(radius: 0.004), materials: [Self.unlit(color)])
        dot.position = SIMD3(p.x, 0.002, p.z)
        nodes[i].entity.addChild(dot)
        let label = Self.text(name, size: 0.011)
        label.position = SIMD3(p.x, 0.008, p.z)
        nodes[i].names.addChild(label)
    }

    func clear() {
        userMarker.removeFromParent()
        pickMarker.removeFromParent()
        for node in nodes {
            node.entity.removeFromParent()
            node.label.removeFromParent()
        }
        nodes = []
        pins = []
        for child in Array(stairsLines.children) { child.removeFromParent() }
        Self.fill(routeLine, with: [], thickness: 0, color: .white)
        model = nil
        isChoosing = false
        pick = nil
        root.isEnabled = false
    }

    func setRoute(_ points: [SIMD3<Float>]?) {
        guard let model else { return }
        let route = points ?? []
        Self.fill(routeLine, with: pairs(model.modelPath(route)), thickness: 0.003, color: Self.routeColor, lift: 0.004)
    }

    /// The user's feet (map space) and the map direction they are facing.
    func setUser(_ feet: SIMD3<Float>?, ahead: SIMD2<Float>) {
        guard let model, let feet, let i = model.storeyIndex(forMapY: feet.y) else {
            userMarker.removeFromParent()
            return
        }
        if userMarker.parent !== nodes[i].entity { nodes[i].entity.addChild(userMarker) }
        let p = model.modelPoint(feet)
        userMarker.position = SIMD3(p.x, 0.005, p.z)
        userMarker.orientation = simd_quatf(angle: atan2(-ahead.x, -ahead.y), axis: SIMD3(0, 1, 0))
    }

    /// The goal (chosen or being walked to).
    func setPick(_ point: SIMD3<Float>?) {
        pick = point
        guard let model, let point, let i = model.storeyIndex(forMapY: point.y) else {
            pickMarker.removeFromParent()
            return
        }
        if pickMarker.parent !== nodes[i].entity { nodes[i].entity.addChild(pickMarker) }
        let p = model.modelPoint(point)
        pickMarker.position = SIMD3(p.x, 0.001, p.z)
    }

    // MARK: - Looking and choosing

    /// Stands the building up again as it was first shown, lined up with the real one (`mapYaw`: turn of the map
    /// in the world).
    func resetView(mapYaw: Float) {
        zoom = 1
        tilt = 0
        yaw = mapYaw - atan2(root.orientation.act(SIMD3(1, 0, 0)).z * -1, root.orientation.act(SIMD3(1, 0, 0)).x)
        isChoosing = false
        arrange(animated: false)
    }

    /// Locks the building in the position for choosing a spot, or lets it go again.
    func setChoosing(_ choosing: Bool) {
        guard choosing != isChoosing, model != nil else { return }
        isChoosing = choosing
        arrange(animated: true)
    }

    /// A drag while looking, in metres on the panel: sideways turns the building with the hand, down tips it
    /// towards the user.
    func turn(by hand: SIMD2<Float>) {
        guard !isChoosing else { return }
        yaw += hand.x * 8
        tilt = simd_clamp(tilt - hand.y * 5, Self.tiltRange.lowerBound, Self.tiltRange.upperBound)
        poseBuilding()
    }

    func zoom(by factor: Float) {
        guard !isChoosing else { return }
        zoom = simd_clamp(zoom * factor, Self.zoomRange.lowerBound, Self.zoomRange.upperBound)
        poseBuilding()
    }

    var turnDegrees: Float { yaw * 180 / .pi }

    /// Millimetres on the building per metre of the real one.
    var mmPerMeter: Float { (model?.scale ?? 0) * shownZoom * 1000 }

    private var standing: Transform {
        Transform(scale: SIMD3(repeating: zoom),
                  rotation: simd_quatf(angle: tilt, axis: SIMD3(1, 0, 0)) * simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0)))
    }

    private func poseBuilding() {
        building.stopAllAnimations(recursive: false)
        shownZoom = zoom
        building.transform = standing
    }

    private func arrange(animated: Bool) {
        guard let model else { return }
        func put(_ entity: Entity, _ transform: Transform) {
            entity.stopAllAnimations(recursive: false)
            if animated {
                entity.move(to: transform, relativeTo: entity.parent, duration: 0.45, timingFunction: .easeInOut)
            } else {
                entity.transform = transform
            }
        }
        var gap = model.storeyGap
        // Model direction (x, z) from the user to the back of the building.
        let back = simd_quatf(angle: -yaw, axis: SIMD3(0, 1, 0)).act(SIMD3(0, 0, -1))
        let away = SIMD2(back.x, back.z), right = SIMD2(-away.y, away.x)
        let between = Float(max(0, nodes.count - 1))
        if isChoosing {
            gap = model.clearGap(away: away, elevation: Self.elevation, margin: Self.choosingMargin)
            let extents = nodes.indices.map { model.extent(storey: $0, away: away) }
            let depth = (extents.map(\.hi.y).max() ?? 0) - (extents.map(\.lo.y).min() ?? 0)
            let height = between * gap * cos(Self.elevation) + depth * sin(Self.elevation)
            shownZoom = min(max(zoom, Self.choosingZoom), Self.choosingHeight / max(height, 0.01))
            put(building, Transform(scale: SIMD3(repeating: shownZoom), rotation: simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))))
            for (i, node) in nodes.enumerated() {
                // Square to the user and a little larger than the slab: a tap just beside the edge still counts,
                // and the plate never reaches in front of another storey.
                let e = extents[i], middle = right * ((e.lo.x + e.hi.x) / 2) + away * ((e.lo.y + e.hi.y) / 2)
                node.plate.transform = Transform(rotation: simd_quatf(angle: -yaw, axis: SIMD3(0, 1, 0)), translation: SIMD3(middle.x, -0.003, middle.y))
                node.plate.components.set(CollisionComponent(shapes: [
                    .generateBox(size: SIMD3(e.hi.x - e.lo.x + 0.024, 0.006, e.hi.y - e.lo.y + 0.024))
                ]))
            }
        } else {
            shownZoom = zoom
            put(building, standing)
        }
        for (i, node) in nodes.enumerated() {
            let y = (Float(i) - between / 2) * gap, storey = model.storeys[i]
            put(node.entity, Transform(translation: SIMD3(0, y, 0)))
            if isChoosing {
                // Left of the storey, where it covers none of them.
                let e = model.extent(storey: i, away: away)
                let p = right * (e.lo.x - 0.045) + away * ((e.lo.y + e.hi.y) / 2)
                put(node.label, Transform(translation: SIMD3(p.x, y, p.y)))
            } else {
                put(node.label, Transform(translation: SIMD3(storey.minXZ.x, y + 0.006, storey.maxXZ.y + 0.006)))
            }
        }
        // Route and stairs reach from storey to storey whatever the distance.
        let stretch = gap / model.storeyGap
        for line in [routeLine, stairsLines] {
            put(line, Transform(scale: SIMD3(1, stretch, 1), translation: SIMD3(0, -between / 2 * gap, 0)))
        }
        grab.isEnabled = !isChoosing
        // Only the dot on the floor is to be taken hold of; the pin's head would be reached for instead.
        pickStem.isEnabled = !isChoosing
        for node in nodes {
            node.plate.isEnabled = isChoosing
            node.names.isEnabled = isChoosing
        }
    }

    // MARK: - Hits

    /// The storey whose plan was touched while choosing.
    func storey(of entity: Entity) -> Int? {
        nodes.firstIndex { $0.plate === entity }
    }

    /// The spot of a storey that the user sees at `point` (in the panel's frame) with their eyes at `eye` (world).
    func mapPoint(storey i: Int, seenAt point: SIMD3<Float>, eye: SIMD3<Float>) -> SIMD3<Float>? {
        guard let model, nodes.indices.contains(i) else { return nil }
        let node = nodes[i].entity
        return model.mapPoint(storey: i, seenAt: node.convert(position: point, from: panel), from: node.convert(position: eye, from: nil))
    }

    /// The destination pin at a map point, if one is close enough on the building (m) to be meant.
    func poi(storey i: Int, at point: SIMD3<Float>, reach: Float = 0.010) -> NamedPOI? {
        pins.filter { $0.storey == i }
            .map { ($0.poi, $0.poi.navigationTarget.horizontalDistance(to: point) * mmPerMeter / 1000) }
            .filter { $0.1 <= reach }
            .min { $0.1 < $1.1 }?.0
    }

    func isPart(_ entity: Entity) -> Bool {
        entity === grab || storey(of: entity) != nil
    }

    // MARK: - Placement

    /// Down-left within reach, facing the user.
    func place(headPose: simd_float4x4, animated: Bool = false) {
        let head = headPose.translation
        let forward = Self.heading(headPose)
        let right = SIMD3<Float>(-forward.z, 0, forward.x)
        let position = head + forward * Self.reachOffset.forward - right * Self.reachOffset.left - SIMD3(0, Self.reachOffset.down, 0)
        // Upright, its front towards the user; the panel also leans back to face the eyes.
        let z = simd_normalize(SIMD3(head.x - position.x, 0, head.z - position.z))
        let turned = simd_quatf(simd_float3x3(simd_cross(SIMD3(0, 1, 0), z), SIMD3(0, 1, 0), z))
        let toEyes = turned.inverse.act(simd_normalize(head - position))
        let lean = simd_quatf(angle: -atan2(toEyes.y, toEyes.z), axis: SIMD3(1, 0, 0))
        placedHead = head
        outOfSightSince = nil
        panel.orientation = lean
        root.stopAllAnimations(recursive: false)
        if animated {
            root.move(to: Transform(rotation: turned, translation: position), relativeTo: root.parent, duration: 0.35, timingFunction: .easeInOut)
        } else {
            root.transform = Transform(rotation: turned, translation: position)
        }
    }

    /// Brings it along once the user has walked away from it or turned their back on it; returns why it moved.
    func follow(headPose: simd_float4x4, now: TimeInterval) -> String? {
        let head = headPose.translation
        if head.horizontalDistance(to: placedHead) > Self.followDistance {
            place(headPose: headPose, animated: true)
            return "walked away"
        }
        let forward = Self.heading(headPose)
        var to = root.position - head
        to.y = 0
        guard simd_length(to) > 0.05, simd_dot(simd_normalize(to), forward) < cos(Self.outOfSight) else {
            outOfSightSince = nil
            return nil
        }
        let since = outOfSightSince ?? now
        outOfSightSince = since
        guard now - since >= Self.outOfSightSeconds else { return nil }
        place(headPose: headPose, animated: true)
        return "out of sight"
    }

    private static func heading(_ pose: simd_float4x4) -> SIMD3<Float> {
        let f = SIMD3<Float>(-pose.columns.2.x, 0, -pose.columns.2.z)
        return simd_length(f) > 1e-4 ? simd_normalize(f) : SIMD3(0, 0, -1)
    }

    // MARK: - Helpers

    private func pairs(_ points: [SIMD3<Float>]) -> [(SIMD3<Float>, SIMD3<Float>)] {
        Array(zip(points, points.dropFirst()))
    }

    private static func unlit(_ color: UIColor) -> UnlitMaterial { UnlitMaterial(color: color) }

    private static func text(_ string: String, size: CGFloat) -> Entity {
        let label = ModelEntity(
            mesh: .generateText(string, extrusionDepth: 0.0004, font: .systemFont(ofSize: size, weight: .bold)),
            materials: [unlit(.white)]
        )
        label.components.set(BillboardComponent())
        return label
    }

    /// Redraws a line of bars, reusing the entities already there.
    private static func fill(_ line: Entity, with segments: [(SIMD3<Float>, SIMD3<Float>)], thickness: Float, color: UIColor, lift: Float = 0) {
        let bars = Array(line.children)
        for (i, (a, b)) in segments.enumerated() {
            let bar: Entity
            if i < bars.count {
                bar = bars[i]
            } else {
                bar = ModelEntity(mesh: unitBox, materials: [unlit(color)])
                line.addChild(bar)
            }
            let d = b - a, length = simd_length(d)
            bar.isEnabled = length > 1e-5
            guard bar.isEnabled else { continue }
            bar.transform = Transform(scale: SIMD3(thickness, thickness, length + thickness),
                                      rotation: simd_quatf(from: SIMD3(0, 0, 1), to: d / length),
                                      translation: (a + b) / 2 + SIMD3(0, lift, 0))
        }
        for bar in bars.dropFirst(segments.count) { bar.isEnabled = false }
    }
}
