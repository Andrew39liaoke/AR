import NursingHomeNavCore
import RealityKit
import UIKit

/// The building at hand while navigating (叠层小楼模型): coloured slabs of the walkable floor, and on them the scanned
/// rooms (沙盘) as soon as those are ready (`show`).
/// - Looking: the stacked storeys, turned by dragging and zoomed with two hands like the mapping sandbox.
/// - Choosing a destination: the same building, stairs and all, turned upright and locked, its upper storeys
///   raised just enough that none hides another. Every storey can be tapped, which opens it.
/// - A storey opened (`open`): laid out facing the user, as large as is comfortable, with the magnifier beside it once
///   a spot is chosen. The rest of the building waits small at the top right, to change storey.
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
    /// Space for an opened storey, and the larger side of the small building beside it (m).
    private static let sheetSize = SIMD2<Float>(0.44, 0.40)
    private static let smallSize: Float = 0.13
    /// Width of the HUD panel (280 points).
    private static let controlsWidth: Float = 0.206
    private static let moveSeconds: TimeInterval = 0.45

    /// Placed in the world, upright, its x axis to the user's right.
    let root = Entity()
    /// Fixed frame facing the eyes: x right, y up, z towards the user. Hand movements are read in it.
    let panel = Entity()

    private let building = Entity()
    /// The opened storey lies in the panel's plane here.
    private let board = Entity()
    let loupe: FloorLoupe
    /// Where the HUD panel stands while a storey is opened: right of the magnifier, facing the eyes. In its usual place
    /// in front of the head it would cover the magnifier whenever the user looks there without turning their head.
    let controlsPlace = Entity()
    /// What the magnifier covers: a ring on the opened storey and a line to the magnifier.
    private let coverage = Entity()
    /// Radius 1; scaled to what the magnifier covers.
    private let coverageRing: ModelEntity
    private let coverageLine: ModelEntity
    /// To take hold of the building while looking; one plate per storey while choosing.
    private let grab = Entity()
    private let routeLine = Entity()
    private let stairsLines = Entity()

    private struct StoreyNode {
        /// Slab at y = 0, in model x, z.
        let entity: Entity
        let slab: ModelEntity
        /// Tap target while choosing: its upper face is exactly the slab.
        let plate: Entity
        let label: Entity
        /// Lies over the sign's plate while the storey is opened.
        let openSign: Entity
        /// Names, shown while choosing only.
        let names: Entity
        /// Its stairs at their true height, shown while it is opened.
        let stairs: Entity
        /// Takes its place in the small building while it is opened.
        let stand: ModelEntity
    }
    private var nodes: [StoreyNode] = []
    private var pins: [(poi: NamedPOI, storey: Int)] = []
    /// What is marked on each storey, for the magnifier.
    private var points: [Int: [FloorLoupe.Point]] = [:]
    private let userMarker = Entity()
    private let pickMarker = Entity()
    private let pickStem = Entity()

    private(set) var model: StackedFloorModel?
    private(set) var isChoosing = false
    private(set) var openStorey: Int?
    private var sheet: StackedFloorModel.Sheet?
    /// Model direction (X, Z; the map's too) from the user to the back of the building.
    private var away = SIMD2<Float>(0, -1)
    private var settledAt: TimeInterval = 0
    /// Storeys are on their way to a new place: a tap now would not mean what it seems to hit.
    var isMoving: Bool { CACurrentMediaTime() < settledAt }
    /// Angle at which the user looks down at the building.
    private static let elevation = atan2(reachOffset.down, simd_length(SIMD2(reachOffset.forward, reachOffset.left)))
    private var shownZoom: Float = 1
    private(set) var zoom: Float = 1
    private var yaw: Float = 0
    private var tilt: Float = 0
    private var pick: SIMD3<Float>?
    /// The chosen spot is shown in the magnifier.
    private var isPickMagnified = false
    private var following: MiniatureFollow?
    var isGliding: Bool { following?.isGliding ?? false }
    /// How high the walls of the scanned rooms stand on the slabs (model metres; 0 without them).
    private var wallHeight: Float = 0
    var hasSandbox: Bool { wallHeight > 0 }
    /// Counts the buildings shown, so that rooms generated for an earlier one are not put on the next.
    private var installed = 0

    private static let storeyColors: [UIColor] = [
        UIColor(red: 0.30, green: 0.62, blue: 0.95, alpha: 1),
        UIColor(red: 0.42, green: 0.80, blue: 0.55, alpha: 1),
        UIColor(red: 0.95, green: 0.72, blue: 0.30, alpha: 1),
        UIColor(red: 0.80, green: 0.52, blue: 0.95, alpha: 1)
    ]
    private static let walkableColor = UIColor(red: 0.50, green: 0.88, blue: 0.80, alpha: 1)
    private static let scannedFloorColor = UIColor(red: 0.27, green: 0.47, blue: 0.45, alpha: 1)
    private static let routeColor = UIColor(red: 0.75, green: 1, blue: 1, alpha: 1)
    private static let stairsColor = UIColor(red: 1, green: 0.6, blue: 0.15, alpha: 1)
    private static let userColor = UIColor(red: 0.2, green: 1, blue: 0.45, alpha: 1)
    private static let pickColor = UIColor(red: 1, green: 0.25, blue: 0.25, alpha: 1)
    /// The opened storey in the small building.
    private static let userLevelColor = UIColor(red: 0.37, green: 0.84, blue: 0.93, alpha: 1)
    private static let pinColor = UIColor(red: 0.1, green: 0.25, blue: 0.6, alpha: 1)
    private static let unitBox = MeshResource.generateBox(size: 1)
    private static let unitShape = ShapeResource.generateBox(size: SIMD3(repeating: 1))

    init() {
        // The magnifier's own marker: the exact spot in a ring.
        let marker = Entity()
        marker.addChild(ModelEntity(mesh: .generateSphere(radius: 0.005), materials: [Self.onTop(Self.pickColor)]))
        if let ring = try? FloorLoupe.ring(radius: 0.011, width: 0.002) {
            marker.addChild(ModelEntity(mesh: ring, materials: [Self.onTop(Self.pickColor)]))
        }
        loupe = FloorLoupe(marker: marker, user: ModelEntity(mesh: .generateSphere(radius: 0.005), materials: [Self.onTop(Self.userColor)]))
        coverageLine = ModelEntity(mesh: Self.unitBox, materials: [Self.onTop(.white)])
        coverageRing = ModelEntity()
        if let ring = try? FloorLoupe.ring(radius: 1, width: 0.018) {
            coverageRing.model = ModelComponent(mesh: ring, materials: [Self.onTop(.white)])
        }
        root.name = "FloorMiniatureRoot"
        root.isEnabled = false
        root.addChild(panel)
        root.addChild(building)
        panel.addChild(board)
        panel.addChild(loupe.root)
        panel.addChild(controlsPlace)
        panel.addChild(coverage)
        coverage.addChild(coverageLine)
        coverage.addChild(coverageRing)
        coverage.isEnabled = false
        loupe.onMove = { [weak self] in self?.showCoverage() }
        building.addChild(grab)

        // The user: a dot with a nose in the walking direction (−z at no rotation).
        userMarker.addChild(ModelEntity(mesh: .generateSphere(radius: 0.005), materials: [Self.onTop(Self.userColor)]))
        let nose = ModelEntity(mesh: .generateBox(size: SIMD3(0.003, 0.002, 0.011)), materials: [Self.onTop(Self.userColor)])
        nose.position.z = -0.008
        userMarker.addChild(nose)
        // The goal: a dot in a ring on the exact spot, and a pin that can be seen from the side.
        pickMarker.addChild(ModelEntity(mesh: .generateSphere(radius: 0.0045), materials: [Self.onTop(Self.pickColor)]))
        for k in 0..<20 {
            let a = Float(k) / 20 * 2 * .pi
            let bead = ModelEntity(mesh: .generateSphere(radius: 0.0014), materials: [Self.onTop(Self.pickColor)])
            bead.position = SIMD3(cos(a), 0, sin(a)) * 0.009
            pickMarker.addChild(bead)
        }
        let stem = ModelEntity(mesh: .generateCylinder(height: 0.03, radius: 0.0015), materials: [Self.unlit(.white)])
        stem.position.y = 0.015
        let head = ModelEntity(mesh: .generateSphere(radius: 0.007), materials: [Self.onTop(Self.pickColor)])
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
            plate.components.set(CollisionComponent(shapes: [Self.unitShape]))   // sized by its scale
            plate.isEnabled = false
            entity.addChild(plate)

            let (label, openSign) = Self.storeyLabel(storey.label)
            building.addChild(label)
            let names = Entity()
            names.isEnabled = false
            entity.addChild(names)
            let stairs = Entity()
            stairs.isEnabled = false
            entity.addChild(stairs)
            let stand = ModelEntity()
            if let mesh = slab.model?.mesh {
                var material = Self.unlit(Self.userLevelColor)
                material.faceCulling = .none
                stand.model = ModelComponent(mesh: mesh, materials: [material])
            }
            stand.isEnabled = false
            building.addChild(stand)
            building.addChild(entity)
            nodes.append(StoreyNode(entity: entity, slab: slab, plate: plate, label: label, openSign: openSign, names: names, stairs: stairs, stand: stand))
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

    /// Puts the scanned rooms on the slabs; all at once, when every mesh is ready. False if they do not belong to the
    /// building shown (any more).
    func show(_ sandbox: StoreySandbox, region: NavMeshWalkableRegion) async -> Bool {
        guard let model, sandbox.storeys.map(\.floorID) == model.storeys.map(\.floorID) else { return false }
        let building = installed
        let (rooms, stairs, flights) = await Task.detached(priority: .userInitiated) {
            var rooms: [(storey: Int, layer: MapVisualLayer, mesh: MeshResource)] = []
            for (i, storey) in sandbox.storeys.enumerated() {
                for part in storey.layers {
                    if let mesh = await Self.resource(model.sandboxMesh(part.mesh, storey: i)) { rooms.append((i, part.layer, mesh)) }
                }
            }
            var flights: [(storey: Int, mesh: MeshResource)] = []
            for i in sandbox.storeys.indices {
                if let mesh = await Self.resource(model.sandboxMesh(sandbox.stairs(at: i, of: model), storey: i)) { flights.append((i, mesh)) }
            }
            return (rooms, await Self.resource(model.sandboxStairs(sandbox.stairs)), flights)
        }.value
        guard building == installed, !rooms.isEmpty else { return false }
        for room in rooms {
            var material = SemanticMapEntityBuilder.makeLayerMaterial(layer: room.layer, style: .miniatureModel)
            if room.layer == .floor, var floor = material as? PhysicallyBasedMaterial {
                floor.baseColor = .init(tint: Self.scannedFloorColor)   // darker than where one can go
                material = floor
            }
            nodes[room.storey].entity.addChild(ModelEntity(mesh: room.mesh, materials: [material]))
        }
        let stairsMaterial = SemanticMapEntityBuilder.makeLayerMaterial(layer: .stairs, style: .miniatureModel)
        if let stairs { stairsLines.addChild(ModelEntity(mesh: stairs, materials: [stairsMaterial])) }
        for flight in flights { nodes[flight.storey].stairs.addChild(ModelEntity(mesh: flight.mesh, materials: [stairsMaterial])) }
        for node in nodes {
            // The slab stays on top of the scanned floor as the place to tap: everywhere one can walk.
            var material = PhysicallyBasedMaterial()
            material.baseColor = .init(tint: Self.walkableColor)
            material.roughness = 0.8
            material.metallic = 0.0
            material.faceCulling = .none
            node.slab.model?.materials = [material]
            node.slab.position.y = 0.0015
        }
        wallHeight = StoreySandbox.wallHeight * model.scale
        if isChoosing { arrange(animated: true) }
        Task { await prepareLoupe(sandbox, region: region) }
        return true
    }

    /// Draws the storeys for the magnifier in the background, one after the other.
    private func prepareLoupe(_ sandbox: StoreySandbox, region: NavMeshWalkableRegion) async {
        guard let model else { return }
        let building = installed, start = CACurrentMediaTime()
        for i in model.storeys.indices {
            let page = await Task.detached(priority: .utility) { () -> (StoreyImage, TextureResource)? in
                guard let image = StoreyImage(sandbox: sandbox, storey: i, model: model, region: region), let texture = await image.texture() else { return nil }
                return (image, texture)
            }.value
            guard building == installed else { return }
            guard let page else { continue }
            loupe.add(storey: i, image: page.0, texture: page.1, points: points[i] ?? [])
            if openStorey == i, isPickMagnified { showLoupe() }
        }
        // What otherwise appears for the first time on a tap; see `FloorLoupe.warmUp`.
        if !isChoosing {
            for part in nodes.flatMap({ [$0.names, $0.stairs, $0.stand, $0.openSign] }) {
                part.scale = SIMD3(repeating: 0.001)
                part.isEnabled = true
            }
            await loupe.warmUp()
            guard building == installed else { return }
            for (i, node) in nodes.enumerated() {
                for part in [node.names, node.stairs, node.stand, node.openSign] { part.scale = .one }
                node.names.isEnabled = isChoosing && (openStorey == nil || openStorey == i)
                for part in [node.stairs, node.stand, node.openSign] { part.isEnabled = openStorey == i }
            }
        }
        print(String(format: "[Loupe] %d storeys drawn in %.0f ms", model.storeys.count, (CACurrentMediaTime() - start) * 1000))
    }

    private nonisolated static func resource(_ mesh: SmoothMeshBuffers) async -> MeshResource? {
        guard !mesh.isEmpty else { return nil }
        return try? await SemanticMapEntityBuilder.makeMeshResource(name: "Sandbox", positions: mesh.vertices, normals: mesh.normals,
                                                                    indices: mesh.triangleIndices)
    }

    private func addPoint(_ name: String, at point: SIMD3<Float>, storey i: Int, color: UIColor) {
        guard let model else { return }
        let p = model.modelPoint(point)
        let dot = ModelEntity(mesh: .generateSphere(radius: 0.004), materials: [Self.unlit(color)])
        dot.position = SIMD3(p.x, 0.002, p.z)
        nodes[i].entity.addChild(dot)
        let label = FloorLoupe.text(name, size: 0.011, centered: true)
        label.components.set(BillboardComponent())
        label.position = SIMD3(p.x, 0.008, p.z)
        nodes[i].names.addChild(label)
        points[i, default: []].append(.init(name: name, xz: SIMD2(point.x, point.z), color: color))
    }

    func clear() {
        userMarker.removeFromParent()
        pickMarker.removeFromParent()
        for node in nodes {
            node.entity.removeFromParent()
            node.label.removeFromParent()
            node.stand.removeFromParent()
        }
        loupe.clear()
        coverage.isEnabled = false
        points = [:]
        openStorey = nil
        sheet = nil
        isPickMagnified = false
        nodes = []
        pins = []
        for child in Array(stairsLines.children) { child.removeFromParent() }
        Self.fill(routeLine, with: [], thickness: 0, color: .white)
        model = nil
        installed += 1
        wallHeight = 0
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
            loupe.setUser(nil)
            return
        }
        loupe.setUser(i == openStorey ? SIMD2(feet.x, feet.z) : nil)
        if userMarker.parent !== nodes[i].entity { nodes[i].entity.addChild(userMarker) }
        let p = model.modelPoint(feet)
        userMarker.position = SIMD3(p.x, 0.005, p.z)
        userMarker.orientation = simd_quatf(angle: atan2(-ahead.x, -ahead.y), axis: SIMD3(0, 1, 0))
    }

    enum Magnifying {
        case none
        /// Centred on the spot; moved there without a break; or only the marker, the picture staying as it is.
        case centered, following, still
    }

    /// The goal (chosen or being walked to), and whether the magnifier shows it.
    func setPick(_ point: SIMD3<Float>?, magnified: Magnifying = .none) {
        pick = point
        isPickMagnified = magnified != .none && point != nil
        defer { showLoupe(magnified) }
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
        openStorey = nil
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
        openStorey = nil
        arrange(animated: true)
        showLoupe()
    }

    /// Lays a storey out facing the user, or (nil) puts it back into the building.
    func open(_ storey: Int?) {
        guard isChoosing, storey != openStorey else { return }
        openStorey = storey
        arrange(animated: true)
        showLoupe()
    }

    private func showLoupe(_ how: Magnifying = .centered) {
        guard let openStorey, isPickMagnified, let pick, model?.storeyIndex(forMapY: pick.y) == openStorey else {
            loupe.hide()
            coverage.isEnabled = false
            return
        }
        let xz = SIMD2(pick.x, pick.z)
        if how == .following, loupe.isShown {
            loupe.track(xz)
        } else {
            loupe.show(xz, storey: openStorey, away: away, keepsPicture: how == .still)
        }
        showCoverage()
    }

    /// Rings the part of the opened storey seen in the magnifier.
    private func showCoverage() {
        guard let model, let sheet, openStorey != nil, loupe.isShown else {
            coverage.isEnabled = false
            return
        }
        let radius = FloorLoupe.radius / FloorLoupe.scale * model.scale * sheet.scale
        let at = model.point(loupe.view.center, on: sheet, away: away)
        let from = SIMD3(at.x, at.y, 0.002), to = loupe.root.position
        coverageRing.transform = Transform(scale: SIMD3(repeating: radius), translation: from)
        let d = to - from, length = simd_length(d), gap = length - radius - FloorLoupe.radius
        coverageLine.isEnabled = gap > 0.004
        coverageLine.transform = Transform(scale: SIMD3(0.0012, 0.0012, max(gap, 0.001)), rotation: simd_quatf(from: SIMD3(0, 0, 1), to: d / length),
                                           translation: from + d / length * (radius + gap / 2))
        coverage.isEnabled = true
    }

    /// A drag while looking, in metres on the panel: sideways turns the building with the hand, down tips it
    /// towards the user.
    func turn(by hand: SIMD2<Float>) {
        guard openStorey == nil else { return }
        yaw += hand.x * 8
        guard !isChoosing else {
            // Stays upright; the storeys are set apart anew for the new side once it is let go.
            building.stopAllAnimations(recursive: false)
            building.orientation = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))
            return
        }
        tilt = simd_clamp(tilt - hand.y * 5, Self.tiltRange.lowerBound, Self.tiltRange.upperBound)
        poseBuilding()
    }

    func turnEnded() {
        if isChoosing { arrange(animated: true) }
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
        if animated { settledAt = CACurrentMediaTime() + Self.moveSeconds }
        func put(_ entity: Entity, _ transform: Transform) {
            entity.stopAllAnimations(recursive: false)
            if animated {
                entity.move(to: transform, relativeTo: entity.parent, duration: Self.moveSeconds, timingFunction: .easeInOut)
            } else {
                entity.transform = transform
            }
        }
        var gap = model.storeyGap
        // Model direction (x, z) from the user to the back of the building.
        let back = simd_quatf(angle: -yaw, axis: SIMD3(0, 1, 0)).act(SIMD3(0, 0, -1))
        let turn = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))
        away = SIMD2(back.x, back.z)
        let away = away, right = SIMD2(-away.y, away.x)
        sheet = openStorey.map { model.sheet(storey: $0, away: away, within: Self.sheetSize) }
        let between = Float(max(0, nodes.count - 1))
        if isChoosing {
            // The walls of a storey must not reach into the one above either.
            let walls = wallHeight * cos(Self.elevation)
            gap = model.clearGap(away: away, elevation: Self.elevation, margin: max(Self.choosingMargin, walls + 0.008))
            let extents = nodes.indices.map { model.extent(storey: $0, away: away) }
            let depth = (extents.map(\.hi.y).max() ?? 0) - (extents.map(\.lo.y).min() ?? 0)
            let height = between * gap * cos(Self.elevation) + depth * sin(Self.elevation)
            if let sheet {
                let beside = max(sheet.size.x / 2, 0.15) + 0.02 + FloorLoupe.radius
                loupe.root.position = SIMD3(beside, -0.045, 0.015)
                // As far from the eyes as the middle of the board, so turned around them rather than further out.
                let reach = simd_length(SIMD3(Self.reachOffset.forward, Self.reachOffset.left, Self.reachOffset.down))
                let aside = atan((beside + FloorLoupe.radius) / reach) + (Self.controlsWidth / 2 + 0.02) / reach
                controlsPlace.transform = Transform(rotation: simd_quatf(angle: -aside, axis: SIMD3(0, 1, 0)),
                                                    translation: SIMD3(reach * sin(aside), -0.045, reach * (1 - cos(aside))))
                let width = (extents.map(\.hi.x).max() ?? 0) - (extents.map(\.lo.x).min() ?? 0)
                let small = Self.smallSize / max(width, height, 0.01)
                shownZoom = sheet.scale
                put(building, Transform(scale: SIMD3(repeating: small), rotation: turn,
                                        translation: panel.orientation.act(SIMD3(beside + 0.02, 0.155, 0))))
            } else {
                shownZoom = min(max(zoom, Self.choosingZoom), Self.choosingHeight / max(height, 0.01))
                put(building, Transform(scale: SIMD3(repeating: shownZoom), rotation: turn))
            }
            for (i, node) in nodes.enumerated() {
                // Square to the user and a little larger than the slab: a tap just beside the edge still counts,
                // and the plate never reaches in front of another storey.
                let e = extents[i], middle = right * ((e.lo.x + e.hi.x) / 2) + away * ((e.lo.y + e.hi.y) / 2)
                // In the small building it fills all the room up to the next storey.
                let inSmall = openStorey != nil && openStorey != i
                let thickness = inSmall ? gap * 0.9 : 0.006
                node.plate.transform = Transform(scale: SIMD3(e.hi.x - e.lo.x + 0.024, thickness, e.hi.y - e.lo.y + 0.024),
                                                 rotation: simd_quatf(angle: -yaw, axis: SIMD3(0, 1, 0)),
                                                 translation: SIMD3(middle.x, inSmall ? 0 : -thickness / 2, middle.y))
            }
        } else {
            shownZoom = zoom
            put(building, standing)
        }
        for (i, node) in nodes.enumerated() {
            let y = (Float(i) - between / 2) * gap, storey = model.storeys[i]
            let isOpen = i == openStorey
            let home = isOpen ? board : building
            if node.entity.parent !== home { node.entity.setParent(home, preservingWorldTransform: true) }
            if isOpen, let sheet {
                // Seen from straight above: up in the model is towards the user.
                put(node.entity, Transform(scale: SIMD3(repeating: sheet.scale), rotation: simd_quatf(angle: .pi / 2, axis: SIMD3(1, 0, 0)) * turn,
                                           translation: SIMD3(-sheet.middle * sheet.scale, 0)))
            } else {
                put(node.entity, Transform(translation: SIMD3(0, y, 0)))
            }
            node.stand.transform = Transform(translation: SIMD3(0, y, 0))
            node.stand.isEnabled = isOpen
            node.stairs.isEnabled = isOpen
            if isChoosing {
                // Left of the storey, where it covers none of them; larger on the small building.
                let e = model.extent(storey: i, away: away)
                let larger: Float = openStorey == nil ? 1 : 2.2
                let p = right * (e.lo.x - 0.034 * larger) + away * ((e.lo.y + e.hi.y) / 2)
                put(node.label, Transform(scale: SIMD3(repeating: larger), translation: SIMD3(p.x, y, p.y)))
            } else {
                put(node.label, Transform(translation: SIMD3(storey.minXZ.x + 0.018, y + 0.014, storey.maxXZ.y + 0.006)))
            }
            node.openSign.isEnabled = isOpen
        }
        // Route and stairs reach from storey to storey whatever the distance.
        let stretch = gap / model.storeyGap
        for line in [routeLine, stairsLines] {
            put(line, Transform(scale: SIMD3(1, stretch, 1), translation: SIMD3(0, -between / 2 * gap, 0)))
        }
        grab.isEnabled = !isChoosing
        // Only the dot on the floor is to be taken hold of; the pin's head would be reached for instead.
        pickStem.isEnabled = !isChoosing
        for (i, node) in nodes.enumerated() {
            node.plate.isEnabled = isChoosing
            node.names.isEnabled = isChoosing && (openStorey == nil || openStorey == i)
        }
    }

    // MARK: - Hits

    /// The storey whose plan was touched while choosing.
    func storey(of entity: Entity) -> Int? {
        nodes.firstIndex { $0.plate === entity || $0.label === entity }
    }

    func isLabel(_ entity: Entity) -> Bool {
        nodes.contains { $0.label === entity }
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
        entity === grab || entity === loupe.disc || storey(of: entity) != nil
    }

    /// The map X, Z seen in the magnifier at `point` (in the panel's frame) with their eyes at `eye` (world).
    func loupePoint(seenAt point: SIMD3<Float>, eye: SIMD3<Float>, clamped: Bool = false) -> SIMD2<Float>? {
        loupe.map(seenAt: loupe.root.convert(position: point, from: panel), from: loupe.root.convert(position: eye, from: nil), clamped: clamped)
    }

    // MARK: - Placement

    /// Down-left within reach, facing the user; `follow` takes it along from there.
    func place(headPose: simd_float4x4) {
        let forward = Self.heading(headPose)
        following = MiniatureFollow(head: headPose.translation, heading: SIMD2(forward.x, forward.z),
                                    ahead: Self.reachOffset.forward, left: Self.reachOffset.left)
        stand()
    }

    /// Takes it along once the user walks away from it or turns their back on it; returns why it began to move.
    /// Call at every frame while `isGliding`, else a few times a second.
    func follow(headPose: simd_float4x4, now: TimeInterval) -> String? {
        let forward = Self.heading(headPose)
        let reason = following?.update(head: headPose.translation, facing: SIMD2(forward.x, forward.z), now: now)
        if isGliding { stand() }
        return reason?.rawValue
    }

    private func stand() {
        guard let following else { return }
        let head = following.position
        let forward = SIMD3(following.heading.x, 0, following.heading.y)
        let right = SIMD3<Float>(-forward.z, 0, forward.x)
        let position = head + forward * Self.reachOffset.forward - right * Self.reachOffset.left - SIMD3(0, Self.reachOffset.down, 0)
        // Upright, its front towards the user; the panel also leans back to face the eyes.
        let z = simd_normalize(SIMD3(head.x - position.x, 0, head.z - position.z))
        let turned = simd_quatf(simd_float3x3(simd_cross(SIMD3(0, 1, 0), z), SIMD3(0, 1, 0), z))
        let toEyes = turned.inverse.act(simd_normalize(head - position))
        panel.orientation = simd_quatf(angle: -atan2(toEyes.y, toEyes.z), axis: SIMD3(1, 0, 0))
        root.transform = Transform(rotation: turned, translation: position)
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

    /// Seen through the walls of the rooms: names, where the user is, the goal and the route.
    private static func onTop(_ color: UIColor) -> UnlitMaterial {
        var material = UnlitMaterial(color: color)
        material.readsDepth = false
        material.blending = .transparent(opacity: 1.0)   // drawn after the solid rooms
        return material
    }

    private static let labelColor = UIColor(red: 0.12, green: 0.16, blue: 0.20, alpha: 1)
    private static let openLabelColor = UIColor(red: 0.05, green: 0.50, blue: 0.62, alpha: 1)

    /// The sign of a storey, which opens it when tapped.
    private static func storeyLabel(_ string: String) -> (Entity, Entity) {
        let text = FloorLoupe.text(string, size: 0.016)
        let bounds = text.visualBounds(relativeTo: text)
        text.position = SIMD3(-bounds.center.x, -bounds.center.y, 0.001)
        let size = SIMD2(bounds.extents.x + 0.014, 0.024)
        let shape = MeshResource.generatePlane(width: size.x, height: size.y, cornerRadius: size.y / 2)
        let plate = ModelEntity(mesh: shape, materials: [onTop(labelColor)])
        let open = ModelEntity(mesh: shape, materials: [onTop(openLabelColor)])
        open.position.z = 0.0005
        open.isEnabled = false
        let label = Entity()
        label.addChild(plate)
        label.addChild(open)
        label.addChild(text)
        label.components.set(BillboardComponent())
        label.components.set(InputTargetComponent())
        label.components.set(CollisionComponent(shapes: [.generateBox(size: SIMD3(size.x + 0.006, size.y + 0.006, 0.010))]))
        return (label, open)
    }

    /// Redraws a line of bars, reusing the entities already there.
    private static func fill(_ line: Entity, with segments: [(SIMD3<Float>, SIMD3<Float>)], thickness: Float, color: UIColor, lift: Float = 0) {
        let bars = Array(line.children)
        var material: UnlitMaterial?   // one for all new bars
        for (i, (a, b)) in segments.enumerated() {
            let bar: Entity
            if i < bars.count {
                bar = bars[i]
            } else {
                let shared = material ?? onTop(color)
                material = shared
                bar = ModelEntity(mesh: unitBox, materials: [shared])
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
