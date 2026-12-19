import NursingHomeNavCore
import RealityKit
import UIKit

/// The magnifier (放大镜) beside an opened storey: a round picture of the few metres around the chosen spot, with the
/// marker, the names nearby and the user on it. The picture is made once per storey (`StoreyImage`); moving only
/// changes which part of it is on the disc.
@MainActor
final class FloorLoupe {
    /// Radius (m), and shown metres per map metre: about 3 m to every side.
    static let radius: Float = 0.105
    static let scale: Float = 0.0333

    /// Lies in the panel's plane: x right, y away from the user, z towards their eyes.
    let root = Entity()
    /// What is touched.
    let disc = ModelEntity()

    struct Point {
        let name: String
        let xz: SIMD2<Float>
        let color: UIColor
    }

    private(set) var view = LoupeView(center: .zero, away: SIMD2(0, -1), scale: FloorLoupe.scale)
    var isShown: Bool { root.isEnabled && !isWarming }
    private var isWarming = false

    private let mesh: LowLevelMesh?
    private let marker: Entity
    private let user: Entity
    /// Everything of one storey, made once so that opening it takes no time.
    private struct Page {
        let image: StoreyImage
        let material: UnlitMaterial
        let root: Entity
        let points: [(xz: SIMD2<Float>, entity: Entity)]
    }
    private var pages: [Int: Page] = [:]
    private var current: Int?
    /// The part of the storey it shows has changed.
    var onMove: (() -> Void)?
    private var pick = SIMD2<Float>.zero
    private var userAt: SIMD2<Float>?
    private var sliding: Task<Void, Never>?

    private static let segments = 72
    private struct Vertex {
        var position: SIMD3<Float>
        var uv: SIMD2<Float>
    }

    init(marker: Entity, user: Entity) {
        self.marker = marker
        self.user = user
        mesh = try? Self.makeDisc()
        root.name = "FloorLoupe"
        root.isEnabled = false
        root.addChild(disc)
        root.addChild(marker)
        root.addChild(user)
        marker.position.z = 0.004
        user.position.z = 0.003
        if let ring = try? Self.ring(radius: Self.radius, width: 0.0025) {
            let frame = ModelEntity(mesh: ring, materials: [UnlitMaterial(color: .white)])
            frame.position.z = 0.001
            root.addChild(frame)
        }
        // "1 米" below the disc.
        let bar = ModelEntity(mesh: .generateBox(size: SIMD3(Self.scale, 0.0015, 0.0005)), materials: [UnlitMaterial(color: .white)])
        bar.position = SIMD3(0.055, -Self.radius - 0.008, 0)
        for x in [-0.5, 0.5] as [Float] {
            let end = ModelEntity(mesh: .generateBox(size: SIMD3(0.0015, 0.007, 0.0005)), materials: [UnlitMaterial(color: .white)])
            end.position.x = x * Self.scale
            bar.addChild(end)
        }
        root.addChild(bar)
        let label = Self.text("1 米", size: 0.010)
        label.position = SIMD3(0.055 + Self.scale / 2 + 0.005, -Self.radius - 0.0115, 0)
        root.addChild(label)
        disc.components.set(InputTargetComponent())
        // Its front face is exactly the disc.
        disc.components.set(CollisionComponent(shapes: [
            ShapeResource.generateBox(size: SIMD3(2 * Self.radius, 2 * Self.radius, 0.006)).offsetBy(translation: SIMD3(0, 0, -0.003))
        ]))
        if let mesh {
            Task { [weak self] in
                guard let resource = try? await MeshResource(from: mesh) else { return }
                self?.disc.model = ModelComponent(mesh: resource, materials: self?.disc.model?.materials ?? [UnlitMaterial(color: .darkGray)])
            }
        }
    }

    func add(storey: Int, image: StoreyImage, texture: TextureResource, points: [Point]) {
        let holder = Entity()
        holder.isEnabled = false
        root.addChild(holder)
        let placed = points.map { point -> (SIMD2<Float>, Entity) in
            let entity = Entity()
            entity.addChild(ModelEntity(mesh: .generateSphere(radius: 0.004), materials: [UnlitMaterial(color: point.color)]))
            let label = Self.text(point.name, size: 0.011, centered: true)
            label.position = SIMD3(0, 0.008, 0.002)
            entity.addChild(label)
            holder.addChild(entity)
            return (point.xz, entity)
        }
        pages[storey] = Page(image: image, material: UnlitMaterial(texture: texture), root: holder, points: placed)
    }

    /// Shows every page once, too small to be seen: what is shown for the first time holds up the picture, which
    /// should not happen on the tap that opens it.
    func warmUp() async {
        guard !root.isEnabled else { return }
        isWarming = true
        root.scale = SIMD3(repeating: 0.001)
        root.isEnabled = true
        for page in pages.values {
            disc.model?.materials = [page.material]
            page.root.isEnabled = true
            try? await Task.sleep(for: .milliseconds(150))
            guard isWarming else { return }
        }
        endWarmUp()
    }

    private func endWarmUp() {
        guard isWarming else { return }
        isWarming = false
        root.isEnabled = false
        root.scale = .one
        for page in pages.values { page.root.isEnabled = false }
        current = nil
    }

    func clear() {
        hide()
        for page in pages.values { page.root.removeFromParent() }
        pages = [:]
        current = nil
    }

    /// Opens over `point` of a storey or moves there; with `keepsPicture` only the marker moves.
    func show(_ point: SIMD2<Float>, storey: Int, away: SIMD2<Float>, keepsPicture: Bool = false) {
        endWarmUp()
        guard let page = pages[storey] else { return hide() }
        pick = point
        if current != storey {
            current = storey
            for (i, other) in pages { other.root.isEnabled = i == storey }
            disc.model?.materials = [page.material]
            hide()
        }
        if !isShown || away != view.away {
            sliding?.cancel()
            view.center = point
            view.away = away
            root.isEnabled = true
        } else if !keepsPicture, simd_distance(view.center, point) > 1e-3 {
            slide(to: point)
        }
        refresh()
    }

    /// The marker follows the finger on the opened storey: the picture goes along at once.
    func track(_ point: SIMD2<Float>) {
        sliding?.cancel()
        pick = point
        view.center = point
        refresh()
    }

    func hide() {
        endWarmUp()
        sliding?.cancel()
        root.isEnabled = false
    }

    func setUser(_ xz: SIMD2<Float>?) {
        userAt = xz
        if isShown { refresh() }
    }

    /// The map X, Z seen at `point` with the eyes at `eye` (both in `root`'s frame); nil outside the disc.
    func map(seenAt point: SIMD3<Float>, from eye: SIMD3<Float>, clamped: Bool = false) -> SIMD2<Float>? {
        let drop = eye.z - point.z
        guard eye.z > 1e-3, drop > 1e-3 else { return nil }
        let hit = eye + (point - eye) * (eye.z / drop)
        var p = SIMD2(hit.x, hit.y)
        let limit = Self.radius - 0.006
        if simd_length(p) > limit {
            guard clamped || simd_length(p) < Self.radius + 0.01 else { return nil }
            p = simd_normalize(p) * limit
        }
        return view.map(p)
    }

    private func slide(to target: SIMD2<Float>) {
        sliding?.cancel()
        let from = view.center, start = CACurrentMediaTime()
        sliding = Task { [weak self] in
            while !Task.isCancelled, let self {
                let f = Float(min(1, (CACurrentMediaTime() - start) / 0.26))
                self.view.center = from + (target - from) * (f * f * (3 - 2 * f))
                self.refresh()
                if f >= 1 { return }
                try? await Task.sleep(for: .milliseconds(8))
            }
        }
    }

    private func refresh() {
        let limit = Self.radius - 0.008
        func put(_ entity: Entity, _ xz: SIMD2<Float>) {
            let p = view.point(xz)
            entity.isEnabled = simd_length(p) < limit
            entity.position = SIMD3(p.x, p.y, entity.position.z)
        }
        put(marker, pick)
        if let userAt { put(user, userAt) } else { user.isEnabled = false }
        guard let mesh, let page = current.flatMap({ pages[$0] }) else { return }
        for point in page.points { put(point.entity, point.xz) }
        defer { onMove?() }
        mesh.withUnsafeMutableBytes(bufferIndex: 0) { raw in
            let vertices = raw.bindMemory(to: Vertex.self)
            for i in 0...Self.segments {
                let p = Self.rim(i), uv = page.image.uv(view.map(p))
                // Texture coordinates run upwards, the picture's rows downwards.
                vertices[i] = Vertex(position: SIMD3(p.x, p.y, 0), uv: SIMD2(uv.x, 1 - uv.y))
            }
        }
    }

    /// The middle, then the rim.
    private static func rim(_ i: Int) -> SIMD2<Float> {
        guard i > 0 else { return .zero }
        let a = Float(i - 1) / Float(segments) * 2 * .pi
        return SIMD2(cos(a), sin(a)) * radius
    }

    private static func makeDisc() throws -> LowLevelMesh {
        var descriptor = LowLevelMesh.Descriptor()
        descriptor.vertexCapacity = segments + 1
        descriptor.indexCapacity = segments * 3
        descriptor.vertexAttributes = [
            .init(semantic: .position, format: .float3, offset: MemoryLayout<Vertex>.offset(of: \.position)!),
            .init(semantic: .uv0, format: .float2, offset: MemoryLayout<Vertex>.offset(of: \.uv)!)
        ]
        descriptor.vertexLayouts = [.init(bufferIndex: 0, bufferStride: MemoryLayout<Vertex>.stride)]
        let mesh = try LowLevelMesh(descriptor: descriptor)
        mesh.withUnsafeMutableBytes(bufferIndex: 0) { raw in
            let vertices = raw.bindMemory(to: Vertex.self)
            for i in 0...segments { vertices[i] = Vertex(position: SIMD3(rim(i), 0), uv: .zero) }
        }
        mesh.withUnsafeMutableIndices { raw in
            let indices = raw.bindMemory(to: UInt32.self)
            for i in 0..<segments {
                indices[i * 3] = 0
                indices[i * 3 + 1] = UInt32(i + 1)
                indices[i * 3 + 2] = UInt32((i + 1) % segments + 1)
            }
        }
        mesh.parts.replaceAll([.init(indexCount: segments * 3, topology: .triangle,
                                     bounds: BoundingBox(min: SIMD3(-radius, -radius, -0.001), max: SIMD3(radius, radius, 0.001)))])
        return mesh
    }

    /// Flat ring in the x, y plane.
    static func ring(radius: Float, width: Float) throws -> MeshResource {
        let n = 96
        var descriptor = MeshDescriptor(name: "ring")
        descriptor.positions = MeshBuffers.Positions((0..<n).flatMap { i -> [SIMD3<Float>] in
            let a = Float(i) / Float(n) * 2 * .pi, d = SIMD3(cos(a), sin(a), 0)
            return [d * radius, d * (radius + width)]
        })
        descriptor.primitives = .triangles((0..<n).flatMap { i -> [UInt32] in
            let a = UInt32(i * 2), b = UInt32((i + 1) % n * 2)
            return [a, a + 1, b + 1, a, b + 1, b]
        })
        return try MeshResource.generate(from: [descriptor])
    }

    static func text(_ string: String, size: CGFloat, centered: Bool = false) -> Entity {
        let mesh = MeshResource.generateText(string, extrusionDepth: 0.0003, font: .systemFont(ofSize: size, weight: .bold))
        var material = UnlitMaterial(color: .white)
        material.readsDepth = false
        material.blending = .transparent(opacity: 1.0)
        let label = ModelEntity(mesh: mesh, materials: [material])
        let holder = Entity()
        if centered { label.position.x = -mesh.bounds.center.x }
        holder.addChild(label)
        return holder
    }
}

extension StoreyImage {
    /// The picture for RealityKit; call it off the main actor.
    nonisolated func texture() async -> TextureResource? {
        guard let provider = CGDataProvider(data: Data(pixels) as CFData),
              let space = CGColorSpace(name: CGColorSpace.sRGB),
              let image = CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: width * 4, space: space,
                                  bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.noneSkipLast.rawValue), provider: provider,
                                  decode: nil, shouldInterpolate: true, intent: .defaultIntent) else { return nil }
        return try? await TextureResource(image: image, options: .init(semantic: .color))
    }
}
