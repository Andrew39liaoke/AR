import Foundation
import RealityKit
import RealityKitContent
import simd
import UIKit

/// Built-in lightweight visual provider for Milestone M1 verification.
///
/// Automatically checks `realityKitContentBundle` for user-authored Reality Composer Pro prefabs
/// (`Prefabs/FlatArrow` and `Prefabs/ArrivalEffect`) when populated, and falls back to clean
/// procedural meshes following the exact `-Z` forward / `+Y` up / bottom-center pivot contract.
@MainActor
final class DefaultPlaceholderVisualAssets: NavigationVisualAssetProvider {
    private var rcpFlatArrowTemplate: Entity?
    private var rcpArrivalTemplate: Entity?
    private var proceduralArrowMesh: MeshResource?
    private var activeArrivalEntity: Entity?
    private var arrivalAnimationTask: Task<Void, Never>?

    func preloadAssets() async throws {
        // Attempt to load Reality Composer Pro prefabs if the user has added visible geometry to them.
        if let flatPrefab = try? await Entity(named: "Prefabs/FlatArrow", in: realityKitContentBundle),
           hasRenderableModel(in: flatPrefab) {
            rcpFlatArrowTemplate = flatPrefab
        }
        if let arrivalPrefab = try? await Entity(named: "Prefabs/ArrivalEffect", in: realityKitContentBundle),
           hasRenderableModel(in: arrivalPrefab) {
            rcpArrivalTemplate = arrivalPrefab
        }

        if proceduralArrowMesh == nil {
            proceduralArrowMesh = try? Self.buildProceduralArrowMesh()
        }
    }

    func makeArrowEntity(for kind: PathVisualKind) -> Entity {
        if kind == .flatCorridor, let template = rcpFlatArrowTemplate {
            return template.clone(recursive: true)
        }

        let root = Entity()
        root.name = "PlaceholderArrow_\(kind)"

        let mesh = proceduralArrowMesh ?? (try? Self.buildProceduralArrowMesh()) ?? MeshResource.generateBox(size: [0.22, 0.015, 0.34])
        let baseColor: UIColor
        switch kind {
        case .flatCorridor:
            baseColor = UIColor(red: 0.08, green: 0.85, blue: 0.92, alpha: 0.78)
        case .stairsUp, .stairsDown:
            baseColor = UIColor(red: 1.00, green: 0.68, blue: 0.14, alpha: 0.82)
        case .localDetour:
            baseColor = UIColor(red: 1.00, green: 0.52, blue: 0.20, alpha: 0.75)
        }

        var material = UnlitMaterial(color: baseColor)
        material.blending = .transparent(opacity: .init(floatLiteral: 0.72))

        let model = ModelEntity(mesh: mesh, materials: [material])
        model.name = "ArrowModel"
        root.addChild(model)
        return root
    }

    func updateArrowAnimation(
        entity: Entity,
        indexInPath: Int,
        totalCount: Int,
        elapsedTime: TimeInterval,
        kind: PathVisualKind
    ) {
        // Smooth forward-traveling pulse wave along the arrow chain.
        let phase = Float(elapsedTime * 3.2) - Float(indexInPath) * 0.55
        let wave = (sin(phase) + 1.0) * 0.5 // 0...1
        let scaleFactor: Float = 0.92 + 0.16 * wave
        entity.scale = SIMD3<Float>(repeating: scaleFactor)

        if kind == .stairsUp || kind == .stairsDown {
            // Subtle vertical float for stair-height suspended arrows.
            if let model = entity.findEntity(named: "ArrowModel") {
                model.position.y = 0.03 * sin(phase)
            }
        }
    }

    func makeDestinationMarkerEntity(targetName: String, floorLabel: String) -> Entity {
        let root = Entity()
        root.name = "DestinationMarker_\(targetName)"

        // Glowing green floor ring
        let ringMesh = MeshResource.generateCylinder(height: 0.02, radius: 0.38)
        var ringMat = UnlitMaterial(color: UIColor(red: 0.18, green: 0.92, blue: 0.45, alpha: 0.80))
        ringMat.blending = .transparent(opacity: .init(floatLiteral: 0.68))
        let ring = ModelEntity(mesh: ringMesh, materials: [ringMat])
        ring.position = SIMD3(0, 0.03, 0)
        root.addChild(ring)

        // Vertical translucent beacon beam
        let beamMesh = MeshResource.generateCylinder(height: 1.35, radius: 0.04)
        var beamMat = UnlitMaterial(color: UIColor(red: 0.25, green: 0.96, blue: 0.55, alpha: 0.55))
        beamMat.blending = .transparent(opacity: .init(floatLiteral: 0.40))
        let beam = ModelEntity(mesh: beamMesh, materials: [beamMat])
        beam.position = SIMD3(0, 0.72, 0)
        root.addChild(beam)

        // Top glowing sphere cap
        let capMesh = MeshResource.generateSphere(radius: 0.12)
        let capMat = SimpleMaterial(color: UIColor(red: 0.16, green: 0.95, blue: 0.48, alpha: 1.0), isMetallic: false)
        let cap = ModelEntity(mesh: capMesh, materials: [capMat])
        cap.position = SIMD3(0, 1.48, 0)
        root.addChild(cap)

        return root
    }

    func playArrivalEffect(at positionInMap: SIMD3<Float>, in parent: Entity, targetName: String) {
        clearArrivalEffect()

        if let template = rcpArrivalTemplate {
            let instance = template.clone(recursive: true)
            instance.position = positionInMap
            parent.addChild(instance)
            activeArrivalEntity = instance
            for animation in instance.availableAnimations {
                instance.playAnimation(animation)
            }
            if let scene = parent.scene {
                NotificationCenter.default.post(
                    name: Notification.Name("RealityKit.NotificationTrigger"),
                    object: nil,
                    userInfo: [
                        "RealityKit.NotificationTrigger.Scene": scene,
                        "RealityKit.NotificationTrigger.Identifier": "OnNavigationArrived"
                    ]
                )
            }
            return
        }

        // Built-in placeholder arrival celebration: expanding translucent emerald ring.
        let container = Entity()
        container.name = "PlaceholderArrivalEffect"
        container.position = positionInMap + SIMD3(0, 0.06, 0)

        let discMesh = MeshResource.generateCylinder(height: 0.03, radius: 0.42)
        var mat = UnlitMaterial(color: UIColor(red: 0.15, green: 0.98, blue: 0.52, alpha: 0.85))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.72))
        let ring = ModelEntity(mesh: discMesh, materials: [mat])
        container.addChild(ring)

        parent.addChild(container)
        activeArrivalEntity = container

        arrivalAnimationTask = Task { @MainActor [weak ring] in
            let start = Date()
            while !Task.isCancelled, let ring {
                let t = Float(Date().timeIntervalSince(start))
                let pulse = 1.0 + 0.55 * abs(sin(t * 2.6))
                ring.scale = SIMD3(pulse, 1.0, pulse)
                try? await Task.sleep(for: .milliseconds(33))
            }
        }
    }

    func clearArrivalEffect() {
        arrivalAnimationTask?.cancel()
        arrivalAnimationTask = nil
        activeArrivalEntity?.removeFromParent()
        activeArrivalEntity = nil
    }

    private func hasRenderableModel(in entity: Entity) -> Bool {
        if entity.components.has(ModelComponent.self) {
            return true
        }
        return entity.children.contains { hasRenderableModel(in: $0) }
    }

    /// Flat chevron arrow pointing toward `-Z`, `+Y` up, bottom-center pivot `(0, 0, 0)`.
    private static func buildProceduralArrowMesh() throws -> MeshResource {
        let y: Float = 0.012
        let positions: [SIMD3<Float>] = [
            SIMD3(0.00, y, -0.22), // 0: tip (-Z forward)
            SIMD3(-0.18, y, 0.04), // 1: left wing tip
            SIMD3(-0.07, y, 0.04), // 2: left inner corner
            SIMD3(-0.07, y, 0.18), // 3: left tail
            SIMD3(0.07, y, 0.18),  // 4: right tail
            SIMD3(0.07, y, 0.04),  // 5: right inner corner
            SIMD3(0.18, y, 0.04)   // 6: right wing tip
        ]

        // Counter-clockwise from +Y so normals face straight upward.
        let indices: [UInt32] = [
            0, 1, 6, // arrow head triangle
            2, 3, 4, // shaft triangle 1
            2, 4, 5  // shaft triangle 2
        ]

        var descriptor = MeshDescriptor(name: "ProceduralChevronArrow")
        descriptor.positions = MeshBuffers.Positions(positions)
        descriptor.normals = MeshBuffers.Normals(Array(repeating: SIMD3<Float>(0, 1, 0), count: positions.count))
        descriptor.primitives = .triangles(indices)
        return try MeshResource.generate(from: [descriptor])
    }
}
