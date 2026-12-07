import Foundation
import NursingHomeNavCore
import RealityKit
import SwiftUI
import simd
import UIKit

enum MapRenderStyle {
    case miniatureModel
    case realScaleOverlay
}

/// Builds RoomPlan-quality smooth-shaded semantic layer entities, live scan coverage chunks,
/// trajectory ribbons, WorldAnchor pins, and Billboard 3D POI nameplates.
@MainActor
enum SemanticMapEntityBuilder {
    /// Generates one `MeshResource` per non-empty semantic layer off the main actor. The 1:1 overlay and
    /// the miniature share these resources and differ only in material, so each layer is generated once.
    static func buildSemanticLayerMeshes(
        from cleaned: CleanedBuildingGeometry
    ) async -> [MapVisualLayer: MeshResource] {
        var result: [MapVisualLayer: MeshResource] = [:]
        for layer in MapVisualLayer.allCases {
            guard let smooth = cleaned.layeredMeshes[layer], !smooth.isEmpty else { continue }
            guard let mesh = try? await makeMeshResource(
                name: "Layer_\(layer.rawValue)",
                positions: smooth.vertices,
                normals: smooth.normals,
                indices: smooth.triangleIndices
            ) else { continue }
            result[layer] = mesh
        }
        return result
    }

    /// One `ModelEntity` per semantic layer (`floor`, `wall`, `door`, `window`, `furniture`, `stairs`, `ceiling`).
    static func makeSemanticLayerEntities(
        meshes: [MapVisualLayer: MeshResource],
        style: MapRenderStyle
    ) -> [MapVisualLayer: ModelEntity] {
        var result: [MapVisualLayer: ModelEntity] = [:]
        for (layer, mesh) in meshes {
            let entity = ModelEntity(mesh: mesh, materials: [makeLayerMaterial(layer: layer, style: style)])
            entity.name = "SemanticLayer_\(layer.rawValue)"
            result[layer] = entity
        }
        return result
    }

    /// Cheap stand-in for a saved map while resume-scanning over it: same meshes as the 1:1 overlay,
    /// but unlit (no lighting cost on hundreds of thousands of translucent faces), same colours / opacity.
    static func makeResumeOverlayEntity(layer: MapVisualLayer, mesh: MeshResource) -> ModelEntity {
        let c = layer.rgbColor
        var mat = UnlitMaterial(color: UIColor(red: CGFloat(c.x), green: CGFloat(c.y), blue: CGFloat(c.z), alpha: 1.0))
        mat.blending = .transparent(opacity: .init(floatLiteral: realScaleOverlayOpacity(for: layer)))
        mat.faceCulling = .none
        let entity = ModelEntity(mesh: mesh, materials: [mat])
        entity.name = "ResumeOverlay_\(layer.rawValue)"
        return entity
    }

    /// Live coverage geometry of one scanned chunk with ceiling faces dropped (overhead triangles only
    /// clutter the view). Pure data work: safe to run off the main actor.
    nonisolated static func liveScanGeometry(
        from chunk: CapturedMeshChunk
    ) -> (positions: [SIMD3<Float>], indices: [UInt32])? {
        guard !chunk.vertices.isEmpty, chunk.triangleIndices.count >= 3 else { return nil }
        var keptIndices: [UInt32] = []
        keptIndices.reserveCapacity(chunk.triangleIndices.count)
        let faceCount = chunk.faceCount
        for f in 0..<faceCount {
            let cls = f < chunk.faceClassifications.count ? chunk.faceClassifications[f] : 0
            if cls == SemanticSurfaceClass.ceiling.rawValue { continue }
            keptIndices.append(chunk.triangleIndices[f * 3])
            keptIndices.append(chunk.triangleIndices[f * 3 + 1])
            keptIndices.append(chunk.triangleIndices[f * 3 + 2])
        }
        guard keptIndices.count >= 3 else { return nil }
        return (chunk.vertices, keptIndices)
    }

    /// Material shared by every live scan chunk.
    static let liveScanMaterial: UnlitMaterial = {
        var mat = UnlitMaterial(color: UIColor(red: 0.28, green: 0.82, blue: 0.86, alpha: 0.24))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.22))
        mat.faceCulling = .none
        return mat
    }()

    /// Builds a mesh off the main actor (`MeshResource.generate` is synchronous on the main actor).
    nonisolated static func makeMeshResource(
        name: String,
        positions: [SIMD3<Float>],
        normals: [SIMD3<Float>]? = nil,
        indices: [UInt32]
    ) async throws -> MeshResource {
        var descriptor = MeshDescriptor(name: name)
        descriptor.positions = MeshBuffers.Positions(positions)
        if let normals {
            descriptor.normals = MeshBuffers.Normals(normals)
        }
        descriptor.primitives = .triangles(indices)
        return try await MeshResource(from: [descriptor])
    }

    // MARK: - Trajectory beads

    /// Beads per merged mesh. One entity per bead meant ~1800 separately generated meshes and transparent
    /// draw calls for a resumed map; batching keeps the look and needs a few dozen draw calls.
    static let beadsPerBatch = 64

    static func trajectoryBeadMaterial(colorAlpha: CGFloat, opacity: Float) -> UnlitMaterial {
        var mat = UnlitMaterial(color: UIColor(red: 0.16, green: 0.94, blue: 0.56, alpha: colorAlpha))
        mat.blending = .transparent(opacity: .init(floatLiteral: opacity))
        return mat
    }

    /// One mesh holding a small sphere at every centre.
    static func buildBeadBatchEntity(centers: [SIMD3<Float>], radius: Float, material: UnlitMaterial) -> ModelEntity? {
        guard !centers.isEmpty else { return nil }
        let template = unitSphere
        var positions: [SIMD3<Float>] = []
        var normals: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        positions.reserveCapacity(centers.count * template.positions.count)
        normals.reserveCapacity(centers.count * template.positions.count)
        indices.reserveCapacity(centers.count * template.indices.count)
        for center in centers {
            let base = UInt32(positions.count)
            for p in template.positions {
                positions.append(center + p * radius)
                normals.append(p)
            }
            for i in template.indices {
                indices.append(base + i)
            }
        }
        var descriptor = MeshDescriptor(name: "TrajectoryBeads")
        descriptor.positions = MeshBuffers.Positions(positions)
        descriptor.normals = MeshBuffers.Normals(normals)
        descriptor.primitives = .triangles(indices)
        guard let mesh = try? MeshResource.generate(from: [descriptor]) else { return nil }
        return ModelEntity(mesh: mesh, materials: [material])
    }

    /// Unit UV sphere (12 segments × 8 rings, 168 triangles) used as the bead template.
    private static let unitSphere: (positions: [SIMD3<Float>], indices: [UInt32]) = {
        let segments = 12, rings = 8
        var positions: [SIMD3<Float>] = []
        for r in 0...rings {
            let phi = Float.pi * Float(r) / Float(rings)
            for s in 0...segments {
                let theta = 2 * Float.pi * Float(s) / Float(segments)
                positions.append(SIMD3(sin(phi) * cos(theta), cos(phi), sin(phi) * sin(theta)))
            }
        }
        var indices: [UInt32] = []
        let row = segments + 1
        for r in 0..<rings {
            for s in 0..<segments {
                let a = UInt32(r * row + s), b = UInt32((r + 1) * row + s)
                if r != 0 { indices += [a, a + 1, b] }
                if r != rings - 1 { indices += [a + 1, b + 1, b] }
            }
        }
        return (positions, indices)
    }()

    static func buildTrajectoryEntity(
        points: [WalkedTrajectoryPoint],
        isMiniature: Bool
    ) -> Entity {
        let root = Entity()
        root.name = "WalkedTrajectoryRoot"
        guard !points.isEmpty else { return root }

        let radius: Float = isMiniature ? 0.08 : 0.055
        let mat = trajectoryBeadMaterial(colorAlpha: 0.88, opacity: 0.82)
        let centers = points.map { $0.positionInMap + SIMD3(0, 0.05, 0) }
        for start in stride(from: 0, to: centers.count, by: beadsPerBatch * 4) {
            let batch = Array(centers[start..<min(start + beadsPerBatch * 4, centers.count)])
            if let entity = buildBeadBatchEntity(centers: batch, radius: radius, material: mat) {
                root.addChild(entity)
            }
        }
        return root
    }

    static func buildAnchorMarkersEntity(
        anchors: [AnchorNode],
        isMiniature: Bool
    ) -> Entity {
        let root = Entity()
        root.name = "WorldAnchorMarkersRoot"
        guard !anchors.isEmpty else { return root }

        let radius: Float = isMiniature ? 0.12 : 0.08
        let mesh = MeshResource.generateBox(size: SIMD3(repeating: radius * 1.4), cornerRadius: radius * 0.25)
        var mat = UnlitMaterial(color: UIColor(red: 0.24, green: 0.72, blue: 1.0, alpha: 0.90))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.85))

        for node in anchors {
            let marker = ModelEntity(mesh: mesh, materials: [mat])
            marker.position = node.positionInMap
            root.addChild(marker)
        }
        return root
    }

    /// Builds a crisp 3D POI pin with a Billboard SwiftUI nameplate readable from any angle.
    static func buildPOIPinEntity(
        poi: NamedPOI,
        isMiniature: Bool,
        isHighlighted: Bool
    ) -> Entity {
        let root = Entity()
        root.name = "POI_\(poi.id.uuidString)"

        let c = poi.category.rgbColor
        let uiColor = UIColor(red: CGFloat(c.x), green: CGFloat(c.y), blue: CGFloat(c.z), alpha: 1.0)
        let highlightScale: Float = isHighlighted ? 1.35 : 1.0

        let ringRadius: Float = (isMiniature ? 0.018 : 0.16) * highlightScale
        let stemHeight: Float = (isMiniature ? 0.075 : 0.95) * highlightScale
        let stemRadius: Float = (isMiniature ? 0.003 : 0.014) * highlightScale
        let headRadius: Float = (isMiniature ? 0.012 : 0.075) * highlightScale

        var ringMat = UnlitMaterial(color: uiColor)
        ringMat.blending = .transparent(opacity: .init(floatLiteral: isHighlighted ? 0.95 : 0.70))
        let ring = ModelEntity(
            mesh: MeshResource.generateCylinder(height: isMiniature ? 0.004 : 0.02, radius: ringRadius),
            materials: [ringMat]
        )
        ring.position = SIMD3(0, isMiniature ? 0.003 : 0.02, 0)
        root.addChild(ring)

        let stem = ModelEntity(
            mesh: MeshResource.generateCylinder(height: stemHeight, radius: stemRadius),
            materials: [SimpleMaterial(color: uiColor, isMetallic: false)]
        )
        stem.position = SIMD3(0, stemHeight * 0.5, 0)
        root.addChild(stem)

        let head = ModelEntity(
            mesh: MeshResource.generateSphere(radius: headRadius),
            materials: [UnlitMaterial(color: uiColor)]
        )
        head.position = SIMD3(0, stemHeight + headRadius * 0.6, 0)
        root.addChild(head)

        // Billboard SwiftUI nameplate pill
        let labelEntity = Entity()
        labelEntity.components.set(
            ViewAttachmentComponent(
                rootView: POINameplatePillView(
                    poi: poi,
                    isHighlighted: isHighlighted,
                    compact: isMiniature
                )
            )
        )
        labelEntity.components.set(BillboardComponent())
        labelEntity.position = SIMD3(0, stemHeight + headRadius + (isMiniature ? 0.042 : 0.24), 0)
        if isMiniature {
            labelEntity.scale = SIMD3<Float>(repeating: 0.42)
        }
        root.addChild(labelEntity)

        return root
    }

    static func buildPedestalDisk(radius: Float) -> ModelEntity {
        let mesh = MeshResource.generateCylinder(height: 0.008, radius: radius)
        var mat = PhysicallyBasedMaterial()
        mat.baseColor = .init(tint: UIColor(white: 0.16, alpha: 0.45))
        mat.roughness = .init(floatLiteral: 0.65)
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.35))
        let disk = ModelEntity(mesh: mesh, materials: [mat])
        disk.name = "MiniaturePedestal"
        return disk
    }

    private static func makeLayerMaterial(layer: MapVisualLayer, style: MapRenderStyle) -> any RealityKit.Material {
        let c = layer.rgbColor
        let baseTint = UIColor(red: CGFloat(c.x), green: CGFloat(c.y), blue: CGFloat(c.z), alpha: 1.0)

        var mat = PhysicallyBasedMaterial()
        mat.baseColor = .init(tint: baseTint)
        mat.metallic = .init(floatLiteral: 0.0)
        mat.roughness = .init(floatLiteral: layer.defaultExportRoughness)
        mat.faceCulling = .none

        switch style {
        case .miniatureModel:
            if layer == .window {
                mat.blending = .transparent(opacity: .init(floatLiteral: 0.34))
            } else if layer == .ceiling {
                mat.blending = .transparent(opacity: .init(floatLiteral: 0.38))
            }
        case .realScaleOverlay:
            mat.blending = .transparent(opacity: .init(floatLiteral: realScaleOverlayOpacity(for: layer)))
        }
        return mat
    }

    /// Kept faint so the real room stays clearly visible through the overlay while walking.
    private static func realScaleOverlayOpacity(for layer: MapVisualLayer) -> Float {
        switch layer {
        case .floor:     return 0.10
        case .wall:      return 0.14
        case .door:      return 0.30
        case .window:    return 0.10
        case .furniture: return 0.16
        case .stairs:    return 0.35
        case .ceiling:   return 0.08
        }
    }
}

private struct POINameplatePillView: View {
    let poi: NamedPOI
    let isHighlighted: Bool
    let compact: Bool

    var body: some View {
        let c = poi.category.rgbColor
        let accent = Color(red: Double(c.x), green: Double(c.y), blue: Double(c.z))

        HStack(spacing: compact ? 6 : 10) {
            Image(systemName: poi.category.systemImage)
                .font(compact ? .headline : .title2)
                .foregroundStyle(accent)
            VStack(alignment: .leading, spacing: 1) {
                Text(poi.name)
                    .font(compact ? .headline.bold() : .title2.bold())
                    .foregroundStyle(.white)
                    .lineLimit(1)
                if !compact {
                    Text(poi.category.displayTitle)
                        .font(.caption.bold())
                        .foregroundStyle(.white.opacity(0.75))
                }
            }
        }
        .padding(.horizontal, compact ? 12 : 18)
        .padding(.vertical, compact ? 7 : 10)
        .background(
            Capsule()
                .fill(isHighlighted ? accent.opacity(0.88) : Color.black.opacity(0.72))
                .overlay(
                    Capsule()
                        .strokeBorder(isHighlighted ? Color.white : accent.opacity(0.85), lineWidth: isHighlighted ? 3 : 1.5)
                )
        )
    }
}
