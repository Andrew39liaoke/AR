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
    /// Builds one `ModelEntity` per non-empty semantic layer (`floor`, `wall`, `door`, `window`, `furniture`, `stairs`, `ceiling`).
    static func buildSemanticLayers(
        from cleaned: CleanedBuildingGeometry,
        style: MapRenderStyle
    ) -> [MapVisualLayer: ModelEntity] {
        var result: [MapVisualLayer: ModelEntity] = [:]
        for layer in MapVisualLayer.allCases {
            guard let smooth = cleaned.layeredMeshes[layer], !smooth.isEmpty else { continue }
            guard let mesh = try? makeMeshResource(name: "Layer_\(layer.rawValue)", smooth: smooth) else { continue }
            let material = makeLayerMaterial(layer: layer, style: style)
            let entity = ModelEntity(mesh: mesh, materials: [material])
            entity.name = "SemanticLayer_\(layer.rawValue)"
            result[layer] = entity
        }
        return result
    }

    /// Lightweight live translucent coverage mesh rendered in real time while walking & scanning
    /// so missed wall corners or floor gaps are immediately visible.
    static func buildLiveScanChunkEntity(from chunk: CapturedMeshChunk) -> ModelEntity? {
        guard !chunk.vertices.isEmpty, chunk.triangleIndices.count >= 3 else { return nil }
        // Exclude ceiling faces from live scan preview so overhead triangles never clutter view.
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

        var descriptor = MeshDescriptor(name: "LiveScan_\(chunk.id.uuidString.prefix(6))")
        descriptor.positions = MeshBuffers.Positions(chunk.vertices)
        descriptor.primitives = .triangles(keptIndices)
        guard let mesh = try? MeshResource.generate(from: [descriptor]) else { return nil }

        var mat = UnlitMaterial(color: UIColor(red: 0.28, green: 0.82, blue: 0.86, alpha: 0.24))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.22))
        mat.faceCulling = .none

        let entity = ModelEntity(mesh: mesh, materials: [mat])
        entity.name = "LiveChunk_\(chunk.id)"
        return entity
    }

    static func buildTrajectoryEntity(
        points: [WalkedTrajectoryPoint],
        isMiniature: Bool
    ) -> Entity {
        let root = Entity()
        root.name = "WalkedTrajectoryRoot"
        guard !points.isEmpty else { return root }

        let radius: Float = isMiniature ? 0.08 : 0.055
        let beadMesh = MeshResource.generateSphere(radius: radius)
        var mat = UnlitMaterial(color: UIColor(red: 0.16, green: 0.94, blue: 0.56, alpha: 0.88))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.82))

        for pt in points {
            let bead = ModelEntity(mesh: beadMesh, materials: [mat])
            bead.position = pt.positionInMap + SIMD3(0, 0.05, 0)
            root.addChild(bead)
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

    private static func makeMeshResource(name: String, smooth: SmoothMeshBuffers) throws -> MeshResource {
        var descriptor = MeshDescriptor(name: name)
        descriptor.positions = MeshBuffers.Positions(smooth.vertices)
        descriptor.normals = MeshBuffers.Normals(smooth.normals)
        descriptor.primitives = .triangles(smooth.triangleIndices)
        return try MeshResource.generate(from: [descriptor])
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
            let opacity: Float
            switch layer {
            // Kept faint so the real room stays clearly visible through the overlay while walking.
            case .floor:     opacity = 0.10
            case .wall:      opacity = 0.14
            case .door:      opacity = 0.30
            case .window:    opacity = 0.10
            case .furniture: opacity = 0.16
            case .stairs:    opacity = 0.35
            case .ceiling:   opacity = 0.08
            }
            mat.blending = .transparent(opacity: .init(floatLiteral: opacity))
        }
        return mat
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
