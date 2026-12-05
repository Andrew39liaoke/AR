import Foundation
import NursingHomeNavCore
import RealityKit
import simd
import UIKit

/// Builds real-world occlusion meshes (`OcclusionMaterial`) and developer debug overlays
/// (baked `NavigationMeshResource` polygons & walkable sample dots).
@MainActor
enum OcclusionMeshBuilder {
    static func makeOcclusionEntity(from buffers: RawMeshBuffers) throws -> ModelEntity? {
        guard !buffers.isEmpty else { return nil }
        let descriptor = makeMeshDescriptor(name: "BuildingOcclusionMesh", buffers: buffers)
        let resource = try MeshResource.generate(from: [descriptor])
        let entity = ModelEntity(mesh: resource, materials: [OcclusionMaterial()])
        entity.name = "BuildingOcclusionEntity"
        return entity
    }

    /// NavMesh preview: main floor island in green, floor islands cut off from it (pinched or unscanned
    /// doorways) in orange. Furniture-top islands are not drawn — they are never used for navigation.
    static func makeNavMeshPreviewEntity(region: NavMeshWalkableRegion) -> Entity? {
        let root = Entity()
        root.name = "NavMeshPreview"
        if let main = try? makeNavMeshDebugEntity(
            vertices: region.vertices,
            polygonIndices: region.polygonIndices(of: [.main])
        ) {
            root.addChild(main)
        }
        if let cutOff = try? makeNavMeshDebugEntity(
            vertices: region.vertices,
            polygonIndices: region.polygonIndices(of: [.disconnectedFloor]),
            color: UIColor(red: 1.0, green: 0.55, blue: 0.10, alpha: 0.45),
            opacity: 0.38
        ) {
            cutOff.name = "NavMeshDisconnectedFloor"
            root.addChild(cutOff)
        }
        return root.children.isEmpty ? nil : root
    }

    static func makeNavMeshDebugEntity(
        vertices: [SIMD3<Float>],
        polygonIndices: [[Int]],
        color: UIColor = UIColor(red: 0.15, green: 0.90, blue: 0.45, alpha: 0.35),
        opacity: Float = 0.28
    ) throws -> ModelEntity? {
        guard !vertices.isEmpty, !polygonIndices.isEmpty else { return nil }

        var positions: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        positions.reserveCapacity(vertices.count)
        for v in vertices {
            // Lift slightly above real floor to prevent Z-fighting in passthrough.
            positions.append(v + SIMD3(0, 0.025, 0))
        }

        for polygon in polygonIndices {
            guard polygon.count >= 3 else { continue }
            let rootIdx = polygon[0]
            guard positions.indices.contains(rootIdx) else { continue }
            for k in 1..<(polygon.count - 1) {
                let i1 = polygon[k]
                let i2 = polygon[k + 1]
                guard positions.indices.contains(i1), positions.indices.contains(i2) else { continue }
                indices.append(UInt32(rootIdx))
                indices.append(UInt32(i1))
                indices.append(UInt32(i2))
            }
        }

        guard indices.count >= 3 else { return nil }
        var descriptor = MeshDescriptor(name: "NavMeshDebugOverlay")
        descriptor.positions = MeshBuffers.Positions(positions)
        descriptor.normals = MeshBuffers.Normals(Array(repeating: SIMD3<Float>(0, 1, 0), count: positions.count))
        descriptor.primitives = .triangles(indices)

        let mesh = try MeshResource.generate(from: [descriptor])
        var material = UnlitMaterial(color: color)
        material.blending = .transparent(opacity: .init(floatLiteral: opacity))
        material.faceCulling = .none

        let entity = ModelEntity(mesh: mesh, materials: [material])
        entity.name = "NavMeshDebugEntity"
        return entity
    }

    static func makeWalkableSamplesDebugEntity(samples: [WalkableSample]) -> Entity {
        let root = Entity()
        root.name = "WalkableSamplesDebugRoot"
        guard !samples.isEmpty else { return root }

        let dotMesh = MeshResource.generateSphere(radius: 0.045)
        let dotMat = UnlitMaterial(color: UIColor(red: 0.25, green: 0.72, blue: 1.0, alpha: 0.85))
        let maxDots = min(samples.count, 160)
        let strideStep = max(1, samples.count / maxDots)

        for idx in stride(from: 0, to: samples.count, by: strideStep) {
            let dot = ModelEntity(mesh: dotMesh, materials: [dotMat])
            dot.position = samples[idx].position + SIMD3(0, 0.06, 0)
            root.addChild(dot)
        }
        return root
    }

    private static func makeMeshDescriptor(name: String, buffers: RawMeshBuffers) -> MeshDescriptor {
        var descriptor = MeshDescriptor(name: name)
        descriptor.positions = MeshBuffers.Positions(buffers.vertices)
        descriptor.primitives = .triangles(buffers.triangleIndices)
        return descriptor
    }
}
