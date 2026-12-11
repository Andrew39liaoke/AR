import RealityKit
import UIKit
import WearerIDCore

/// 调试骨架（设计文档第 9 节）：在每个关节位置画一个小圆点。
/// - 绿色：被追踪到，且这一帧通过了有效帧条件；
/// - 黄色：被追踪到，但这一帧没通过有效帧条件；
/// - 灰色：这个关节没被追踪到。
@MainActor
final class DebugSkeleton {
    let root = Entity()
    private var joints: [WearerIDCore.Chirality: [ModelEntity]] = [:]

    private static let validMaterial = UnlitMaterial(color: .systemGreen)
    private static let rejectedMaterial = UnlitMaterial(color: .systemYellow)
    private static let untrackedMaterial = UnlitMaterial(color: .systemGray)

    init() {
        root.name = "DebugSkeleton"
        let mesh = MeshResource.generateSphere(radius: 0.004)
        for chirality in Chirality.allCases {
            let hand = Entity()
            hand.name = "DebugSkeleton.\(chirality.rawValue)"
            hand.isEnabled = false
            root.addChild(hand)
            joints[chirality] = HandJoint.allCases.map { _ in
                let dot = ModelEntity(mesh: mesh, materials: [Self.untrackedMaterial])
                hand.addChild(dot)
                return dot
            }
        }
    }

    func update(_ frame: HandFrame, frameValid: Bool) {
        guard let dots = joints[frame.chirality] else { return }
        dots.first?.parent?.isEnabled = true
        for joint in HandJoint.allCases {
            let dot = dots[joint.rawValue]
            dot.position = frame[joint]
            let material: UnlitMaterial = !frame.isTracked[joint.rawValue]
                ? Self.untrackedMaterial
                : (frameValid ? Self.validMaterial : Self.rejectedMaterial)
            dot.model?.materials = [material]
        }
    }

    func hide(_ chirality: WearerIDCore.Chirality) {
        joints[chirality]?.first?.parent?.isEnabled = false
    }

    func hideAll() {
        Chirality.allCases.forEach(hide)
    }
}
