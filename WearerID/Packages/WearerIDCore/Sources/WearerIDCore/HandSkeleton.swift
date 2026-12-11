import Foundation

/// 左右手。左手只和左手比，右手只和右手比。
public enum Chirality: String, Codable, Sendable, CaseIterable {
    case left
    case right
}

/// 手部 27 个关节，名称与顺序和 ARKit `HandSkeleton.JointName` 对应（设计文档 3.2 节）。
/// `rawValue` 用作原始帧 JSON 里的下标顺序，不要改动已有顺序。
public enum HandJoint: Int, Codable, Sendable, CaseIterable {
    case wrist

    case thumbKnuckle
    case thumbIntermediateBase
    case thumbIntermediateTip
    case thumbTip

    case indexFingerMetacarpal
    case indexFingerKnuckle
    case indexFingerIntermediateBase
    case indexFingerIntermediateTip
    case indexFingerTip

    case middleFingerMetacarpal
    case middleFingerKnuckle
    case middleFingerIntermediateBase
    case middleFingerIntermediateTip
    case middleFingerTip

    case ringFingerMetacarpal
    case ringFingerKnuckle
    case ringFingerIntermediateBase
    case ringFingerIntermediateTip
    case ringFingerTip

    case littleFingerMetacarpal
    case littleFingerKnuckle
    case littleFingerIntermediateBase
    case littleFingerIntermediateTip
    case littleFingerTip

    case forearmWrist
    case forearmArm

    public static let count = 27
}

/// 五根手指。
public enum Finger: String, Codable, Sendable, CaseIterable {
    case thumb, index, middle, ring, little

    /// 从手腕开始沿骨链到指尖的关节序列（含手腕）。
    /// 拇指 5 个点 → 4 段；其余四指 6 个点 → 5 段；合计 24 段。
    public var chain: [HandJoint] {
        switch self {
        case .thumb:
            return [.wrist, .thumbKnuckle, .thumbIntermediateBase, .thumbIntermediateTip, .thumbTip]
        case .index:
            return [.wrist, .indexFingerMetacarpal, .indexFingerKnuckle,
                    .indexFingerIntermediateBase, .indexFingerIntermediateTip, .indexFingerTip]
        case .middle:
            return [.wrist, .middleFingerMetacarpal, .middleFingerKnuckle,
                    .middleFingerIntermediateBase, .middleFingerIntermediateTip, .middleFingerTip]
        case .ring:
            return [.wrist, .ringFingerMetacarpal, .ringFingerKnuckle,
                    .ringFingerIntermediateBase, .ringFingerIntermediateTip, .ringFingerTip]
        case .little:
            return [.wrist, .littleFingerMetacarpal, .littleFingerKnuckle,
                    .littleFingerIntermediateBase, .littleFingerIntermediateTip, .littleFingerTip]
        }
    }
}

/// 相邻两个关节之间的一段骨头。
public struct BoneSegment: Hashable, Sendable {
    public let finger: Finger
    /// 在该手指骨链里的序号，从 0 开始（0 = 从手腕出发的第一段）。
    public let index: Int
    public let from: HandJoint
    public let to: HandJoint

    /// 稳定的特征名，例如 `index.2`。
    public var name: String { "\(finger.rawValue).\(index)" }

    /// 全部 24 段，顺序固定：拇指 4 段，然后食指、中指、无名指、小指各 5 段。
    public static let all: [BoneSegment] = Finger.allCases.flatMap { finger in
        let chain = finger.chain
        return (0..<(chain.count - 1)).map { i in
            BoneSegment(finger: finger, index: i, from: chain[i], to: chain[i + 1])
        }
    }
}

/// "尺寸"组的 3 个特征（设计文档第 4 节）。
public enum SizeMeasure: String, Codable, Sendable, CaseIterable {
    /// 食指指根 ↔ 小指指根。
    case palmWidth
    /// 手腕 → 中指指根。
    case palmLength
    /// 沿中指骨链从手腕到指尖的累计长度。
    case handLength
}
