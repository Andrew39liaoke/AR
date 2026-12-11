import ARKit
import WearerIDCore

/// ARKit 数据 → Core 里的原始帧。P1 的采集会话直接用这里的转换。
/// 关节名称与 `HandJoint` 一一对应；ARKit 新增或改名关节时这里会编译失败，提醒同步 Core。
extension HandJoint {
    var arkitName: HandSkeleton.JointName {
        switch self {
        case .wrist: .wrist
        case .thumbKnuckle: .thumbKnuckle
        case .thumbIntermediateBase: .thumbIntermediateBase
        case .thumbIntermediateTip: .thumbIntermediateTip
        case .thumbTip: .thumbTip
        case .indexFingerMetacarpal: .indexFingerMetacarpal
        case .indexFingerKnuckle: .indexFingerKnuckle
        case .indexFingerIntermediateBase: .indexFingerIntermediateBase
        case .indexFingerIntermediateTip: .indexFingerIntermediateTip
        case .indexFingerTip: .indexFingerTip
        case .middleFingerMetacarpal: .middleFingerMetacarpal
        case .middleFingerKnuckle: .middleFingerKnuckle
        case .middleFingerIntermediateBase: .middleFingerIntermediateBase
        case .middleFingerIntermediateTip: .middleFingerIntermediateTip
        case .middleFingerTip: .middleFingerTip
        case .ringFingerMetacarpal: .ringFingerMetacarpal
        case .ringFingerKnuckle: .ringFingerKnuckle
        case .ringFingerIntermediateBase: .ringFingerIntermediateBase
        case .ringFingerIntermediateTip: .ringFingerIntermediateTip
        case .ringFingerTip: .ringFingerTip
        case .littleFingerMetacarpal: .littleFingerMetacarpal
        case .littleFingerKnuckle: .littleFingerKnuckle
        case .littleFingerIntermediateBase: .littleFingerIntermediateBase
        case .littleFingerIntermediateTip: .littleFingerIntermediateTip
        case .littleFingerTip: .littleFingerTip
        case .forearmWrist: .forearmWrist
        case .forearmArm: .forearmArm
        }
    }
}

extension HandFrame {
    /// 把一个 `HandAnchor` 转成世界坐标下的 27 个关节。没有骨架时返回 nil。
    init?(anchor: HandAnchor, timestamp: TimeInterval) {
        guard let skeleton = anchor.handSkeleton else { return nil }
        let originFromAnchor = anchor.originFromAnchorTransform
        var positions: [SIMD3<Float>] = []
        var tracked: [Bool] = []
        positions.reserveCapacity(HandJoint.count)
        tracked.reserveCapacity(HandJoint.count)
        for joint in HandJoint.allCases {
            let arJoint = skeleton.joint(joint.arkitName)
            let world = originFromAnchor * arJoint.anchorFromJointTransform
            positions.append(SIMD3(world.columns.3.x, world.columns.3.y, world.columns.3.z))
            tracked.append(anchor.isTracked && arJoint.isTracked)
        }
        self.init(
            timestamp: timestamp,
            chirality: anchor.chirality == .left ? .left : .right,
            positions: positions,
            isTracked: tracked
        )
    }
}

extension HeadFrame {
    /// 设备位姿：位置取平移，朝前方向取设备坐标系的 -Z 轴。
    init(deviceAnchor: DeviceAnchor, timestamp: TimeInterval) {
        let m = deviceAnchor.originFromAnchorTransform
        self.init(
            timestamp: timestamp,
            position: SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z),
            forward: -SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z)
        )
    }
}
