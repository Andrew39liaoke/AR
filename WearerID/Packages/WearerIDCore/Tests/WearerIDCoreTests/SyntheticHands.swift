import Foundation
import simd
@testable import WearerIDCore

/// 可复现的随机数（SplitMix64）+ 正态分布。
struct SeededRandom: RandomNumberGenerator {
    private var state: UInt64

    init(seed: UInt64) { state = seed }

    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }

    mutating func gaussian(_ mean: Float = 0, _ std: Float = 1) -> Float {
        let u1 = Float.random(in: Float.ulpOfOne..<1, using: &self)
        let u2 = Float.random(in: 0..<1, using: &self)
        return mean + std * (-2 * log(u1)).squareRoot() * cos(2 * .pi * u2)
    }

    mutating func uuid() -> UUID {
        let a = next(), b = next()
        let bytes = (0..<8).map { UInt8(truncatingIfNeeded: a >> ($0 * 8)) }
            + (0..<8).map { UInt8(truncatingIfNeeded: b >> ($0 * 8)) }
        return UUID(uuid: (bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
                           bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]))
    }
}

/// 合成的"人"：骨长、身高都是这个人固定的真值。
struct SyntheticPerson {
    let id: UUID
    /// 每段骨头的真实长度（米），键为 `BoneSegment.name`。左右手相同。
    let boneLengths: [String: Float]
    let standingEyeHeight: Float
    let seatedEyeHeight: Float

    /// 典型成年人的骨段长度（米），顺序与 `Finger.chain` 一致。
    static let baseLengths: [Finger: [Float]] = [
        .thumb: [0.035, 0.040, 0.032, 0.025],
        .index: [0.020, 0.065, 0.040, 0.023, 0.020],
        .middle: [0.020, 0.063, 0.045, 0.027, 0.021],
        .ring: [0.020, 0.058, 0.042, 0.026, 0.021],
        .little: [0.020, 0.054, 0.033, 0.019, 0.019]
    ]

    /// - Parameters:
    ///   - scale: 手的整体大小。
    ///   - shapeJitter: 每段骨头相对整体缩放的个人差异（比例的标准差）。
    init(scale: Float, eyeHeight: Float, shapeJitter: Float = 0.04, rng: inout SeededRandom) {
        id = rng.uuid()
        var lengths: [String: Float] = [:]
        for bone in BoneSegment.all {
            let base = Self.baseLengths[bone.finger]![bone.index]
            lengths[bone.name] = base * scale * (1 + rng.gaussian(0, shapeJitter))
        }
        boneLengths = lengths
        standingEyeHeight = eyeHeight
        seatedEyeHeight = eyeHeight - 0.42
    }

    /// 没有个人差异的"标准手"，用于检查特征提取是否准确。
    init(exactScale scale: Float, eyeHeight: Float) {
        id = UUID()
        var lengths: [String: Float] = [:]
        for bone in BoneSegment.all {
            lengths[bone.name] = Self.baseLengths[bone.finger]![bone.index] * scale
        }
        boneLengths = lengths
        standingEyeHeight = eyeHeight
        seatedEyeHeight = eyeHeight - 0.42
    }
}

/// 生成手部关节位置。坐标系：头在 (0, eyeHeight, 0)，朝 -Z 看；
/// 手背朝向自己、手指朝上，举在胸前。
enum HandPoseBuilder {
    /// 各手指在手掌平面内的方向（相对"朝上"偏向拇指一侧的角度，度）。
    static let fingerSpread: [Finger: Float] = [
        .thumb: 55, .index: 12, .middle: 0, .ring: -10, .little: -20
    ]

    /// - Parameters:
    ///   - bendDegrees: 各手指在指根及以后每个关节处向掌心弯曲的角度。
    ///   - wrist: 手腕位置。
    static func positions(
        chirality: Chirality,
        boneLengths: [String: Float],
        wrist: SIMD3<Float>,
        bendDegrees: [Finger: Float] = [:]
    ) -> [SIMD3<Float>] {
        var positions = [SIMD3<Float>](repeating: .zero, count: HandJoint.count)
        positions[HandJoint.wrist.rawValue] = wrist
        // 右手手背朝向自己时，拇指在左边（-X）；左手镜像。
        let thumbSide: Float = chirality == .right ? -1 : 1
        let palmNormalTowardPalm = SIMD3<Float>(0, 0, -1) // 掌心朝前（远离佩戴者）

        for finger in Finger.allCases {
            let angle = fingerSpread[finger]! * .pi / 180
            var direction = simd_normalize(SIMD3<Float>(thumbSide * sin(angle), cos(angle), 0))
            let bendAxis = simd_normalize(simd_cross(direction, palmNormalTowardPalm))
            let bend = (bendDegrees[finger] ?? 0) * .pi / 180
            let chain = finger.chain
            var current = wrist
            for i in 0..<(chain.count - 1) {
                // 从骨链第 2 个关节开始弯（与 HandFrameFilter.maxBendDegrees 的口径一致）
                if i >= 2, bend != 0 {
                    direction = simd_act(simd_quatf(angle: bend, axis: bendAxis), direction)
                }
                let length = boneLengths["\(finger.rawValue).\(i)"]!
                current += direction * length
                positions[chain[i + 1].rawValue] = current
            }
        }
        // 前臂：从手腕往下、往佩戴者身体方向（+Z）延伸。
        positions[HandJoint.forearmWrist.rawValue] = wrist + SIMD3(0, -0.01, 0.005)
        positions[HandJoint.forearmArm.rawValue] = wrist + SIMD3(0, -0.12, 0.10)
        return positions
    }

    static func frame(
        _ chirality: Chirality,
        at timestamp: TimeInterval,
        boneLengths: [String: Float],
        eyeHeight: Float,
        bendDegrees: [Finger: Float] = [:],
        wristOffset: SIMD3<Float> = .zero
    ) -> HandFrame {
        let side: Float = chirality == .right ? 0.12 : -0.12
        let wrist = SIMD3<Float>(side, eyeHeight - 0.30, -0.40) + wristOffset
        return HandFrame(
            timestamp: timestamp,
            chirality: chirality,
            positions: positions(chirality: chirality, boneLengths: boneLengths, wrist: wrist,
                                 bendDegrees: bendDegrees),
            isTracked: Array(repeating: true, count: HandJoint.count)
        )
    }
}

/// 模拟一次完整采集（摘下再戴上的一次 session）。
enum SyntheticCapture {
    struct Noise {
        /// 每次重新佩戴时，ARKit 对整只手大小估计的相对偏差。
        var sessionScale: Float = 0.01
        /// 每次重新佩戴时，每段骨长的独立偏差（米）。
        var sessionBone: Float = 0.0015
        /// 每次重新佩戴时身高的偏差（米）。
        var sessionHeight: Float = 0.01
        /// 逐帧关节抖动（米）。
        var frameJitter: Float = 0.0003

        static let none = Noise(sessionScale: 0, sessionBone: 0, sessionHeight: 0, frameJitter: 0)
    }

    static let frameRate: Double = 90

    static func make(
        person: SyntheticPerson,
        posture: Posture = .standing,
        noise: Noise = Noise(),
        handFramesPerHand: Int = 121,
        rng: inout SeededRandom
    ) -> CaptureResult {
        let sessionScale = 1 + rng.gaussian(0, noise.sessionScale)
        var bones: [String: Float] = [:]
        // 按固定顺序遍历：字典的遍历顺序每次运行都不同，会让同一个种子生成不同的数据。
        for bone in BoneSegment.all {
            bones[bone.name] = person.boneLengths[bone.name]! * sessionScale + rng.gaussian(0, noise.sessionBone)
        }
        let trueEye = posture == .standing ? person.standingEyeHeight : person.seatedEyeHeight
        let eye = trueEye + rng.gaussian(0, noise.sessionHeight)
        let forward = SIMD3<Float>(0, 0, -1)

        let heightFrames = (0..<Int(2 * frameRate)).map { i in
            HeadFrame(timestamp: Double(i) / frameRate,
                      position: SIMD3(0, eye + rng.gaussian(0, noise.frameJitter), 0),
                      forward: forward)
        }

        let handStart = 3.0
        var handHeads: [HeadFrame] = []
        var hands: [HandFrame] = []
        for i in 0..<handFramesPerHand {
            let t = handStart + Double(i) / frameRate
            handHeads.append(HeadFrame(timestamp: t, position: SIMD3(0, eye, 0), forward: forward))
            for chirality in Chirality.allCases {
                var frame = HandPoseBuilder.frame(chirality, at: t, boneLengths: bones, eyeHeight: eye)
                if noise.frameJitter > 0 {
                    frame.positions = frame.positions.map {
                        $0 + SIMD3(rng.gaussian(0, noise.frameJitter), rng.gaussian(0, noise.frameJitter),
                                   rng.gaussian(0, noise.frameJitter))
                    }
                }
                hands.append(frame)
            }
        }

        return CaptureResult(
            capturedAt: Date(timeIntervalSince1970: 1_800_000_000),
            posture: posture,
            floorPlaneY: nil,
            heightHeadFrames: heightFrames,
            handHeadFrames: handHeads,
            handFrames: hands
        )
    }
}
