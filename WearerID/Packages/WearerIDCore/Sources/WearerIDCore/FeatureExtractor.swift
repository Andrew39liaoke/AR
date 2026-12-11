import Foundation
import simd

// MARK: - 配置

/// 有效帧条件与采集目标（设计文档 3.1、3.2 节）。所有阈值都可在设置页调整。
public struct CaptureConfiguration: Codable, Sendable, Equatable {
    // 身高
    /// 头部移动速度上限（米/秒）。
    public var heightMaxHeadSpeed: Float = 0.05
    /// 俯仰角上限（度）。
    public var heightMaxPitchDegrees: Float = 15
    /// 地面平面与 ImmersiveSpace 原点相差超过该值（米）时，以平面为准并记警告。
    public var floorPlaneTolerance: Float = 0.03

    // 手部
    /// 手腕移动速度上限（米/秒）。
    public var handMaxWristSpeed: Float = 0.15
    /// 手腕在头部前方的距离范围（米，沿水平朝向）。
    public var wristForwardRange: ClosedRange<Float> = 0.2...0.7
    /// 手腕在头部下方的距离范围（米）。
    public var wristBelowHeadRange: ClosedRange<Float> = 0...0.6
    /// 前臂方向（手腕 → 前臂）与"手腕 → 头部"水平方向夹角的余弦下限。
    /// 大于 0 表示前臂大致指向佩戴者身体，用来排除旁边护工伸过来的手。
    public var forearmTowardBodyMinCosine: Float = 0.0
    /// 单根手指相邻两段的最大夹角上限（度）。nil = 只记录、不剔除（默认，见设计文档 3.2 节）。
    /// 设置后，超限的手指在这一帧的骨段被丢掉，其余手指照常使用。
    public var maxFingerBendDegrees: Float? = nil

    // 结束条件
    /// 每只手的目标有效帧数。
    public var targetFramesPerHand: Int = 120
    /// 手部采集超时（秒）。
    public var handCaptureTimeout: TimeInterval = 10

    public init() {}
}

// MARK: - 有效帧筛选

/// 一帧手部数据没通过筛选的原因，用于调试骨架上的黄色标记和统计。
public enum HandFrameRejection: String, Codable, Sendable, CaseIterable {
    case untracked
    case noPreviousFrame
    case moving
    case noHeadPose
    case outOfReach
    case forearmNotTowardBody
}

public enum HandFrameFilter {
    /// 逐帧判断。`previous` 是同一只手的上一帧（不论是否有效），用来算手腕速度。
    public static func evaluate(
        _ frame: HandFrame,
        previous: HandFrame?,
        head: HeadFrame?,
        configuration: CaptureConfiguration
    ) -> HandFrameRejection? {
        guard frame.allTracked else { return .untracked }

        guard let previous, frame.timestamp > previous.timestamp else { return .noPreviousFrame }
        let dt = Float(frame.timestamp - previous.timestamp)
        let speed = simd_distance(frame[.wrist], previous[.wrist]) / dt
        guard speed < configuration.handMaxWristSpeed else { return .moving }

        guard let head, let forward = head.horizontalForward else { return .noHeadPose }
        let wrist = frame[.wrist]
        let offset = wrist - head.position
        let ahead = simd_dot(SIMD3(offset.x, 0, offset.z), forward)
        let below = head.position.y - wrist.y
        guard configuration.wristForwardRange.contains(ahead),
              configuration.wristBelowHeadRange.contains(below) else { return .outOfReach }

        let forearm = frame[.forearmArm] - frame[.forearmWrist]
        let toHead = head.position - wrist
        let forearmH = SIMD3<Float>(forearm.x, 0, forearm.z)
        let toHeadH = SIMD3<Float>(toHead.x, 0, toHead.z)
        if simd_length(forearmH) > 1e-4, simd_length(toHeadH) > 1e-4 {
            let cosine = simd_dot(simd_normalize(forearmH), simd_normalize(toHeadH))
            guard cosine > configuration.forearmTowardBodyMinCosine else { return .forearmNotTowardBody }
        }
        return nil
    }

    /// 一根手指相邻两段之间夹角的最大值（度）。
    /// 从骨链第 2 个关节（四指的指根、拇指的 `thumbIntermediateBase`）开始算：
    /// 手腕 → 掌骨起点那一段本来就不和手指共线，算进去会把伸直的手也判成弯曲。
    public static func maxBendDegrees(of finger: Finger, in frame: HandFrame) -> Float {
        let chain = finger.chain
        var maxAngle: Float = 0
        for i in 2..<(chain.count - 1) {
            let a = frame[chain[i]] - frame[chain[i - 1]]
            let b = frame[chain[i + 1]] - frame[chain[i]]
            let la = simd_length(a), lb = simd_length(b)
            guard la > 1e-6, lb > 1e-6 else { continue }
            let cosine = max(-1, min(1, simd_dot(a, b) / (la * lb)))
            maxAngle = max(maxAngle, acos(cosine) * 180 / .pi)
        }
        return maxAngle
    }
}

// MARK: - 采集进度

/// 手部采集何时结束（设计文档 3.2 节"结束条件"）。
public enum HandCaptureStatus: Equatable, Sendable {
    case inProgress
    /// 两只手都采满。
    case complete
    /// 超时，只采到部分；`hands` 是采到至少 1 个有效帧的手。
    case timedOut(hands: Set<Chirality>)
    /// 超时，两只手都没采到，需要提示重来。
    case failed
}

public enum HandCaptureProgress {
    public static func status(
        validFrames: [Chirality: Int],
        elapsed: TimeInterval,
        configuration: CaptureConfiguration
    ) -> HandCaptureStatus {
        let target = configuration.targetFramesPerHand
        if Chirality.allCases.allSatisfy({ (validFrames[$0] ?? 0) >= target }) {
            return .complete
        }
        guard elapsed >= configuration.handCaptureTimeout else { return .inProgress }
        let hands = Set(Chirality.allCases.filter { (validFrames[$0] ?? 0) > 0 })
        return hands.isEmpty ? .failed : .timedOut(hands: hands)
    }
}

// MARK: - 特征提取

public enum FeatureExtractor {
    /// 从一次采集的原始帧提取全部特征。
    public static func extract(
        from capture: CaptureResult,
        configuration: CaptureConfiguration = CaptureConfiguration()
    ) -> SampleFeatures {
        let height = measureHeight(
            headFrames: capture.heightHeadFrames,
            floorPlaneY: capture.floorPlaneY,
            configuration: configuration
        )
        let left = extractHand(.left, frames: capture.handFrames, heads: capture.handHeadFrames,
                               configuration: configuration)
        let right = extractHand(.right, frames: capture.handFrames, heads: capture.handHeadFrames,
                                configuration: configuration)
        return SampleFeatures(posture: capture.posture, height: height, left: left, right: right)
    }

    // MARK: 身高

    public static func measureHeight(
        headFrames: [HeadFrame],
        floorPlaneY: Float?,
        configuration: CaptureConfiguration
    ) -> HeightMeasurement? {
        var warnings: [String] = []
        var floorY: Float = 0
        if let floorPlaneY, abs(floorPlaneY) > configuration.floorPlaneTolerance {
            floorY = floorPlaneY
            warnings.append(String(format: "ImmersiveSpace 原点与地面平面相差 %.1f cm，已改用地面平面",
                                   abs(floorPlaneY) * 100))
        }

        let maxPitch = configuration.heightMaxPitchDegrees * .pi / 180
        let sorted = headFrames.sorted { $0.timestamp < $1.timestamp }
        var heights: [Double] = []
        for (i, frame) in sorted.enumerated() where i > 0 {
            let previous = sorted[i - 1]
            let dt = Float(frame.timestamp - previous.timestamp)
            guard dt > 0 else { continue }
            let speed = simd_distance(frame.position, previous.position) / dt
            guard speed < configuration.heightMaxHeadSpeed, abs(frame.pitch) <= maxPitch else { continue }
            heights.append(Double(frame.position.y - floorY))
        }
        guard !heights.isEmpty else { return nil }
        return HeightMeasurement(
            median: Stats.median(heights),
            iqr: Stats.iqr(heights),
            validFrames: heights.count,
            floorY: Double(floorY),
            warnings: warnings
        )
    }

    // MARK: 手部

    /// 一只手的有效帧及其被拒原因统计。
    public struct HandFrameSelection: Sendable {
        public var valid: [HandFrame]
        public var rejections: [HandFrameRejection: Int]
    }

    public static func selectValidFrames(
        _ chirality: Chirality,
        frames: [HandFrame],
        heads: [HeadFrame],
        configuration: CaptureConfiguration
    ) -> HandFrameSelection {
        let handFrames = frames.filter { $0.chirality == chirality }.sorted { $0.timestamp < $1.timestamp }
        let headLookup = HeadLookup(heads)
        var selection = HandFrameSelection(valid: [], rejections: [:])
        var previous: HandFrame?
        for frame in handFrames {
            if let reason = HandFrameFilter.evaluate(
                frame, previous: previous, head: headLookup.nearest(to: frame.timestamp),
                configuration: configuration
            ) {
                selection.rejections[reason, default: 0] += 1
            } else {
                selection.valid.append(frame)
            }
            previous = frame
        }
        return selection
    }

    public static func extractHand(
        _ chirality: Chirality,
        frames: [HandFrame],
        heads: [HeadFrame],
        configuration: CaptureConfiguration
    ) -> HandFeatures? {
        let valid = selectValidFrames(chirality, frames: frames, heads: heads, configuration: configuration).valid
        return features(fromValidFrames: valid, configuration: configuration)
    }

    /// 由已经通过筛选的帧计算特征。没有有效帧时返回 nil。
    public static func features(
        fromValidFrames frames: [HandFrame],
        configuration: CaptureConfiguration
    ) -> HandFeatures? {
        guard !frames.isEmpty else { return nil }

        var sizeValues: [SizeMeasure: [Double]] = [:]
        var boneValues: [String: [Double]] = [:]
        var shapeValues: [String: [Double]] = [:]
        var bendValues: [Finger: [Double]] = [:]
        var forearmValues: [Double] = []

        for frame in frames {
            func length(_ a: HandJoint, _ b: HandJoint) -> Double {
                Double(simd_distance(frame[a], frame[b]))
            }
            let palmLength = length(.wrist, .middleFingerKnuckle)
            let middleChain = Finger.middle.chain
            let handLength = zip(middleChain, middleChain.dropFirst()).reduce(0) { $0 + length($1.0, $1.1) }
            sizeValues[.palmWidth, default: []].append(length(.indexFingerKnuckle, .littleFingerKnuckle))
            sizeValues[.palmLength, default: []].append(palmLength)
            sizeValues[.handLength, default: []].append(handLength)
            forearmValues.append(length(.forearmWrist, .forearmArm))

            var droppedFingers: Set<Finger> = []
            for finger in Finger.allCases {
                let bend = HandFrameFilter.maxBendDegrees(of: finger, in: frame)
                bendValues[finger, default: []].append(Double(bend))
                if let limit = configuration.maxFingerBendDegrees, bend > limit {
                    droppedFingers.insert(finger)
                }
            }

            for bone in BoneSegment.all where !droppedFingers.contains(bone.finger) {
                let boneLength = length(bone.from, bone.to)
                boneValues[bone.name, default: []].append(boneLength)
                if palmLength > 1e-6 {
                    shapeValues[bone.name, default: []].append(boneLength / palmLength)
                }
            }
        }

        return HandFeatures(
            validFrames: frames.count,
            size: Dictionary(uniqueKeysWithValues: sizeValues.compactMap { key, values in
                FeatureStat(values: values).map { (key.rawValue, $0) }
            }),
            bones: boneValues.compactMapValues { FeatureStat(values: $0) },
            shape: shapeValues.compactMapValues { FeatureStat(values: $0) },
            forearmSegment: FeatureStat(values: forearmValues),
            fingerBendDegrees: Dictionary(uniqueKeysWithValues: bendValues.compactMap { key, values in
                FeatureStat(values: values).map { (key.rawValue, $0) }
            })
        )
    }
}

/// 按时间戳找最近的头部位姿。
struct HeadLookup {
    private let frames: [HeadFrame]
    /// 时间差超过该值（秒）视为没有对应的头部位姿。
    private let maxGap: TimeInterval

    init(_ frames: [HeadFrame], maxGap: TimeInterval = 0.1) {
        self.frames = frames.sorted { $0.timestamp < $1.timestamp }
        self.maxGap = maxGap
    }

    func nearest(to timestamp: TimeInterval) -> HeadFrame? {
        guard !frames.isEmpty else { return nil }
        var low = 0, high = frames.count
        while low < high {
            let mid = (low + high) / 2
            if frames[mid].timestamp < timestamp { low = mid + 1 } else { high = mid }
        }
        let candidates = [low - 1, low].filter { $0 >= 0 && $0 < frames.count }.map { frames[$0] }
        guard let best = candidates.min(by: { abs($0.timestamp - timestamp) < abs($1.timestamp - timestamp) }),
              abs(best.timestamp - timestamp) <= maxGap else { return nil }
        return best
    }
}
