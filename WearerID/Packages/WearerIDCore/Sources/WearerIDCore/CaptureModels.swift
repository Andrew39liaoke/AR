import Foundation
import simd

/// 测身高时的姿势，由操作者选择。只和同一姿势的模板比较身高。
public enum Posture: String, Codable, Sendable, CaseIterable {
    case standing
    case seated
}

/// 一帧手部数据：27 个关节的世界坐标（米，ImmersiveSpace 坐标系，y 轴向上）。
public struct HandFrame: Codable, Sendable, Equatable {
    public var timestamp: TimeInterval
    public var chirality: Chirality
    /// 按 `HandJoint.rawValue` 排列，长度固定为 27。
    public var positions: [SIMD3<Float>]
    /// 按 `HandJoint.rawValue` 排列，长度固定为 27。
    public var isTracked: [Bool]

    public init(timestamp: TimeInterval, chirality: Chirality, positions: [SIMD3<Float>], isTracked: [Bool]) {
        precondition(positions.count == HandJoint.count && isTracked.count == HandJoint.count,
                     "HandFrame 需要 27 个关节")
        self.timestamp = timestamp
        self.chirality = chirality
        self.positions = positions
        self.isTracked = isTracked
    }

    public subscript(joint: HandJoint) -> SIMD3<Float> { positions[joint.rawValue] }

    public var allTracked: Bool { !isTracked.contains(false) }
}

/// 一帧头部（设备）位姿。
public struct HeadFrame: Codable, Sendable, Equatable {
    public var timestamp: TimeInterval
    /// 设备位置（米，ImmersiveSpace 坐标系，原点在脚下地面）。
    public var position: SIMD3<Float>
    /// 设备朝前的单位向量（设备坐标系的 -Z 轴在世界中的方向）。
    public var forward: SIMD3<Float>

    public init(timestamp: TimeInterval, position: SIMD3<Float>, forward: SIMD3<Float>) {
        self.timestamp = timestamp
        self.position = position
        self.forward = simd_normalize(forward)
    }

    /// 俯仰角（弧度），抬头为正。
    public var pitch: Float { asin(max(-1, min(1, forward.y))) }

    /// 水平面内的朝前方向；正对上下看时返回 nil。
    public var horizontalForward: SIMD3<Float>? {
        let h = SIMD3<Float>(forward.x, 0, forward.z)
        let len = simd_length(h)
        return len > 1e-4 ? h / len : nil
    }
}

/// 一次采集的全部原始数据，对应 `raw/<sampleID>.json`。
/// 改了特征提取方法后，可以用它离线重算特征，不用重新采集。
public struct CaptureResult: Codable, Sendable, Equatable {
    public static let currentFormatVersion = 1

    public var formatVersion: Int
    public var capturedAt: Date
    public var posture: Posture
    /// 平面检测中分类为地面（floor）的平面高度；没检测到为 nil。
    public var floorPlaneY: Float?
    /// 第 1 步"站直 2 秒"期间的头部位姿。
    public var heightHeadFrames: [HeadFrame]
    /// 第 2 步"双手举到胸前"期间的头部位姿。
    public var handHeadFrames: [HeadFrame]
    /// 第 2 步期间的手部帧（左右手混在一起，按时间排序）。
    public var handFrames: [HandFrame]

    public init(
        capturedAt: Date,
        posture: Posture,
        floorPlaneY: Float?,
        heightHeadFrames: [HeadFrame],
        handHeadFrames: [HeadFrame],
        handFrames: [HandFrame]
    ) {
        self.formatVersion = Self.currentFormatVersion
        self.capturedAt = capturedAt.truncatedToMilliseconds
        self.posture = posture
        self.floorPlaneY = floorPlaneY
        self.heightHeadFrames = heightHeadFrames
        self.handHeadFrames = handHeadFrames
        self.handFrames = handFrames
    }
}

extension CaptureResult {
    private static let dateStyle = Date.ISO8601FormatStyle(includingFractionalSeconds: true)

    /// 原始帧文件的编码器：日期用带毫秒的 ISO 8601，方便在 Mac 上用 Python 读。
    public static func makeEncoder() -> JSONEncoder {
        let encoder = JSONEncoder()
        encoder.dateEncodingStrategy = .custom { date, encoder in
            var container = encoder.singleValueContainer()
            try container.encode(date.formatted(dateStyle))
        }
        encoder.outputFormatting = [.sortedKeys]
        return encoder
    }

    public static func makeDecoder() -> JSONDecoder {
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .custom { decoder in
            let text = try decoder.singleValueContainer().decode(String.self)
            return try dateStyle.parse(text)
        }
        return decoder
    }
}

extension Date {
    /// 取到毫秒。数据库和原始帧文件里的时间都只保存到毫秒。
    /// 存取之间仍可能差一个浮点舍入误差，比较从数据库读回的时间时请留 1 ms 容差。
    public var truncatedToMilliseconds: Date {
        Date(timeIntervalSinceReferenceDate: (timeIntervalSinceReferenceDate * 1000).rounded() / 1000)
    }
}
