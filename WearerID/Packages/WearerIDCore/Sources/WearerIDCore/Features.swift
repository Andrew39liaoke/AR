import Foundation

/// 一个特征在本次采集中的统计：所有有效帧的中位数和帧间标准差。
public struct FeatureStat: Codable, Sendable, Equatable {
    public var median: Double
    public var std: Double
    public var count: Int

    public init(median: Double, std: Double, count: Int) {
        self.median = median
        self.std = std
        self.count = count
    }

    /// 由一组逐帧取值计算；空数组返回 nil。
    public init?(values: [Double]) {
        guard !values.isEmpty else { return nil }
        self.median = Stats.median(values)
        self.std = Stats.standardDeviation(values)
        self.count = values.count
    }
}

/// 一只手的特征（设计文档第 4 节）。
public struct HandFeatures: Codable, Sendable, Equatable {
    public var validFrames: Int
    /// 尺寸组，键为 `SizeMeasure.rawValue`，单位米。
    public var size: [String: FeatureStat]
    /// 24 段骨长，键为 `BoneSegment.name`，单位米。只记录，不直接参与匹配。
    /// 某根手指在所有有效帧里都被剔除时，这根手指的骨段缺失。
    public var bones: [String: FeatureStat]
    /// 形状组：骨长 ÷ 手掌长，键为 `BoneSegment.name`，无量纲。
    public var shape: [String: FeatureStat]
    /// 前臂两个关节之间的距离（米）。记录但第一版不参与匹配。
    public var forearmSegment: FeatureStat?
    /// 各手指在有效帧中的最大弯曲角（度）的中位数，键为 `Finger.rawValue`。只记录。
    public var fingerBendDegrees: [String: FeatureStat]

    public init(
        validFrames: Int,
        size: [String: FeatureStat],
        bones: [String: FeatureStat],
        shape: [String: FeatureStat],
        forearmSegment: FeatureStat?,
        fingerBendDegrees: [String: FeatureStat]
    ) {
        self.validFrames = validFrames
        self.size = size
        self.bones = bones
        self.shape = shape
        self.forearmSegment = forearmSegment
        self.fingerBendDegrees = fingerBendDegrees
    }
}

/// 一次身高测量（设备离地高度，设计文档 3.1 节）。
public struct HeightMeasurement: Codable, Sendable, Equatable {
    /// 有效帧离地高度的中位数（米）。
    public var median: Double
    /// 四分位距（米），衡量这次测得稳不稳。
    public var iqr: Double
    public var validFrames: Int
    /// 实际采用的地面高度（米）。
    public var floorY: Double
    public var warnings: [String]

    public init(median: Double, iqr: Double, validFrames: Int, floorY: Double, warnings: [String]) {
        self.median = median
        self.iqr = iqr
        self.validFrames = validFrames
        self.floorY = floorY
        self.warnings = warnings
    }
}

/// 一次采集提取出的全部特征，对应 `sample.featuresJSON`。
public struct SampleFeatures: Codable, Sendable, Equatable {
    public static let currentExtractorVersion = 1

    public var extractorVersion: Int
    public var posture: Posture
    public var height: HeightMeasurement?
    public var left: HandFeatures?
    public var right: HandFeatures?

    public init(posture: Posture, height: HeightMeasurement?, left: HandFeatures?, right: HandFeatures?) {
        self.extractorVersion = Self.currentExtractorVersion
        self.posture = posture
        self.height = height
        self.left = left
        self.right = right
    }

    public func hand(_ chirality: Chirality) -> HandFeatures? {
        chirality == .left ? left : right
    }
}

// MARK: - 匹配用的扁平特征

/// 参与匹配的特征组。骨段原始长度不参与匹配，所以没有对应的组。
public enum FeatureGroup: String, Codable, Sendable, CaseIterable, Comparable {
    case size
    case shape
    case height

    public static func < (lhs: FeatureGroup, rhs: FeatureGroup) -> Bool {
        allCases.firstIndex(of: lhs)! < allCases.firstIndex(of: rhs)!
    }
}

/// 一个参与匹配的特征。名字里带上左右手或姿势，保证左手只和左手比、站姿只和站姿比。
/// 例：`size / left.palmWidth`、`shape / right.index.2`、`height / standing`。
public struct FeatureKey: Hashable, Codable, Sendable, Comparable, CustomStringConvertible {
    public var group: FeatureGroup
    public var name: String

    public init(group: FeatureGroup, name: String) {
        self.group = group
        self.name = name
    }

    public static func size(_ chirality: Chirality, _ measure: SizeMeasure) -> FeatureKey {
        FeatureKey(group: .size, name: "\(chirality.rawValue).\(measure.rawValue)")
    }

    public static func shape(_ chirality: Chirality, _ bone: BoneSegment) -> FeatureKey {
        FeatureKey(group: .shape, name: "\(chirality.rawValue).\(bone.name)")
    }

    public static func height(_ posture: Posture) -> FeatureKey {
        FeatureKey(group: .height, name: posture.rawValue)
    }

    public static func < (lhs: FeatureKey, rhs: FeatureKey) -> Bool {
        (lhs.group, lhs.name) < (rhs.group, rhs.name)
    }

    public var description: String { "\(group.rawValue)/\(name)" }
}

extension SampleFeatures {
    /// 参与匹配的全部特征值（各特征的中位数）。
    public var matchValues: [FeatureKey: Double] {
        var values: [FeatureKey: Double] = [:]
        if let height {
            values[.height(posture)] = height.median
        }
        for chirality in Chirality.allCases {
            guard let hand = hand(chirality) else { continue }
            for measure in SizeMeasure.allCases {
                if let stat = hand.size[measure.rawValue] {
                    values[.size(chirality, measure)] = stat.median
                }
            }
            for bone in BoneSegment.all {
                if let stat = hand.shape[bone.name] {
                    values[.shape(chirality, bone)] = stat.median
                }
            }
        }
        return values
    }
}
