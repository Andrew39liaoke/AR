import Foundation

// MARK: - 配置

/// 匹配用的全部参数（设计文档第 5 节）。整体存进 `attempt.thresholdsJSON`，便于复盘。
public struct MatcherConfiguration: Codable, Sendable, Equatable {
    /// 各组权重。某组被证实没有区分力时把权重设为 0。
    public var weights: [FeatureGroup: Double] = [.size: 1, .shape: 1, .height: 1]
    /// 每组在 σ 还估计不出来时用的默认值。
    public var defaultSigma: [FeatureGroup: Double] = [.size: 0.003, .shape: 0.03, .height: 0.02]
    /// σ 下限，避免某个特征"恰好很稳"时权重被放得过大。
    public var sigmaFloor: [FeatureGroup: Double] = [.size: 0.001, .shape: 0.01, .height: 0.005]
    /// "同一个人的两次采集"至少有这么多对时，才用估计出的 σ。
    public var minSamePersonPairs: Int = 6
    /// 模板只用每个用户最近这么多个已确认样本。
    public var templateSampleLimit: Int = 10

    /// D1 ≤ 该值才可能直接识别。
    public var acceptThreshold: Double = 1.8
    /// D1 > 该值判为"没认出来"。
    public var newThreshold: Double = 3.0
    /// 直接识别还要求 D2 − D1 ≥ 该值（只有一个用户时不看）。
    public var margin: Double = 1.0
    /// "不确定"时显示的候选人数。
    public var candidateCount: Int = 3

    public init() {}

    public func weight(_ group: FeatureGroup) -> Double { weights[group] ?? 0 }
}

// MARK: - 已确认样本与模板

/// 一个已确认归属的样本。未经确认的样本不进模板。
public struct LabeledSample: Sendable, Equatable {
    public var personID: UUID
    public var capturedAt: Date
    public var features: SampleFeatures

    public init(personID: UUID, capturedAt: Date, features: SampleFeatures) {
        self.personID = personID
        self.capturedAt = capturedAt
        self.features = features
    }
}

/// 一个用户的模板：每个特征 = 该用户含有此特征的最近 N 个已确认样本的中位数。
/// 身高的键里带姿势，所以站姿、坐姿天然分开算。
public struct PersonTemplate: Sendable, Equatable {
    public var personID: UUID
    public var values: [FeatureKey: Double]
    public var sampleCount: Int

    public init(personID: UUID, values: [FeatureKey: Double], sampleCount: Int) {
        self.personID = personID
        self.values = values
        self.sampleCount = sampleCount
    }

    public static func build(personID: UUID, samples: [LabeledSample], limit: Int) -> PersonTemplate {
        let newestFirst = samples.sorted { $0.capturedAt > $1.capturedAt }
        var perKey: [FeatureKey: [Double]] = [:]
        for sample in newestFirst {
            for (key, value) in sample.features.matchValues where (perKey[key]?.count ?? 0) < limit {
                perKey[key, default: []].append(value)
            }
        }
        return PersonTemplate(
            personID: personID,
            values: perKey.mapValues(Stats.median),
            sampleCount: samples.count
        )
    }
}

// MARK: - σ（人内标准差）

/// 每个特征的归一化尺度。
public struct SigmaModel: Sendable, Equatable {
    /// 由数据估计出的 σ（未加下限）。没有的键用组默认值。
    public var estimated: [FeatureKey: Double]
    public var configuration: MatcherConfiguration

    public init(estimated: [FeatureKey: Double], configuration: MatcherConfiguration) {
        self.estimated = estimated
        self.configuration = configuration
    }

    public func sigma(for key: FeatureKey) -> Double {
        let raw = estimated[key] ?? configuration.defaultSigma[key.group] ?? 1
        return max(raw, configuration.sigmaFloor[key.group] ?? 0)
    }

    /// 合并人内标准差（pooled within-person std）：
    /// σ² = Σ_p Σ_i (x_pi − mean_p)² / Σ_p (n_p − 1)。
    /// 只有"同一个人的两次采集"对数 Σ n_p(n_p − 1)/2 达到下限时才给出估计值。
    public static func estimate(samples: [LabeledSample], configuration: MatcherConfiguration) -> SigmaModel {
        var byKeyPerson: [FeatureKey: [UUID: [Double]]] = [:]
        for sample in samples {
            for (key, value) in sample.features.matchValues {
                byKeyPerson[key, default: [:]][sample.personID, default: []].append(value)
            }
        }
        var estimated: [FeatureKey: Double] = [:]
        for (key, perPerson) in byKeyPerson {
            var sumSquares = 0.0
            var degreesOfFreedom = 0
            var pairs = 0
            for values in perPerson.values where values.count >= 2 {
                let mean = values.reduce(0, +) / Double(values.count)
                sumSquares += values.reduce(0) { $0 + ($1 - mean) * ($1 - mean) }
                degreesOfFreedom += values.count - 1
                pairs += values.count * (values.count - 1) / 2
            }
            if pairs >= configuration.minSamePersonPairs, degreesOfFreedom > 0 {
                estimated[key] = (sumSquares / Double(degreesOfFreedom)).squareRoot()
            }
        }
        return SigmaModel(estimated: estimated, configuration: configuration)
    }
}

// MARK: - 距离

/// 一次样本与一个模板之间的距离及其分解。
public struct DistanceBreakdown: Codable, Sendable, Equatable {
    /// 总距离 D。同一个人期望约为 1。
    public var total: Double
    /// 各组的 d_g（已开方）。
    public var groups: [FeatureGroup: Double]
    /// 各组实际参与计算的特征数。
    public var featureCounts: [FeatureGroup: Int]
}

public enum DistanceCalculator {
    /// d_g² = (1/|g|) · Σ_k ((x_k − μ_pk) / σ_k)²，只对两边都有的特征求和；
    /// D = sqrt(Σ_g w_g · d_g² / Σ_g w_g)，只对可用且权重 > 0 的组求和。
    /// 没有任何可比较的组时返回 nil。
    public static func distance(
        probe: [FeatureKey: Double],
        template: PersonTemplate,
        sigmas: SigmaModel
    ) -> DistanceBreakdown? {
        let configuration = sigmas.configuration
        var sumSquares: [FeatureGroup: Double] = [:]
        var counts: [FeatureGroup: Int] = [:]
        for (key, value) in probe {
            guard let reference = template.values[key] else { continue }
            let z = (value - reference) / sigmas.sigma(for: key)
            sumSquares[key.group, default: 0] += z * z
            counts[key.group, default: 0] += 1
        }

        var groups: [FeatureGroup: Double] = [:]
        var weighted = 0.0
        var totalWeight = 0.0
        for (group, count) in counts {
            let dSquared = sumSquares[group, default: 0] / Double(count)
            groups[group] = dSquared.squareRoot()
            let weight = configuration.weight(group)
            if weight > 0 {
                weighted += weight * dSquared
                totalWeight += weight
            }
        }
        guard totalWeight > 0 else { return nil }
        return DistanceBreakdown(total: (weighted / totalWeight).squareRoot(), groups: groups, featureCounts: counts)
    }
}

// MARK: - 判定（开集识别）

public struct MatchCandidate: Codable, Sendable, Equatable {
    public var personID: UUID
    public var distance: DistanceBreakdown
}

public enum MatchDecision: Codable, Sendable, Equatable {
    /// 很接近某一个人，且明显比第二名近。
    case recognized(UUID)
    /// 和几个人都差不多：显示候选 + "都不是，新建"。
    case ambiguous
    /// 和所有人都差很远，或者还没有用户。
    case new

    /// 存进 `attempt.decision` 的文字。
    public var label: String {
        switch self {
        case .recognized: return "recognized"
        case .ambiguous: return "ambiguous"
        case .new: return "new"
        }
    }
}

public struct MatchResult: Codable, Sendable, Equatable {
    public var decision: MatchDecision
    /// 全部可比较的用户，按 D 从小到大。
    public var ranked: [MatchCandidate]
    /// 前若干名，用于"不确定"时的候选列表。
    public var candidates: [MatchCandidate]

    public var d1: Double? { ranked.first?.distance.total }
    public var d2: Double? { ranked.count > 1 ? ranked[1].distance.total : nil }
}

public struct Matcher: Sendable {
    public var configuration: MatcherConfiguration

    public init(configuration: MatcherConfiguration = MatcherConfiguration()) {
        self.configuration = configuration
    }

    /// 用全部已确认样本建模板、估计 σ，然后对本次样本做开集识别。
    public func identify(_ probe: SampleFeatures, enrolled: [LabeledSample]) -> MatchResult {
        let sigmas = SigmaModel.estimate(samples: enrolled, configuration: configuration)
        let templates = Dictionary(grouping: enrolled, by: \.personID).map { personID, samples in
            PersonTemplate.build(personID: personID, samples: samples, limit: configuration.templateSampleLimit)
        }
        return identify(probe, templates: templates, sigmas: sigmas)
    }

    public func identify(_ probe: SampleFeatures, templates: [PersonTemplate], sigmas: SigmaModel) -> MatchResult {
        let probeValues = probe.matchValues
        let ranked = templates
            .compactMap { template -> MatchCandidate? in
                DistanceCalculator.distance(probe: probeValues, template: template, sigmas: sigmas)
                    .map { MatchCandidate(personID: template.personID, distance: $0) }
            }
            .sorted {
                $0.distance.total != $1.distance.total
                    ? $0.distance.total < $1.distance.total
                    : $0.personID.uuidString < $1.personID.uuidString
            }
        let candidates = Array(ranked.prefix(configuration.candidateCount))
        return MatchResult(decision: decide(ranked), ranked: ranked, candidates: candidates)
    }

    func decide(_ ranked: [MatchCandidate]) -> MatchDecision {
        guard let first = ranked.first, first.distance.total <= configuration.newThreshold else { return .new }
        let d1 = first.distance.total
        let marginOK = ranked.count < 2 || ranked[1].distance.total - d1 >= configuration.margin
        if d1 <= configuration.acceptThreshold && marginOK {
            return .recognized(first.personID)
        }
        return .ambiguous
    }
}
