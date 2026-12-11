import Foundation
import Testing
@testable import WearerIDCore

/// 只带尺寸和身高的简化样本，便于手算距离。
func makeFeatures(
    palmWidth: Double? = nil,
    palmLength: Double? = nil,
    height: Double? = nil,
    posture: Posture = .standing,
    chirality: Chirality = .right
) -> SampleFeatures {
    var size: [String: FeatureStat] = [:]
    if let palmWidth { size["palmWidth"] = FeatureStat(median: palmWidth, std: 0, count: 1) }
    if let palmLength { size["palmLength"] = FeatureStat(median: palmLength, std: 0, count: 1) }
    let hand = size.isEmpty ? nil : HandFeatures(validFrames: 1, size: size, bones: [:], shape: [:],
                                                 forearmSegment: nil, fingerBendDegrees: [:])
    let heightMeasurement = height.map {
        HeightMeasurement(median: $0, iqr: 0, validFrames: 1, floorY: 0, warnings: [])
    }
    return SampleFeatures(
        posture: posture,
        height: heightMeasurement,
        left: chirality == .left ? hand : nil,
        right: chirality == .right ? hand : nil
    )
}

func candidate(_ distance: Double, _ id: UUID = UUID()) -> MatchCandidate {
    MatchCandidate(personID: id, distance: DistanceBreakdown(total: distance, groups: [:], featureCounts: [:]))
}

struct TemplateTests {
    @Test("模板只用最近 N 个样本，取中位数")
    func usesNewestSamples() {
        let id = UUID()
        let samples = (0..<5).map { i in
            // 最老的 2 个样本是异常值
            LabeledSample(personID: id, capturedAt: Date(timeIntervalSince1970: Double(i)),
                          features: makeFeatures(palmWidth: i < 2 ? 1.0 : 0.08 + Double(i) * 0.001))
        }
        let template = PersonTemplate.build(personID: id, samples: samples, limit: 3)
        #expect(abs(template.values[.size(.right, .palmWidth)]! - 0.083) < 1e-9)
        #expect(template.sampleCount == 5)
    }

    @Test("身高按姿势分开建模板")
    func heightPerPosture() {
        let id = UUID()
        let samples = [
            LabeledSample(personID: id, capturedAt: Date(), features: makeFeatures(height: 1.55)),
            LabeledSample(personID: id, capturedAt: Date(), features: makeFeatures(height: 1.12, posture: .seated))
        ]
        let template = PersonTemplate.build(personID: id, samples: samples, limit: 10)
        #expect(template.values[.height(.standing)] == 1.55)
        #expect(template.values[.height(.seated)] == 1.12)
    }
}

struct SigmaTests {
    let config = MatcherConfiguration()

    @Test("同一个人的采集对不足 6 对时用默认值")
    func defaultsWithTooFewPairs() {
        let id = UUID()
        // 1 个人 3 次 = 3 对
        let samples = [0.080, 0.083, 0.086].map {
            LabeledSample(personID: id, capturedAt: Date(), features: makeFeatures(palmWidth: $0))
        }
        let sigmas = SigmaModel.estimate(samples: samples, configuration: config)
        #expect(sigmas.estimated.isEmpty)
        #expect(sigmas.sigma(for: .size(.right, .palmWidth)) == 0.003)
        #expect(sigmas.sigma(for: .height(.standing)) == 0.02)
        #expect(sigmas.sigma(for: .shape(.left, BoneSegment.all[0])) == 0.03)
    }

    @Test("对数足够时用合并人内标准差，人间差异不计入")
    func pooledWithinPersonStd() throws {
        let a = UUID(), b = UUID()
        // A: 0.080 ± 0.002（均值 0.080）；B: 0.100 ± 0.002（均值 0.100）。各 4 次 = 12 对
        let values: [(UUID, Double)] = [
            (a, 0.078), (a, 0.082), (a, 0.078), (a, 0.082),
            (b, 0.098), (b, 0.102), (b, 0.098), (b, 0.102)
        ]
        let samples = values.map {
            LabeledSample(personID: $0.0, capturedAt: Date(), features: makeFeatures(palmWidth: $0.1))
        }
        let sigmas = SigmaModel.estimate(samples: samples, configuration: config)
        // SS = 8 × 0.002² ，自由度 = 6 → σ = 0.002 × sqrt(8/6)
        let expected = 0.002 * (8.0 / 6.0).squareRoot()
        #expect(abs(try #require(sigmas.estimated[.size(.right, .palmWidth)]) - expected) < 1e-9)
    }

    @Test("估计值低于下限时用下限")
    func floorApplies() {
        let sigmas = SigmaModel(estimated: [.size(.right, .palmWidth): 0.0001], configuration: config)
        #expect(sigmas.sigma(for: .size(.right, .palmWidth)) == 0.001)
    }
}

struct DistanceTests {
    let config = MatcherConfiguration()
    var sigmas: SigmaModel { SigmaModel(estimated: [:], configuration: config) }

    @Test("按组平均再按权重合并：两个尺寸特征一个差 1σ、一个差 0，身高差 0 → D = 0.5")
    func groupAveraging() throws {
        let template = PersonTemplate(personID: UUID(), values: [
            .size(.right, .palmWidth): 0.080, .size(.right, .palmLength): 0.090, .height(.standing): 1.55
        ], sampleCount: 1)
        let probe = makeFeatures(palmWidth: 0.083, palmLength: 0.090, height: 1.55).matchValues
        let d = try #require(DistanceCalculator.distance(probe: probe, template: template, sigmas: sigmas))
        // d_size² = (1 + 0) / 2 = 0.5；d_height² = 0；D = sqrt((0.5 + 0) / 2) = 0.5
        #expect(abs(d.total - 0.5) < 1e-9)
        #expect(abs(d.groups[.size]! - 0.5.squareRoot()) < 1e-9)
        #expect(d.featureCounts[.size] == 2)
    }

    @Test("权重为 0 的组不参与总距离")
    func zeroWeightGroupExcluded() throws {
        var config = config
        config.weights[.height] = 0
        let template = PersonTemplate(personID: UUID(), values: [
            .size(.right, .palmWidth): 0.080, .height(.standing): 1.55
        ], sampleCount: 1)
        let probe = makeFeatures(palmWidth: 0.086, height: 2.55).matchValues
        let d = try #require(DistanceCalculator.distance(
            probe: probe, template: template, sigmas: SigmaModel(estimated: [:], configuration: config)))
        #expect(abs(d.total - 2) < 1e-9)
    }

    @Test("左手只和左手比，站姿只和站姿比；没有可比较的特征时返回 nil")
    func onlyComparableKeys() {
        let template = PersonTemplate(personID: UUID(), values: [
            .size(.left, .palmWidth): 0.080, .height(.seated): 1.10
        ], sampleCount: 1)
        let probe = makeFeatures(palmWidth: 0.080, height: 1.55, posture: .standing, chirality: .right).matchValues
        #expect(DistanceCalculator.distance(probe: probe, template: template, sigmas: sigmas) == nil)
    }
}

struct DecisionTests {
    let matcher = Matcher()

    @Test("还没有用户 → 新建")
    func emptyIsNew() {
        let result = matcher.identify(makeFeatures(palmWidth: 0.08), enrolled: [])
        #expect(result.decision == .new)
        #expect(result.d1 == nil)
    }

    @Test("开集判定规则（T_accept 1.8 / T_new 3.0 / M 1.0）")
    func rules() {
        let a = UUID()
        #expect(matcher.decide([candidate(1.0, a)]) == .recognized(a))           // 只有一个用户，不看间隔
        #expect(matcher.decide([candidate(1.0, a), candidate(2.5)]) == .recognized(a))
        #expect(matcher.decide([candidate(1.0, a), candidate(1.5)]) == .ambiguous) // 和第二名太近
        #expect(matcher.decide([candidate(2.5, a)]) == .ambiguous)                // 不够近，也不算远
        #expect(matcher.decide([candidate(3.5, a)]) == .new)
    }

    @Test("候选列表最多 3 人，按距离排序")
    func candidatesTopThree() {
        let ids = (0..<5).map { _ in UUID() }
        let templates = ids.enumerated().map { i, id in
            PersonTemplate(personID: id, values: [.size(.right, .palmWidth): 0.080 + Double(i) * 0.001],
                           sampleCount: 1)
        }
        let result = matcher.identify(makeFeatures(palmWidth: 0.0805), templates: templates,
                                      sigmas: SigmaModel(estimated: [:], configuration: matcher.configuration))
        #expect(result.ranked.count == 5)
        #expect(result.candidates.count == 3)
        #expect(Set(result.candidates.prefix(2).map(\.personID)) == Set(ids.prefix(2)))
        #expect(result.decision == .ambiguous)
    }

    @Test("判定结果和配置能编码成 JSON（存进 attempt 表）")
    func encodable() throws {
        let encoder = JSONEncoder()
        let result = matcher.identify(makeFeatures(palmWidth: 0.08), templates: [
            PersonTemplate(personID: UUID(), values: [.size(.right, .palmWidth): 0.08], sampleCount: 1)
        ], sigmas: SigmaModel(estimated: [:], configuration: matcher.configuration))
        let data = try encoder.encode(result)
        #expect(try JSONDecoder().decode(MatchResult.self, from: data) == result)
        let configData = try encoder.encode(matcher.configuration)
        #expect(try JSONDecoder().decode(MatcherConfiguration.self, from: configData) == matcher.configuration)
    }
}

/// 端到端：合成 3 个人 × 5 次重新佩戴，走完"原始帧 → 特征 → 匹配 → 判定"。
struct EndToEndTests {
    struct Session {
        let person: SyntheticPerson
        let features: SampleFeatures
        let at: Date
    }

    static func makeSessions(people: [SyntheticPerson], sessions: Int, rng: inout SeededRandom) -> [Session] {
        var result: [Session] = []
        for person in people {
            for s in 0..<sessions {
                let capture = SyntheticCapture.make(person: person, rng: &rng)
                result.append(Session(person: person, features: FeatureExtractor.extract(from: capture),
                                      at: Date(timeIntervalSince1970: Double(s) * 86_400)))
            }
        }
        return result
    }

    @Test("体型差别明显的 3 个人：留一次采集测试，15 次第一名全是本人，不认错人，绝大多数直接识别")
    func leaveOneSessionOut() {
        var rng = SeededRandom(seed: 42)
        let people = [
            SyntheticPerson(scale: 0.90, eyeHeight: 1.45, rng: &rng),
            SyntheticPerson(scale: 1.00, eyeHeight: 1.56, rng: &rng),
            SyntheticPerson(scale: 1.10, eyeHeight: 1.68, rng: &rng)
        ]
        let sessions = Self.makeSessions(people: people, sessions: 5, rng: &rng)
        let matcher = Matcher()

        var recognized = 0
        for (i, probe) in sessions.enumerated() {
            let enrolled = sessions.enumerated().filter { $0.offset != i }.map {
                LabeledSample(personID: $0.element.person.id, capturedAt: $0.element.at, features: $0.element.features)
            }
            let result = matcher.identify(probe.features, enrolled: enrolled)
            #expect(result.ranked.first?.personID == probe.person.id)
            switch result.decision {
            case .recognized(let id):
                #expect(id == probe.person.id)
                recognized += 1
            case .ambiguous:
                // 同一个人偶尔也会超过 T_accept（单个身高特征的偏差就能拉高 D），这时交给操作者选
                #expect(result.candidates.first?.personID == probe.person.id)
            case .new:
                Issue.record("本人被判成了新人：D1 = \(result.d1 ?? .nan)")
            }
        }
        // 固定种子下为 14/15：有 1 次本人的 D1 = 1.82，刚超过 1.8，判为"不确定"
        #expect(recognized >= 13)
    }

    @Test("留一个人当新人：体型明显不同的新人被判为\"没认出来\"")
    func newPersonIsRejected() {
        var rng = SeededRandom(seed: 7)
        let people = [
            SyntheticPerson(scale: 0.90, eyeHeight: 1.45, rng: &rng),
            SyntheticPerson(scale: 1.00, eyeHeight: 1.56, rng: &rng),
            SyntheticPerson(scale: 1.10, eyeHeight: 1.68, rng: &rng)
        ]
        let enrolled = Self.makeSessions(people: people, sessions: 4, rng: &rng).map {
            LabeledSample(personID: $0.person.id, capturedAt: $0.at, features: $0.features)
        }
        let stranger = SyntheticPerson(scale: 1.20, eyeHeight: 1.82, rng: &rng)
        let probe = FeatureExtractor.extract(from: SyntheticCapture.make(person: stranger, rng: &rng))
        let result = Matcher().identify(probe, enrolled: enrolled)
        #expect(result.decision == .new)
    }

    @Test("如果形状比例对所有人都一样（ARKit 只做整体缩放），形状组对区分没有贡献")
    func deadShapeGroupDoesNotSeparate() throws {
        var rng = SeededRandom(seed: 3)
        let a = SyntheticPerson(scale: 0.95, eyeHeight: 1.55, shapeJitter: 0, rng: &rng)
        let b = SyntheticPerson(scale: 1.05, eyeHeight: 1.55, shapeJitter: 0, rng: &rng)
        let fa = FeatureExtractor.extract(from: SyntheticCapture.make(person: a, noise: .none, rng: &rng))
        let fb = FeatureExtractor.extract(from: SyntheticCapture.make(person: b, noise: .none, rng: &rng))
        let template = PersonTemplate.build(personID: a.id, samples: [
            LabeledSample(personID: a.id, capturedAt: Date(), features: fa)
        ], limit: 10)
        let sigmas = SigmaModel(estimated: [:], configuration: MatcherConfiguration())
        let d = try #require(DistanceCalculator.distance(probe: fb.matchValues, template: template, sigmas: sigmas))
        #expect(d.groups[.shape]! < 0.01)
        #expect(d.groups[.size]! > 2)
    }
}
