import Foundation
import GRDB

// MARK: - 识别流程（设计文档第 2、5、6 节）

/// 一次识别：样本已存为"未确认"，识别结果已记进 attempt 表，等操作者确认或纠正。
public struct PendingRecognition: Sendable, Equatable {
    public var sample: SampleRecord
    public var attempt: AttemptRecord
    public var result: MatchResult
}

/// 识别记录的统计（设计文档第 9 节主窗口"识别记录与统计"）。
/// 比例都以"已确认真实身份的尝试"为分母，没确认的尝试不知道对错。
public struct RecognitionStats: Sendable, Equatable {
    /// 全部识别尝试（含没确认的）。
    public var attempts = 0
    /// 已确认真实身份的尝试。
    public var confirmed = 0

    /// 直接识别（已确认的尝试里）。
    public var recognized = 0
    /// 直接识别，并且确认就是这个人。
    public var recognizedCorrect = 0
    /// 直接识别，但确认是另一个人：错误接受，最需要避免。
    public var falseAccepts = 0

    /// 判为"不确定"。
    public var ambiguous = 0
    /// "不确定"时第一候选就是本人。
    public var ambiguousTopCandidateCorrect = 0
    /// "不确定"时本人在候选列表里。
    public var ambiguousInCandidates = 0

    /// 判为"没认出来"。
    public var new = 0
    /// 判为"没认出来"，但其实是识别前就已存在的用户（选了已有用户，或误建后合并）。
    public var newButExisting = 0

    public init() {}
}

/// 存进 `attempt.candidatesJSON` 的一项。
public struct StoredCandidate: Codable, Sendable, Equatable {
    public var personID: UUID
    public var total: Double
    public var groups: [String: Double]

    public init(_ candidate: MatchCandidate) {
        personID = candidate.personID
        total = candidate.distance.total
        groups = Dictionary(uniqueKeysWithValues: candidate.distance.groups.map { ($0.key.rawValue, $0.value) })
    }
}

extension AttemptRecord {
    public func candidates() throws -> [StoredCandidate] {
        try JSONDecoder().decode([StoredCandidate].self, from: Data(candidatesJSON.utf8))
    }
}

extension IdentityStore {
    /// 识别一次采集：用全部已确认样本建模板、估计 σ 并判定；样本存为未确认，结果记进 attempt 表。
    /// 本次样本不参与本次匹配（它还没确认）。
    public func recognize(
        capture: CaptureResult,
        features: SampleFeatures,
        deviceMode: DeviceMode?,
        configuration: MatcherConfiguration,
        at date: Date = Date()
    ) throws -> PendingRecognition {
        let result = Matcher(configuration: configuration).identify(features, enrolled: try labeledSamples())
        let sample = try saveSample(capture: capture, features: features, personID: nil,
                                    deviceMode: deviceMode, confirmed: false)
        do {
            let attempt = try recordAttempt(sampleID: sample.id, result: result,
                                            configuration: configuration, at: date)
            return PendingRecognition(sample: sample, attempt: attempt, result: result)
        } catch {
            try? deleteSample(sample.id)
            throw error
        }
    }

    /// 记一次识别尝试。
    @discardableResult
    public func recordAttempt(
        sampleID: UUID,
        result: MatchResult,
        configuration: MatcherConfiguration,
        at date: Date = Date()
    ) throws -> AttemptRecord {
        let encoder = JSONEncoder.sortedKeys
        let predicted: UUID? = if case .recognized(let id) = result.decision { id } else { nil }
        let record = AttemptRecord(
            id: UUID(),
            sampleID: sampleID,
            at: date.truncatedToMilliseconds,
            decision: result.decision.label,
            predictedPersonID: predicted,
            d1: result.d1,
            d2: result.d2,
            candidatesJSON: String(decoding: try encoder.encode(result.candidates.map(StoredCandidate.init)),
                                   as: UTF8.self),
            confirmedPersonID: nil,
            thresholdsJSON: String(decoding: try encoder.encode(configuration), as: UTF8.self)
        )
        try dbQueue.write { try record.insert($0) }
        return record
    }

    /// 操作者确认真实身份（[是我]、从候选里选、纠正、新建后确认）：
    /// 记下 attempt 的真实身份，样本归到这个人名下并标为已确认，从此进入他的模板。
    public func confirmAttempt(_ attemptID: UUID, personID: UUID) throws {
        try dbQueue.write { db in
            guard var attempt = try AttemptRecord.fetchOne(db, key: attemptID.uuidString) else {
                throw IdentityStoreError.attemptNotFound(attemptID)
            }
            guard try Person.exists(db, key: personID.uuidString) else {
                throw IdentityStoreError.personNotFound(personID)
            }
            guard var sample = try SampleRecord.fetchOne(db, key: attempt.sampleID.uuidString) else {
                throw IdentityStoreError.sampleNotFound(attempt.sampleID)
            }
            attempt.confirmedPersonID = personID
            try attempt.update(db)
            sample.personID = personID
            sample.confirmed = true
            try sample.update(db)
        }
    }

    /// 放弃一次识别：删掉样本和原始帧，attempt 随样本级联删除。
    public func discardRecognition(_ pending: PendingRecognition) throws {
        try deleteSample(pending.sample.id)
    }

    /// 识别记录，按时间从新到旧。
    public func attempts(limit: Int? = nil) throws -> [AttemptRecord] {
        try dbQueue.read { db in
            var request = AttemptRecord.order(Column("at").desc)
            if let limit { request = request.limit(limit) }
            return try request.fetchAll(db)
        }
    }

    /// 合并用户（设计文档第 6 节）：系统没认出来、误建了重复用户时，把 `sourceID` 并进 `targetID`。
    /// 样本、识别记录里的预测和确认都改指向 `targetID`，然后删掉 `sourceID`。
    /// 保留目标用户的称呼和同意记录。
    public func mergePerson(_ sourceID: UUID, into targetID: UUID) throws {
        guard sourceID != targetID else { throw IdentityStoreError.cannotMergeIntoSelf }
        try dbQueue.write { db in
            for id in [sourceID, targetID] where try !Person.exists(db, key: id.uuidString) {
                throw IdentityStoreError.personNotFound(id)
            }
            let source = sourceID.uuidString
            let target = targetID.uuidString
            try db.execute(sql: "UPDATE sample SET personID = ? WHERE personID = ?", arguments: [target, source])
            try db.execute(sql: "UPDATE attempt SET predictedPersonID = ? WHERE predictedPersonID = ?",
                           arguments: [target, source])
            try db.execute(sql: "UPDATE attempt SET confirmedPersonID = ? WHERE confirmedPersonID = ?",
                           arguments: [target, source])
            try Person.deleteOne(db, key: source)
        }
    }

    /// 汇总全部识别记录。
    public func recognitionStats() throws -> RecognitionStats {
        let (attempts, createdAt) = try dbQueue.read { db in
            let attempts = try AttemptRecord.fetchAll(db)
            let people = try Person.fetchAll(db)
            return (attempts, Dictionary(uniqueKeysWithValues: people.map { ($0.id, $0.createdAt) }))
        }
        var stats = RecognitionStats()
        stats.attempts = attempts.count
        for attempt in attempts {
            guard let truth = attempt.confirmedPersonID else { continue }
            stats.confirmed += 1
            // 与 MatchDecision.label 一致
            switch attempt.decision {
            case "recognized":
                stats.recognized += 1
                if attempt.predictedPersonID == truth {
                    stats.recognizedCorrect += 1
                } else {
                    stats.falseAccepts += 1
                }
            case "ambiguous":
                stats.ambiguous += 1
                let candidates = (try? attempt.candidates()) ?? []
                if candidates.first?.personID == truth { stats.ambiguousTopCandidateCorrect += 1 }
                if candidates.contains(where: { $0.personID == truth }) { stats.ambiguousInCandidates += 1 }
            case "new":
                stats.new += 1
                if let created = createdAt[truth], created < attempt.at { stats.newButExisting += 1 }
            default:
                break
            }
        }
        return stats
    }
}
