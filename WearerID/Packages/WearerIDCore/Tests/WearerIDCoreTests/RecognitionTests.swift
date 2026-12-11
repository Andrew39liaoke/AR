import Foundation
import Testing
@testable import WearerIDCore

/// P2 识别流程：识别 → 记录 → 确认 / 纠正 / 放弃，以及合并用户和统计。
struct RecognitionTests {
    let temp = TemporaryDirectory()
    let configuration = MatcherConfiguration()

    /// 3 个体型明显不同的人，每人 `samples` 个已确认样本。返回 store 里的用户 ID 和合成的人。
    func enrollThreePeople(_ store: IdentityStore, samples: Int = 3,
                           rng: inout SeededRandom) throws -> [(id: UUID, person: SyntheticPerson)] {
        let bodies = [
            SyntheticPerson(scale: 0.90, eyeHeight: 1.45, rng: &rng),
            SyntheticPerson(scale: 1.00, eyeHeight: 1.56, rng: &rng),
            SyntheticPerson(scale: 1.10, eyeHeight: 1.68, rng: &rng)
        ]
        var enrolled: [(UUID, SyntheticPerson)] = []
        for (i, body) in bodies.enumerated() {
            let person = try store.createPerson(name: "用户 \(i + 1)", consentBy: .wearer)
            for _ in 0..<samples {
                let capture = SyntheticCapture.make(person: body, rng: &rng)
                try store.saveSample(capture: capture, features: FeatureExtractor.extract(from: capture),
                                     personID: person.id, deviceMode: .owner, confirmed: true)
            }
            enrolled.append((person.id, body))
        }
        return enrolled
    }

    func probe(_ body: SyntheticPerson, rng: inout SeededRandom) -> (CaptureResult, SampleFeatures) {
        let capture = SyntheticCapture.make(person: body, rng: &rng)
        return (capture, FeatureExtractor.extract(from: capture))
    }

    @Test("识别本人 → 直接识别；样本先存为未确认，确认后进入模板，统计记一次正确识别")
    func recognizeAndConfirm() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 11)
        let people = try enrollThreePeople(store, rng: &rng)
        let target = people[1]
        let (capture, features) = probe(target.person, rng: &rng)

        let pending = try store.recognize(capture: capture, features: features, deviceMode: .owner,
                                          configuration: configuration)
        #expect(pending.result.decision == .recognized(target.id))
        #expect(pending.attempt.decision == "recognized")
        #expect(pending.attempt.predictedPersonID == target.id)
        #expect(pending.attempt.d1 == pending.result.d1)
        #expect(pending.sample.personID == nil)
        #expect(pending.sample.confirmed == false)
        #expect(try store.labeledSamples().count == 9)
        let thresholds = try JSONDecoder().decode(MatcherConfiguration.self,
                                                  from: Data(pending.attempt.thresholdsJSON.utf8))
        #expect(thresholds == configuration)
        #expect(try pending.attempt.candidates().first?.personID == target.id)

        try store.confirmAttempt(pending.attempt.id, personID: target.id)
        #expect(try store.labeledSamples().count == 10)
        let sample = try #require(try store.samples(personID: target.id).first { $0.id == pending.sample.id })
        #expect(sample.confirmed)
        #expect(try store.attempts().first?.confirmedPersonID == target.id)

        let stats = try store.recognitionStats()
        #expect(stats.attempts == 1)
        #expect(stats.confirmed == 1)
        #expect(stats.recognizedCorrect == 1)
        #expect(stats.falseAccepts == 0)
    }

    @Test("还没有用户 → 没认出来；新建后确认，不算\"其实是老用户\"")
    func emptyStoreIsNew() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 5)
        let body = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let (capture, features) = probe(body, rng: &rng)
        let at = Date(timeIntervalSince1970: 1_800_000_000)

        let pending = try store.recognize(capture: capture, features: features, deviceMode: nil,
                                          configuration: configuration, at: at)
        #expect(pending.result.decision == .new)
        #expect(pending.attempt.d1 == nil)
        #expect(pending.attempt.predictedPersonID == nil)

        let person = try store.createPerson(name: "用户 1", consentBy: .wearer, at: at.addingTimeInterval(5))
        try store.confirmAttempt(pending.attempt.id, personID: person.id)
        let stats = try store.recognitionStats()
        #expect(stats.new == 1)
        #expect(stats.newButExisting == 0)
        #expect(try store.people().first?.sampleCount == 1)
    }

    @Test("放弃识别：样本、原始帧和识别记录都删掉")
    func discard() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 6)
        let body = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let (capture, features) = probe(body, rng: &rng)
        let pending = try store.recognize(capture: capture, features: features, deviceMode: .owner,
                                          configuration: configuration)
        let rawPath = temp.url.appending(path: pending.sample.rawFile).path(percentEncoded: false)
        #expect(FileManager.default.fileExists(atPath: rawPath))

        try store.discardRecognition(pending)
        #expect(try store.samples().isEmpty)
        #expect(try store.attempts().isEmpty)
        #expect(!FileManager.default.fileExists(atPath: rawPath))
    }

    @Test("确认到不存在的人或不存在的记录会报错，数据不变")
    func confirmValidates() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 8)
        let body = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let (capture, features) = probe(body, rng: &rng)
        let pending = try store.recognize(capture: capture, features: features, deviceMode: .owner,
                                          configuration: configuration)
        let ghost = UUID()
        #expect(throws: IdentityStoreError.personNotFound(ghost)) {
            try store.confirmAttempt(pending.attempt.id, personID: ghost)
        }
        #expect(try store.attempts().first?.confirmedPersonID == nil)
        #expect(throws: IdentityStoreError.attemptNotFound(ghost)) {
            try store.confirmAttempt(ghost, personID: ghost)
        }
    }

    @Test("合并用户：样本和识别记录都改指向目标用户，源用户删除，目标的称呼和同意保留")
    func merge() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 9)
        let body = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let original = try store.createPerson(name: "张三", consentBy: .guardian)
        let duplicate = try store.createPerson(name: "用户 2", consentBy: .wearer)
        for _ in 0..<2 {
            let (capture, features) = probe(body, rng: &rng)
            try store.saveSample(capture: capture, features: features, personID: original.id,
                                 deviceMode: .owner, confirmed: true)
        }
        let (capture, features) = probe(body, rng: &rng)
        let sample = try store.saveSample(capture: capture, features: features, personID: nil,
                                          deviceMode: .owner, confirmed: false)
        let result = MatchResult(decision: .recognized(duplicate.id),
                                 ranked: [candidate(0.5, duplicate.id)], candidates: [candidate(0.5, duplicate.id)])
        let attempt = try store.recordAttempt(sampleID: sample.id, result: result, configuration: configuration)
        try store.confirmAttempt(attempt.id, personID: duplicate.id)

        try store.mergePerson(duplicate.id, into: original.id)

        #expect(try store.person(duplicate.id) == nil)
        let kept = try #require(try store.person(original.id))
        #expect(kept.name == "张三")
        #expect(kept.consentBy == .guardian)
        #expect(try store.samples(personID: original.id).count == 3)
        let merged = try #require(try store.attempts().first)
        #expect(merged.predictedPersonID == original.id)
        #expect(merged.confirmedPersonID == original.id)
        #expect(try store.people().map(\.sampleCount) == [3])

        #expect(throws: IdentityStoreError.cannotMergeIntoSelf) {
            try store.mergePerson(original.id, into: original.id)
        }
        #expect(throws: IdentityStoreError.personNotFound(duplicate.id)) {
            try store.mergePerson(duplicate.id, into: original.id)
        }
    }

    @Test("统计：错误接受、不确定时候选是否含本人、判为新人但其实是老用户")
    func stats() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 10)
        let body = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let t0 = Date(timeIntervalSince1970: 1_800_000_000)
        let a = try store.createPerson(name: "A", consentBy: .wearer, at: t0)
        let b = try store.createPerson(name: "B", consentBy: .wearer, at: t0)
        let c = try store.createPerson(name: "C", consentBy: .wearer, at: t0)

        func attempt(_ result: MatchResult, truth: UUID?, at: Date) throws {
            let (capture, features) = probe(body, rng: &rng)
            let sample = try store.saveSample(capture: capture, features: features, personID: nil,
                                              deviceMode: .owner, confirmed: false)
            let record = try store.recordAttempt(sampleID: sample.id, result: result,
                                                 configuration: configuration, at: at)
            if let truth { try store.confirmAttempt(record.id, personID: truth) }
        }
        let later = t0.addingTimeInterval(60)
        // 认错人：说是 A，其实是 B
        try attempt(MatchResult(decision: .recognized(a.id), ranked: [candidate(1, a.id)],
                                candidates: [candidate(1, a.id)]), truth: b.id, at: later)
        // 不确定：候选 B、C，其实是 C（在候选里，但不是第一）
        let bc = [candidate(2, b.id), candidate(2.2, c.id)]
        try attempt(MatchResult(decision: .ambiguous, ranked: bc, candidates: bc), truth: c.id, at: later)
        // 没认出来，但其实是老用户 A
        try attempt(MatchResult(decision: .new, ranked: [], candidates: []), truth: a.id, at: later)
        // 没认出来，确认为识别之后新建的人
        let d = try store.createPerson(name: "D", consentBy: .wearer, at: later.addingTimeInterval(10))
        try attempt(MatchResult(decision: .new, ranked: [], candidates: []), truth: d.id, at: later)
        // 没确认的尝试只算总数
        try attempt(MatchResult(decision: .new, ranked: [], candidates: []), truth: nil, at: later)

        let stats = try store.recognitionStats()
        #expect(stats.attempts == 5)
        #expect(stats.confirmed == 4)
        #expect(stats.recognized == 1)
        #expect(stats.falseAccepts == 1)
        #expect(stats.recognizedCorrect == 0)
        #expect(stats.ambiguous == 1)
        #expect(stats.ambiguousTopCandidateCorrect == 0)
        #expect(stats.ambiguousInCandidates == 1)
        #expect(stats.new == 2)
        #expect(stats.newButExisting == 1)
    }

    @Test("连续识别同一个人并确认，模板越用越多；删除用户时他的识别记录一并删除")
    func repeatedUseAndDelete() throws {
        let store = try IdentityStore(directory: temp.url)
        var rng = SeededRandom(seed: 12)
        let people = try enrollThreePeople(store, samples: 2, rng: &rng)
        let target = people[0]
        for _ in 0..<3 {
            let (capture, features) = probe(target.person, rng: &rng)
            let pending = try store.recognize(capture: capture, features: features, deviceMode: .owner,
                                              configuration: configuration)
            #expect(pending.result.ranked.first?.personID == target.id)
            try store.confirmAttempt(pending.attempt.id, personID: target.id)
        }
        #expect(try store.people().first { $0.id == target.id }?.sampleCount == 5)
        #expect(try store.attempts().count == 3)

        try store.deletePerson(target.id)
        #expect(try store.attempts().isEmpty)
    }
}
