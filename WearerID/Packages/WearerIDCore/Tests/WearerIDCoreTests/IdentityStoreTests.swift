import Foundation
import GRDB
import Testing
@testable import WearerIDCore

/// 每个测试一个临时目录，测试结束删除。
final class TemporaryDirectory {
    let url: URL

    init() {
        url = FileManager.default.temporaryDirectory.appending(path: "WearerIDTests-\(UUID().uuidString)")
    }

    deinit { try? FileManager.default.removeItem(at: url) }
}

struct IdentityStoreTests {
    let temp = TemporaryDirectory()

    func makeCapture(seed: UInt64, posture: Posture = .standing) -> (CaptureResult, SampleFeatures) {
        var rng = SeededRandom(seed: seed)
        let person = SyntheticPerson(scale: 1.0, eyeHeight: 1.55, rng: &rng)
        let capture = SyntheticCapture.make(person: person, posture: posture, handFramesPerHand: 20, rng: &rng)
        return (capture, FeatureExtractor.extract(from: capture))
    }

    @Test("新建用户会记下同意时间和同意人；改名生效")
    func createAndRenamePerson() throws {
        let store = try IdentityStore(directory: temp.url)
        let person = try store.createPerson(name: "用户 1", consentBy: .guardian,
                                            at: Date(timeIntervalSince1970: 1_800_000_000))
        #expect(person.consentBy == .guardian)
        #expect(person.consentAt == person.createdAt)
        try store.renamePerson(person.id, to: "张三")
        #expect(try store.person(person.id)?.name == "张三")
        let missing = UUID()
        #expect(throws: IdentityStoreError.personNotFound(missing)) {
            try store.renamePerson(missing, to: "x")
        }
    }

    @Test("保存样本：原始帧文件和数据库记录都在，读回的原始帧与特征和保存时一致")
    func saveAndReadBackSample() throws {
        let store = try IdentityStore(directory: temp.url)
        let person = try store.createPerson(name: "A", consentBy: .wearer)
        let (capture, features) = makeCapture(seed: 1)
        let record = try store.saveSample(capture: capture, features: features, personID: person.id,
                                          deviceMode: .owner, confirmed: true)

        #expect(FileManager.default.fileExists(atPath: temp.url.appending(path: record.rawFile).path(percentEncoded: false)))
        #expect(try store.rawCapture(for: record) == capture)
        #expect(try record.features() == features)
        #expect(record.headHeight == features.height?.median)
        #expect(record.leftValidFrames == features.left?.validFrames)

        let fetched = try #require(try store.samples(personID: person.id).first)
        #expect(fetched == record)
    }

    @Test("只有已确认且有归属的样本才算标注样本；用户列表只统计已确认的")
    func labeledSamplesOnlyConfirmed() throws {
        let store = try IdentityStore(directory: temp.url)
        let a = try store.createPerson(name: "A", consentBy: .wearer)
        let (capture, features) = makeCapture(seed: 2)
        try store.saveSample(capture: capture, features: features, personID: a.id, deviceMode: .owner, confirmed: true)
        let pending = try store.saveSample(capture: capture, features: features, personID: a.id,
                                           deviceMode: .owner, confirmed: false)
        try store.saveSample(capture: capture, features: features, personID: nil, deviceMode: nil, confirmed: false)

        #expect(try store.labeledSamples().count == 1)
        #expect(try store.people().first?.sampleCount == 1)

        try store.assignSample(pending.id, to: a.id, confirmed: true)
        #expect(try store.labeledSamples().count == 2)
        #expect(try store.people().first?.sampleCount == 2)
        #expect(try store.people().first?.lastCapturedAt == capture.capturedAt)
    }

    @Test("删除用户时连同他的样本和原始帧文件一起删掉，别人的不受影响")
    func deletePersonCascades() throws {
        let store = try IdentityStore(directory: temp.url)
        let a = try store.createPerson(name: "A", consentBy: .wearer)
        let b = try store.createPerson(name: "B", consentBy: .wearer)
        let (capture, features) = makeCapture(seed: 3)
        let sampleA = try store.saveSample(capture: capture, features: features, personID: a.id,
                                           deviceMode: .owner, confirmed: true)
        let sampleB = try store.saveSample(capture: capture, features: features, personID: b.id,
                                           deviceMode: .owner, confirmed: true)

        try store.deletePerson(a.id)

        #expect(try store.person(a.id) == nil)
        #expect(try store.samples().map(\.id) == [sampleB.id])
        let fileA = temp.url.appending(path: sampleA.rawFile).path(percentEncoded: false)
        let fileB = temp.url.appending(path: sampleB.rawFile).path(percentEncoded: false)
        #expect(!FileManager.default.fileExists(atPath: fileA))
        #expect(FileManager.default.fileExists(atPath: fileB))
    }

    @Test("删除单个样本会删掉原始帧文件")
    func deleteSample() throws {
        let store = try IdentityStore(directory: temp.url)
        let (capture, features) = makeCapture(seed: 4)
        let sample = try store.saveSample(capture: capture, features: features, personID: nil,
                                          deviceMode: nil, confirmed: false)
        try store.deleteSample(sample.id)
        #expect(try store.samples().isEmpty)
        #expect(!FileManager.default.fileExists(atPath: temp.url.appending(path: sample.rawFile).path(percentEncoded: false)))
    }

    @Test("重新打开同一目录，数据还在")
    func reopen() throws {
        let person: Person
        do {
            let store = try IdentityStore(directory: temp.url)
            person = try store.createPerson(name: "A", consentBy: .wearer)
        }
        let reopened = try IdentityStore(directory: temp.url)
        let fetched = try #require(try reopened.people().first?.person)
        #expect(fetched.id == person.id && fetched.name == person.name && fetched.consentBy == person.consentBy)
        // 数据库里的时间只保存到毫秒，读回后可能差一个浮点舍入误差
        #expect(abs(fetched.createdAt.timeIntervalSince(person.createdAt)) < 0.001)
    }

    @Test("导出：数据库快照可以独立打开，UUID 和枚举以文本存储，原始帧和说明文件齐全")
    func exportSnapshot() throws {
        let store = try IdentityStore(directory: temp.url)
        let person = try store.createPerson(name: "A", consentBy: .wearer)
        let (capture, features) = makeCapture(seed: 5, posture: .seated)
        let sample = try store.saveSample(capture: capture, features: features, personID: person.id,
                                          deviceMode: .guest, confirmed: true)

        let destination = temp.url.appending(path: "export")
        let summary = try store.exportSnapshot(to: destination)
        #expect(summary.people == 1 && summary.samples == 1 && summary.attempts == 0)

        // 再导出一次会覆盖旧目录
        _ = try store.exportSnapshot(to: destination)

        let exported = try DatabaseQueue(path: destination.appending(path: "wearer.sqlite").path(percentEncoded: false))
        let row = try #require(try exported.read { db in
            try Row.fetchOne(db, sql: "SELECT personID, posture, deviceMode FROM sample")
        })
        #expect(row["personID"] as String? == person.id.uuidString)
        #expect(row["posture"] as String? == "seated")
        #expect(row["deviceMode"] as String? == "guest")
        try exported.close()

        let rawPath = destination.appending(path: sample.rawFile).path(percentEncoded: false)
        #expect(FileManager.default.fileExists(atPath: rawPath))
        #expect(FileManager.default.fileExists(atPath: destination.appending(path: "export.json").path(percentEncoded: false)))
    }
}
