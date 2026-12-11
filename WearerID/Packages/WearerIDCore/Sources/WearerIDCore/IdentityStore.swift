import Foundation
import GRDB

// MARK: - 记录

// 枚举按 rawValue 存成文本，方便在 Mac 上直接查询。
extension Posture: DatabaseValueConvertible {}

/// 谁给的同意（设计文档 7.2 节）。
public enum ConsentGiver: String, Codable, Sendable, CaseIterable, DatabaseValueConvertible {
    /// 本人。
    case wearer
    /// 本人无法表达时，由监护人确认。
    case guardian
}

/// 采集时设备处于哪种模式（设计文档 10.1、10.2 节）。
public enum DeviceMode: String, Codable, Sendable, CaseIterable, DatabaseValueConvertible {
    /// 主人账户（用的是主人的手部设置）。
    case owner
    /// 访客模式（佩戴者做了自己的手部设置）。
    case guest
}

public struct Person: Codable, Sendable, Equatable, Identifiable, FetchableRecord, PersistableRecord {
    public static let databaseTableName = "person"
    public static func databaseUUIDEncodingStrategy(for column: String) -> DatabaseUUIDEncodingStrategy {
        .uppercaseString
    }

    public var id: UUID
    public var name: String
    public var createdAt: Date
    public var note: String?
    public var consentAt: Date?
    public var consentBy: ConsentGiver?

    public init(id: UUID = UUID(), name: String, createdAt: Date = Date(), note: String? = nil,
                consentAt: Date?, consentBy: ConsentGiver?) {
        self.id = id
        self.name = name
        self.createdAt = createdAt.truncatedToMilliseconds
        self.note = note
        self.consentAt = consentAt?.truncatedToMilliseconds
        self.consentBy = consentBy
    }
}

/// 一次采集的样本。特征整体存成 JSON；常用的几个量单独成列，方便在 Mac 上直接查询。
public struct SampleRecord: Codable, Sendable, Equatable, Identifiable, FetchableRecord, PersistableRecord {
    public static let databaseTableName = "sample"
    public static func databaseUUIDEncodingStrategy(for column: String) -> DatabaseUUIDEncodingStrategy {
        .uppercaseString
    }

    public var id: UUID
    /// 归属的人；还没确认归属时为 nil。
    public var personID: UUID?
    public var capturedAt: Date
    public var posture: Posture
    public var deviceMode: DeviceMode?
    public var headHeight: Double?
    public var headHeightIQR: Double?
    public var featuresJSON: String
    public var leftValidFrames: Int
    public var rightValidFrames: Int
    /// 原始帧文件相对存储目录的路径，例如 `raw/<id>.json`。
    public var rawFile: String
    /// 归属是否经过操作者确认。未确认的样本不进模板。
    public var confirmed: Bool
    public var note: String?

    public func features() throws -> SampleFeatures {
        try JSONDecoder().decode(SampleFeatures.self, from: Data(featuresJSON.utf8))
    }
}

/// 一次识别尝试（P2 写入）。每次都记下"系统猜的是谁"和"实际是谁"。
public struct AttemptRecord: Codable, Sendable, Equatable, Identifiable, FetchableRecord, PersistableRecord {
    public static let databaseTableName = "attempt"
    public static func databaseUUIDEncodingStrategy(for column: String) -> DatabaseUUIDEncodingStrategy {
        .uppercaseString
    }

    public var id: UUID
    public var sampleID: UUID
    public var at: Date
    public var decision: String
    public var predictedPersonID: UUID?
    public var d1: Double?
    public var d2: Double?
    public var candidatesJSON: String
    public var confirmedPersonID: UUID?
    public var thresholdsJSON: String
}

/// 用户列表的一行。
public struct PersonSummary: Sendable, Equatable, Identifiable {
    public var person: Person
    public var sampleCount: Int
    public var lastCapturedAt: Date?

    public var id: UUID { person.id }
}

// MARK: - 存储

public enum IdentityStoreError: Error, Equatable {
    case personNotFound(UUID)
    case sampleNotFound(UUID)
    case attemptNotFound(UUID)
    case cannotMergeIntoSelf
}

/// 本机存储：SQLite（用户、样本特征、识别记录）+ 每个样本一个原始帧 JSON 文件（设计文档第 7 节）。
///
/// 目录结构：
/// ```
/// <directory>/wearer.sqlite
/// <directory>/raw/<sampleID>.json
/// ```
public final class IdentityStore: Sendable {
    public static let databaseFileName = "wearer.sqlite"
    public static let rawDirectoryName = "raw"

    public let directory: URL
    public let dbQueue: DatabaseQueue

    public var databaseURL: URL { directory.appending(path: Self.databaseFileName) }
    public var rawDirectory: URL { directory.appending(path: Self.rawDirectoryName, directoryHint: .isDirectory) }

    public init(directory: URL) throws {
        self.directory = directory
        let fileManager = FileManager.default
        try fileManager.createDirectory(at: directory.appending(path: Self.rawDirectoryName),
                                        withIntermediateDirectories: true)
        dbQueue = try DatabaseQueue(path: directory.appending(path: Self.databaseFileName).path(percentEncoded: false))
        try Self.migrator.migrate(dbQueue)
    }

    static var migrator: DatabaseMigrator {
        var migrator = DatabaseMigrator()
        migrator.registerMigration("v1") { db in
            try db.create(table: "person") { t in
                t.column("id", .text).primaryKey()
                t.column("name", .text).notNull()
                t.column("createdAt", .datetime).notNull()
                t.column("note", .text)
                t.column("consentAt", .datetime)
                t.column("consentBy", .text)
            }
            try db.create(table: "sample") { t in
                t.column("id", .text).primaryKey()
                t.column("personID", .text).indexed().references("person", onDelete: .setNull)
                t.column("capturedAt", .datetime).notNull()
                t.column("posture", .text).notNull()
                t.column("deviceMode", .text)
                t.column("headHeight", .double)
                t.column("headHeightIQR", .double)
                t.column("featuresJSON", .text).notNull()
                t.column("leftValidFrames", .integer).notNull()
                t.column("rightValidFrames", .integer).notNull()
                t.column("rawFile", .text).notNull()
                t.column("confirmed", .boolean).notNull()
                t.column("note", .text)
            }
            try db.create(table: "attempt") { t in
                t.column("id", .text).primaryKey()
                t.column("sampleID", .text).notNull().indexed().references("sample", onDelete: .cascade)
                t.column("at", .datetime).notNull()
                t.column("decision", .text).notNull()
                t.column("predictedPersonID", .text).references("person", onDelete: .setNull)
                t.column("d1", .double)
                t.column("d2", .double)
                t.column("candidatesJSON", .text).notNull()
                t.column("confirmedPersonID", .text).references("person", onDelete: .setNull)
                t.column("thresholdsJSON", .text).notNull()
            }
        }
        return migrator
    }

    // MARK: 用户

    @discardableResult
    public func createPerson(name: String, consentBy: ConsentGiver?, note: String? = nil,
                             at date: Date = Date()) throws -> Person {
        let person = Person(name: name, createdAt: date, note: note,
                            consentAt: consentBy == nil ? nil : date, consentBy: consentBy)
        try dbQueue.write { try person.insert($0) }
        return person
    }

    public func renamePerson(_ id: UUID, to name: String) throws {
        try dbQueue.write { db in
            guard var person = try Person.fetchOne(db, key: id.uuidString) else { throw IdentityStoreError.personNotFound(id) }
            person.name = name
            try person.update(db)
        }
    }

    public func person(_ id: UUID) throws -> Person? {
        try dbQueue.read { try Person.fetchOne($0, key: id.uuidString) }
    }

    /// 全部用户，按创建时间排序，附带已确认样本数和最近一次采集时间。
    public func people() throws -> [PersonSummary] {
        try dbQueue.read { db in
            let people = try Person.order(Column("createdAt"), Column("name")).fetchAll(db)
            let rows = try Row.fetchAll(db, sql: """
                SELECT personID, COUNT(*) AS n, MAX(capturedAt) AS last
                FROM sample WHERE personID IS NOT NULL AND confirmed = 1
                GROUP BY personID
                """)
            var stats: [UUID: (Int, Date?)] = [:]
            for row in rows {
                if let id = UUID(uuidString: row["personID"]) {
                    stats[id] = (row["n"], row["last"])
                }
            }
            return people.map { PersonSummary(person: $0, sampleCount: stats[$0.id]?.0 ?? 0,
                                              lastCapturedAt: stats[$0.id]?.1) }
        }
    }

    /// 删除用户，连同他的样本和原始帧文件（设计文档第 6 节）。
    public func deletePerson(_ id: UUID) throws {
        let rawFiles = try dbQueue.write { db -> [String] in
            guard try Person.exists(db, key: id.uuidString) else { throw IdentityStoreError.personNotFound(id) }
            let samples = try SampleRecord.filter(Column("personID") == id.uuidString).fetchAll(db)
            for sample in samples { try sample.delete(db) }
            try Person.deleteOne(db, key: id.uuidString)
            return samples.map(\.rawFile)
        }
        removeRawFiles(rawFiles)
    }

    // MARK: 样本

    /// 保存一次采集：先写原始帧文件，再写数据库；数据库写失败时删掉刚写的文件。
    @discardableResult
    public func saveSample(
        capture: CaptureResult,
        features: SampleFeatures,
        personID: UUID?,
        deviceMode: DeviceMode?,
        confirmed: Bool,
        note: String? = nil
    ) throws -> SampleRecord {
        let id = UUID()
        let rawFile = "\(Self.rawDirectoryName)/\(id.uuidString).json"
        let rawURL = directory.appending(path: rawFile)
        try CaptureResult.makeEncoder().encode(capture).write(to: rawURL, options: .atomic)

        let featuresData = try JSONEncoder.sortedKeys.encode(features)
        let record = SampleRecord(
            id: id,
            personID: personID,
            capturedAt: capture.capturedAt,
            posture: capture.posture,
            deviceMode: deviceMode,
            headHeight: features.height?.median,
            headHeightIQR: features.height?.iqr,
            featuresJSON: String(decoding: featuresData, as: UTF8.self),
            leftValidFrames: features.left?.validFrames ?? 0,
            rightValidFrames: features.right?.validFrames ?? 0,
            rawFile: rawFile,
            confirmed: confirmed,
            note: note
        )
        do {
            try dbQueue.write { try record.insert($0) }
        } catch {
            try? FileManager.default.removeItem(at: rawURL)
            throw error
        }
        return record
    }

    /// 改样本的归属（纠正标注、确认）。
    public func assignSample(_ id: UUID, to personID: UUID?, confirmed: Bool) throws {
        try dbQueue.write { db in
            guard var sample = try SampleRecord.fetchOne(db, key: id.uuidString) else {
                throw IdentityStoreError.sampleNotFound(id)
            }
            sample.personID = personID
            sample.confirmed = confirmed
            try sample.update(db)
        }
    }

    public func deleteSample(_ id: UUID) throws {
        let rawFile = try dbQueue.write { db -> String in
            guard let sample = try SampleRecord.fetchOne(db, key: id.uuidString) else {
                throw IdentityStoreError.sampleNotFound(id)
            }
            try sample.delete(db)
            return sample.rawFile
        }
        removeRawFiles([rawFile])
    }

    /// 样本，按采集时间从新到旧。给了 personID 就只取这个人的。
    public func samples(personID: UUID? = nil) throws -> [SampleRecord] {
        try dbQueue.read { db in
            var request = SampleRecord.order(Column("capturedAt").desc)
            if let personID { request = request.filter(Column("personID") == personID.uuidString) }
            return try request.fetchAll(db)
        }
    }

    /// 全部已确认归属的样本，供匹配建模板、估计 σ。
    public func labeledSamples() throws -> [LabeledSample] {
        try dbQueue.read { db in
            try SampleRecord
                .filter(Column("confirmed") == true && Column("personID") != nil)
                .fetchAll(db)
        }
        .compactMap { record in
            guard let personID = record.personID else { return nil }
            return LabeledSample(personID: personID, capturedAt: record.capturedAt, features: try record.features())
        }
    }

    public func rawCapture(for sample: SampleRecord) throws -> CaptureResult {
        let data = try Data(contentsOf: directory.appending(path: sample.rawFile))
        return try CaptureResult.makeDecoder().decode(CaptureResult.self, from: data)
    }

    // MARK: 导出

    /// 导出到 `destination` 目录（会先清空）：数据库的一致性快照 + 全部原始帧 + 说明文件。
    /// 打包成 zip、通过分享面板传到 Mac 的事由 App 负责。
    public func exportSnapshot(to destination: URL, at date: Date = Date()) throws -> ExportSummary {
        let fileManager = FileManager.default
        if fileManager.fileExists(atPath: destination.path(percentEncoded: false)) {
            try fileManager.removeItem(at: destination)
        }
        try fileManager.createDirectory(at: destination, withIntermediateDirectories: true)

        let snapshot = try DatabaseQueue(
            path: destination.appending(path: Self.databaseFileName).path(percentEncoded: false))
        try dbQueue.backup(to: snapshot)
        try snapshot.close()

        try fileManager.copyItem(at: rawDirectory, to: destination.appending(path: Self.rawDirectoryName))

        let summary = try dbQueue.read { db in
            ExportSummary(
                exportedAt: date,
                people: try Person.fetchCount(db),
                samples: try SampleRecord.fetchCount(db),
                attempts: try AttemptRecord.fetchCount(db),
                captureFormatVersion: CaptureResult.currentFormatVersion,
                extractorVersion: SampleFeatures.currentExtractorVersion
            )
        }
        let encoder = JSONEncoder.sortedKeys
        encoder.dateEncodingStrategy = .iso8601
        encoder.outputFormatting.insert(.prettyPrinted)
        try encoder.encode(summary).write(to: destination.appending(path: "export.json"))
        return summary
    }

    private func removeRawFiles(_ relativePaths: [String]) {
        for path in relativePaths {
            try? FileManager.default.removeItem(at: directory.appending(path: path))
        }
    }
}

/// 导出说明，写在导出目录的 `export.json`。
public struct ExportSummary: Codable, Sendable, Equatable {
    public var exportedAt: Date
    public var people: Int
    public var samples: Int
    public var attempts: Int
    public var captureFormatVersion: Int
    public var extractorVersion: Int
}

extension JSONEncoder {
    static var sortedKeys: JSONEncoder {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.sortedKeys]
        return encoder
    }
}
