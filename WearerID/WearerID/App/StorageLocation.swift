import Foundation
import WearerIDCore

/// 存储位置、文件保护和导出打包（设计文档 7.2 节）。
enum StorageLocation {
    /// `Application Support/WearerID/`，开启完全文件保护：目录里新建的文件继承这个保护级别。
    static func prepareStoreDirectory() throws -> URL {
        let fileManager = FileManager.default
        let directory = URL.applicationSupportDirectory.appending(path: "WearerID", directoryHint: .isDirectory)
        try fileManager.createDirectory(at: directory, withIntermediateDirectories: true)
        try fileManager.setAttributes([.protectionKey: FileProtectionType.complete],
                                      ofItemAtPath: directory.path(percentEncoded: false))
        var values = URLResourceValues()
        values.isExcludedFromBackup = true
        var mutable = directory
        try mutable.setResourceValues(values)
        return directory
    }

    /// 导出快照到临时目录，再用系统的文件协调器打成 zip（`.forUploading` 会自动压缩目录）。
    /// 返回的 zip 放在临时目录，文件名带导出时间。
    static func makeExportArchive(from store: IdentityStore) async throws -> URL {
        try await Task.detached(priority: .userInitiated) {
            let fileManager = FileManager.default
            let stamp = Date().formatted(.iso8601.year().month().day().time(includingFractionalSeconds: false)
                .dateSeparator(.dash).timeSeparator(.omitted).dateTimeSeparator(.standard))
            let name = "WearerID-\(stamp)"
            let workDirectory = fileManager.temporaryDirectory.appending(path: "WearerIDExport", directoryHint: .isDirectory)
            try? fileManager.removeItem(at: workDirectory)
            let snapshot = workDirectory.appending(path: name, directoryHint: .isDirectory)
            _ = try store.exportSnapshot(to: snapshot)

            let archive = workDirectory.appending(path: "\(name).zip")
            var coordinationError: NSError?
            var copyError: Error?
            NSFileCoordinator().coordinate(readingItemAt: snapshot, options: .forUploading,
                                           error: &coordinationError) { zipURL in
                do {
                    try fileManager.copyItem(at: zipURL, to: archive)
                } catch {
                    copyError = error
                }
            }
            if let error = coordinationError ?? copyError { throw error }
            try? fileManager.removeItem(at: snapshot)
            return archive
        }.value
    }
}
