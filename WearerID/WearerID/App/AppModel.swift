import Foundation
import Observation
import WearerIDCore

/// App 全局状态：本机存储、用户列表、采集设置和当前采集会话。
/// P1 由操作者在采集前选好"这次戴的是谁"，采到的样本直接带上标注；自动识别在 P2 接入。
@MainActor
@Observable
final class AppModel {
    static let captureSpaceID = "CaptureSpace"

    enum ImmersiveSpaceState {
        case closed
        case inTransition
        case open
    }

    var immersiveSpaceState: ImmersiveSpaceState = .closed

    // 采集设置
    var posture: Posture = .standing
    var deviceMode: DeviceMode = .owner
    /// 这次戴设备的人；nil 表示"未标注"，样本保存为未确认。
    var wearerID: UUID?
    var captureConfiguration = CaptureConfiguration()
    var matcherConfiguration = MatcherConfiguration()

    let capture = CaptureSession()

    private(set) var store: IdentityStore?
    private(set) var people: [PersonSummary] = []
    private(set) var totalSamples = 0
    /// 最近一次保存的样本，用于在面板上提示"已保存"。
    private(set) var lastSaved: SampleRecord?
    var errorMessage: String?

    // 导出
    private(set) var isExporting = false
    private(set) var exportURL: URL?

    init() {
        do {
            store = try IdentityStore(directory: StorageLocation.prepareStoreDirectory())
            refresh()
        } catch {
            errorMessage = "无法打开本机数据库：\(error.localizedDescription)"
        }
    }

    var wearer: PersonSummary? {
        people.first { $0.id == wearerID }
    }

    func refresh() {
        guard let store else { return }
        do {
            people = try store.people()
            totalSamples = try store.samples().count
            if let wearerID, !people.contains(where: { $0.id == wearerID }) {
                self.wearerID = nil
            }
        } catch {
            errorMessage = "读取数据失败：\(error.localizedDescription)"
        }
    }

    // MARK: 用户

    /// 新建用户并设为本次佩戴者。名字留空时用默认名"用户 N"。
    func createPerson(name: String, consentBy: ConsentGiver) {
        guard let store else { return }
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let finalName = trimmed.isEmpty ? "用户 \(people.count + 1)" : trimmed
        do {
            let person = try store.createPerson(name: finalName, consentBy: consentBy)
            refresh()
            wearerID = person.id
        } catch {
            errorMessage = "新建用户失败：\(error.localizedDescription)"
        }
    }

    func deletePerson(_ id: UUID) {
        guard let store else { return }
        do {
            try store.deletePerson(id)
            refresh()
        } catch {
            errorMessage = "删除失败：\(error.localizedDescription)"
        }
    }

    // MARK: 采集

    func beginCapture() {
        lastSaved = nil
        capture.beginCapture(posture: posture, configuration: captureConfiguration)
    }

    /// 保存这次采集。选了佩戴者的样本视为已确认（操作者标注）。
    func saveCapture() {
        guard let store, let output = capture.output else { return }
        do {
            lastSaved = try store.saveSample(
                capture: output.capture,
                features: output.features,
                personID: wearerID,
                deviceMode: deviceMode,
                confirmed: wearerID != nil
            )
            capture.discardResult()
            refresh()
        } catch {
            errorMessage = "保存失败：\(error.localizedDescription)"
        }
    }

    // MARK: 导出

    /// 生成导出用的 zip（数据库快照 + 原始帧 + 说明），完成后 `exportURL` 可用于分享。
    func prepareExport() async {
        guard let store, !isExporting else { return }
        isExporting = true
        exportURL = nil
        defer { isExporting = false }
        do {
            exportURL = try await StorageLocation.makeExportArchive(from: store)
        } catch {
            errorMessage = "导出失败：\(error.localizedDescription)"
        }
    }
}
