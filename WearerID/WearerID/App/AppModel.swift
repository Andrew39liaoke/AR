import Foundation
import Observation
import WearerIDCore

/// App 全局状态：本机存储、用户列表、采集设置、当前采集会话和识别流程。
///
/// 两种模式（设计文档第 2、12 节）：
/// - **识别**（默认）：采完自动和已注册用户比较，给出识别 / 不确定 / 没认出来，由操作者确认或纠正。
/// - **标注采集**（P1）：操作者事先选好"这次戴的是谁"，样本直接带上标注保存，用于建库和实验。
@MainActor
@Observable
final class AppModel {
    static let captureSpaceID = "CaptureSpace"
    private static let matcherConfigurationKey = "matcherConfiguration"

    enum ImmersiveSpaceState {
        case closed
        case inTransition
        case open
    }

    enum CaptureMode: Hashable {
        case recognize
        case label
    }

    /// 正在进行的这次采集是为了什么。
    enum CaptureIntent: Equatable {
        case recognize
        /// 标注采集；nil 表示"未标注"。
        case label(UUID?)
    }

    /// 刚确认完的结果，显示在面板上。
    struct Confirmation: Equatable {
        var personID: UUID
        /// 系统直接识别对了为 true，认错了为 false，没有直接识别（不确定 / 没认出来）为 nil。
        var systemWasRight: Bool?
        var isNewPerson: Bool
    }

    var immersiveSpaceState: ImmersiveSpaceState = .closed

    // 采集设置
    var mode: CaptureMode = .recognize
    var posture: Posture = .standing
    var deviceMode: DeviceMode = .owner
    /// 标注采集时这次戴设备的人；nil 表示"未标注"，样本保存为未确认。
    var wearerID: UUID?
    var captureConfiguration = CaptureConfiguration()
    var matcherConfiguration: MatcherConfiguration {
        didSet { saveMatcherConfiguration() }
    }

    let capture = CaptureSession()
    private(set) var activeIntent: CaptureIntent = .recognize

    private(set) var store: IdentityStore?
    private(set) var people: [PersonSummary] = []
    private(set) var totalSamples = 0
    private(set) var stats = RecognitionStats()
    private(set) var recentAttempts: [AttemptRecord] = []

    /// 标注采集最近一次保存的样本，用于在面板上提示"已保存"。
    private(set) var lastSaved: SampleRecord?
    /// 识别完、等操作者确认的这一次。
    private(set) var pending: PendingRecognition?
    /// 刚确认完的结果。
    private(set) var confirmation: Confirmation?
    var errorMessage: String?

    // 导出
    private(set) var isExporting = false
    private(set) var exportURL: URL?

    init() {
        matcherConfiguration = Self.loadMatcherConfiguration()
        do {
            store = try IdentityStore(directory: StorageLocation.prepareStoreDirectory())
            refresh()
        } catch {
            errorMessage = "无法打开本机数据库：\(error.localizedDescription)"
        }
        capture.onFinished = { [weak self] output in
            self?.captureFinished(output)
        }
    }

    // MARK: 查询

    var wearer: PersonSummary? {
        people.first { $0.id == wearerID }
    }

    func person(_ id: UUID?) -> PersonSummary? {
        guard let id else { return nil }
        return people.first { $0.id == id }
    }

    func name(of id: UUID?) -> String {
        guard let id else { return "—" }
        return person(id)?.person.name ?? "已删除的用户"
    }

    func refresh() {
        guard let store else { return }
        do {
            people = try store.people()
            totalSamples = try store.samples().count
            stats = try store.recognitionStats()
            recentAttempts = try store.attempts(limit: 50)
            if let wearerID, !people.contains(where: { $0.id == wearerID }) {
                self.wearerID = nil
            }
        } catch {
            errorMessage = "读取数据失败：\(error.localizedDescription)"
        }
    }

    // MARK: 用户管理（设计文档第 6 节）

    /// 新建用户。名字留空时用默认名"用户 N"。
    @discardableResult
    func createPerson(name: String, consentBy: ConsentGiver) -> Person? {
        guard let store else { return nil }
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let finalName = trimmed.isEmpty ? defaultName() : trimmed
        do {
            let person = try store.createPerson(name: finalName, consentBy: consentBy)
            refresh()
            return person
        } catch {
            errorMessage = "新建用户失败：\(error.localizedDescription)"
            return nil
        }
    }

    /// 新建用户并设为标注采集的佩戴者。
    func createPersonForLabeling(name: String, consentBy: ConsentGiver) {
        if let person = createPerson(name: name, consentBy: consentBy) {
            wearerID = person.id
        }
    }

    func renamePerson(_ id: UUID, to name: String) {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        guard let store, !trimmed.isEmpty else { return }
        do {
            try store.renamePerson(id, to: trimmed)
            refresh()
        } catch {
            errorMessage = "改名失败：\(error.localizedDescription)"
        }
    }

    /// 把 `sourceID` 并进 `targetID`（误建了重复用户时）。
    func mergePerson(_ sourceID: UUID, into targetID: UUID) {
        guard let store else { return }
        do {
            try store.mergePerson(sourceID, into: targetID)
            if wearerID == sourceID { wearerID = targetID }
            refresh()
        } catch {
            errorMessage = "合并失败：\(error.localizedDescription)"
        }
    }

    func deletePerson(_ id: UUID) {
        guard let store else { return }
        do {
            try store.deletePerson(id)
            if confirmation?.personID == id { confirmation = nil }
            refresh()
        } catch {
            errorMessage = "删除失败：\(error.localizedDescription)"
        }
    }

    func samples(of personID: UUID) -> [SampleRecord] {
        (try? store?.samples(personID: personID)) ?? []
    }

    func deleteSample(_ id: UUID) {
        guard let store else { return }
        do {
            try store.deleteSample(id)
            refresh()
        } catch {
            errorMessage = "删除样本失败：\(error.localizedDescription)"
        }
    }

    private func defaultName() -> String {
        let names = Set(people.map(\.person.name))
        var n = people.count + 1
        while names.contains("用户 \(n)") { n += 1 }
        return "用户 \(n)"
    }

    // MARK: 采集

    /// 面板上的"开始"：按主窗口选的模式开始。
    func beginCapture() {
        switch mode {
        case .recognize: begin(.recognize)
        case .label: begin(.label(wearerID))
        }
    }

    /// 确认后识别下一位。
    func beginRecognition() {
        begin(.recognize)
    }

    /// 确认后不摘设备再采一个样本，直接归到这个人名下（设计文档第 6 节"新建后建议马上再采一次"）。
    func beginEnrollment(for personID: UUID) {
        begin(.label(personID))
    }

    /// [重来]：按这次的目的（识别 / 给某人补样本）再采一次。
    func retry() {
        begin(activeIntent)
    }

    private func begin(_ intent: CaptureIntent) {
        discardPending()
        lastSaved = nil
        confirmation = nil
        activeIntent = intent
        capture.beginCapture(posture: posture, configuration: captureConfiguration)
    }

    private func captureFinished(_ output: CaptureOutput) {
        guard activeIntent == .recognize, let store else { return }
        do {
            pending = try store.recognize(capture: output.capture, features: output.features,
                                          deviceMode: deviceMode, configuration: matcherConfiguration)
            refresh()
        } catch {
            errorMessage = "识别失败：\(error.localizedDescription)"
        }
    }

    /// 标注采集：保存这次采集。选了佩戴者的样本视为已确认（操作者标注）。
    func saveLabeledCapture() {
        guard let store, let output = capture.output, case .label(let personID) = activeIntent else { return }
        do {
            lastSaved = try store.saveSample(
                capture: output.capture,
                features: output.features,
                personID: personID,
                deviceMode: deviceMode,
                confirmed: personID != nil
            )
            capture.discardResult()
            refresh()
        } catch {
            errorMessage = "保存失败：\(error.localizedDescription)"
        }
    }

    // MARK: 识别结果的确认与纠正

    /// [是我]、从候选里选、纠正为某个已有用户。
    func confirm(_ personID: UUID, isNewPerson: Bool = false) {
        guard let store, let pending else { return }
        do {
            try store.confirmAttempt(pending.attempt.id, personID: personID)
            let systemWasRight: Bool? = if case .recognized(let predicted) = pending.result.decision {
                predicted == personID
            } else {
                nil
            }
            confirmation = Confirmation(personID: personID, systemWasRight: systemWasRight, isNewPerson: isNewPerson)
            self.pending = nil
            capture.discardResult()
            refresh()
        } catch {
            errorMessage = "确认失败：\(error.localizedDescription)"
        }
    }

    /// [新建用户] / [都不是，新建]：新建并把这次样本归给他。
    func confirmAsNewPerson(name: String, consentBy: ConsentGiver) {
        guard let person = createPerson(name: name, consentBy: consentBy) else { return }
        confirm(person.id, isNewPerson: true)
    }

    /// 放弃这次识别：样本和识别记录都删掉。
    func discardPending() {
        guard let pending else { return }
        self.pending = nil
        do {
            try store?.discardRecognition(pending)
            refresh()
        } catch {
            errorMessage = "放弃失败：\(error.localizedDescription)"
        }
    }

    /// 放弃当前结果（识别的或标注采集的），回到等待开始。
    func discardResult() {
        discardPending()
        capture.discardResult()
    }

    /// 关闭沉浸空间时：没确认的识别不留下来，避免记录里堆积没有真实身份的尝试。
    func captureSpaceClosed() {
        discardPending()
        confirmation = nil
        lastSaved = nil
    }

    // MARK: 阈值与权重

    func resetMatcherConfiguration() {
        matcherConfiguration = MatcherConfiguration()
    }

    private static func loadMatcherConfiguration() -> MatcherConfiguration {
        guard let data = UserDefaults.standard.data(forKey: matcherConfigurationKey),
              let configuration = try? JSONDecoder().decode(MatcherConfiguration.self, from: data) else {
            return MatcherConfiguration()
        }
        return configuration
    }

    private func saveMatcherConfiguration() {
        if let data = try? JSONEncoder().encode(matcherConfiguration) {
            UserDefaults.standard.set(data, forKey: Self.matcherConfigurationKey)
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
