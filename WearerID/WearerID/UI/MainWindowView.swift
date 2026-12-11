import SwiftUI
import WearerIDCore

/// 主窗口（设计文档第 9 节）：模式（识别 / 标注采集）、姿势和设备模式；
/// 用户列表与管理（改名、合并、删除）；识别记录与统计；阈值设置；导出数据。
struct MainWindowView: View {
    @Bindable var model: AppModel
    @Environment(\.openImmersiveSpace) private var openImmersiveSpace
    @Environment(\.dismissImmersiveSpace) private var dismissImmersiveSpace

    @State private var showingNewPerson = false
    @State private var personPendingDeletion: PersonSummary?

    var body: some View {
        NavigationStack {
            Form {
                modeSection
                captureSection
                peopleSection
                recordsSection
                dataSection
            }
            .navigationTitle("WearerID")
        }
        .sheet(isPresented: $showingNewPerson) {
            NewPersonSheet { name, consentBy in
                model.createPersonForLabeling(name: name, consentBy: consentBy)
            }
        }
        // 用 presenting: 把要删的人直接交给按钮。按钮被点时对话框会先把 isPresented 置为 false，
        // 如果按钮再去读 personPendingDeletion，读到的已经是 nil，删除就不会发生。
        .confirmationDialog(
            "删除「\(personPendingDeletion?.person.name ?? "")」？",
            isPresented: Binding(get: { personPendingDeletion != nil },
                                 set: { if !$0 { personPendingDeletion = nil } }),
            titleVisibility: .visible,
            presenting: personPendingDeletion
        ) { summary in
            Button("删除用户和全部样本", role: .destructive) {
                model.deletePerson(summary.id)
            }
        } message: { summary in
            Text("他的 \(summary.sampleCount) 个样本、原始数据和识别记录会一起删除，无法恢复。")
        }
        .alert("出错了", isPresented: Binding(get: { model.errorMessage != nil },
                                            set: { if !$0 { model.errorMessage = nil } })) {
            Button("好") { model.errorMessage = nil }
        } message: {
            Text(model.errorMessage ?? "")
        }
    }

    // MARK: 区块

    private var modeSection: some View {
        Section {
            LabeledContent("模式") {
                Picker("模式", selection: $model.mode) {
                    Text("识别").tag(AppModel.CaptureMode.recognize)
                    Text("标注采集").tag(AppModel.CaptureMode.label)
                }
                .pickerStyle(.segmented)
                .labelsHidden()
                .frame(maxWidth: 240)
            }
            if model.mode == .label {
                Picker("这次戴设备的人", selection: $model.wearerID) {
                    Text("未标注").tag(UUID?.none)
                    ForEach(model.people) { summary in
                        Text(summary.person.name).tag(UUID?.some(summary.id))
                    }
                }
                Button("新建用户…") { showingNewPerson = true }
            }
            // 分段选择器在 Form 里不显示自己的标题，所以用 LabeledContent 补上
            LabeledContent("姿势") {
                Picker("姿势", selection: $model.posture) {
                    Text("站着").tag(Posture.standing)
                    Text("坐着").tag(Posture.seated)
                }
                .pickerStyle(.segmented)
                .labelsHidden()
                .frame(maxWidth: 240)
            }
            LabeledContent("设备模式") {
                Picker("设备模式", selection: $model.deviceMode) {
                    Text("主人").tag(DeviceMode.owner)
                    Text("访客").tag(DeviceMode.guest)
                }
                .pickerStyle(.segmented)
                .labelsHidden()
                .frame(maxWidth: 240)
            }
        } header: {
            Text("采集设置")
        } footer: {
            if model.mode == .recognize {
                Text("采完自动和已注册用户比较，由操作者确认或纠正；确认后的样本进入该用户的模板。")
            } else {
                Text("事先选好这次戴设备的人，样本直接算作已确认；选「未标注」的样本不会进入模板。")
            }
        }
    }

    private var captureSection: some View {
        Section("采集") {
            Button(model.immersiveSpaceState == .open ? "结束采集" : "打开采集空间") {
                Task { await toggleCaptureSpace() }
            }
            .disabled(model.immersiveSpaceState == .inTransition)
            Toggle("调试骨架", isOn: Binding(get: { model.capture.showDebugSkeleton },
                                         set: { model.capture.showDebugSkeleton = $0 }))
        }
    }

    private var peopleSection: some View {
        Section("用户（\(model.people.count)）") {
            if model.people.isEmpty {
                Text("还没有用户。").foregroundStyle(.secondary)
            }
            ForEach(model.people) { summary in
                NavigationLink {
                    PersonDetailView(model: model, personID: summary.id)
                } label: {
                    HStack {
                        VStack(alignment: .leading) {
                            Text(summary.person.name)
                            if let last = summary.lastCapturedAt {
                                Text("最近采集 \(last.formatted(date: .abbreviated, time: .shortened))")
                                    .font(.footnote).foregroundStyle(.secondary)
                            }
                        }
                        Spacer()
                        Text("\(summary.sampleCount) 个样本").foregroundStyle(.secondary)
                    }
                }
                .swipeActions {
                    Button("删除", role: .destructive) { personPendingDeletion = summary }
                }
            }
        }
    }

    private var recordsSection: some View {
        Section {
            let stats = model.stats
            LabeledContent("识别次数", value: "\(stats.attempts)（已确认 \(stats.confirmed)）")
            if stats.confirmed > 0 {
                LabeledContent("直接认对", value: Self.percent(stats.recognizedCorrect, of: stats.confirmed))
                LabeledContent("认错人", value: "\(stats.falseAccepts) 次")
                    .foregroundStyle(stats.falseAccepts > 0 ? .red : .primary)
                LabeledContent("不确定", value: Self.percent(stats.ambiguous, of: stats.confirmed))
                LabeledContent("没认出来的老用户", value: "\(stats.newButExisting) 次")
            }
            NavigationLink("识别记录") { AttemptsView(model: model) }
            NavigationLink("阈值与权重") { MatcherSettingsView(model: model) }
        } header: {
            Text("识别记录与统计")
        } footer: {
            Text("比例以已确认真实身份的识别为分母。「认错人」是最需要避免的错误，宁可多出「不确定」。")
        }
    }

    static func percent(_ part: Int, of total: Int) -> String {
        guard total > 0 else { return "—" }
        return String(format: "%d 次（%.0f%%）", part, Double(part) / Double(total) * 100)
    }

    private var dataSection: some View {
        Section {
            LabeledContent("样本总数", value: "\(model.totalSamples)")
            Button(model.isExporting ? "正在打包…" : "生成导出文件") {
                Task { await model.prepareExport() }
            }
            .disabled(model.isExporting)
            if let url = model.exportURL {
                ShareLink(item: url) {
                    Label("分享 \(url.lastPathComponent)", systemImage: "square.and.arrow.up")
                }
            }
        } header: {
            Text("数据")
        } footer: {
            Text("导出数据库和原始帧，通过隔空投送传到 Mac。数据含生物特征，放在 WearerID/Data/ 下，不要提交到仓库。")
        }
    }

    private func toggleCaptureSpace() async {
        switch model.immersiveSpaceState {
        case .open:
            model.immersiveSpaceState = .inTransition
            await dismissImmersiveSpace()
            // 状态在 CaptureImmersiveView.onDisappear 里改回 .closed
        case .closed:
            model.immersiveSpaceState = .inTransition
            switch await openImmersiveSpace(id: AppModel.captureSpaceID) {
            case .opened:
                break // 状态在 CaptureImmersiveView 里改成 .open
            case .userCancelled, .error:
                model.immersiveSpaceState = .closed
            @unknown default:
                model.immersiveSpaceState = .closed
            }
        case .inTransition:
            break
        }
    }
}

/// 新建用户：称呼可以先留空用默认名；必须先确认已取得同意（设计文档 7.2 节）。
struct NewPersonSheet: View {
    var onCreate: (String, ConsentGiver) -> Void
    @Environment(\.dismiss) private var dismiss
    @State private var name = ""
    @State private var consentBy: ConsentGiver = .wearer
    @State private var consented = false

    var body: some View {
        NavigationStack {
            Form {
                TextField("称呼（可以先留空）", text: $name)
                Section {
                    Picker("同意人", selection: $consentBy) {
                        Text("本人").tag(ConsentGiver.wearer)
                        Text("监护人").tag(ConsentGiver.guardian)
                    }
                    .pickerStyle(.segmented)
                    Toggle("已告知并取得同意", isOn: $consented)
                } footer: {
                    Text("手部骨骼尺寸和身高属于生物特征，只保存在这台设备上，用于识别佩戴者。删除用户时一并删除。")
                }
            }
            .navigationTitle("新建用户")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("取消") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("新建") {
                        onCreate(name, consentBy)
                        dismiss()
                    }
                    .disabled(!consented)
                }
            }
        }
        .frame(minWidth: 480, minHeight: 360)
    }
}
