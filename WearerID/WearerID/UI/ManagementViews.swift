import SwiftUI
import WearerIDCore

// MARK: - 用户详情：改名、样本、合并、删除（设计文档第 6 节）

struct PersonDetailView: View {
    var model: AppModel
    var personID: UUID

    @Environment(\.dismiss) private var dismiss
    @State private var name = ""
    @State private var samples: [SampleRecord] = []
    @State private var mergeTarget: PersonSummary?
    @State private var samplePendingDeletion: SampleRecord?
    @State private var confirmingDelete = false

    var body: some View {
        Group {
            if let summary = model.person(personID) {
                form(summary)
            } else {
                ContentUnavailableView("该用户已不存在", systemImage: "person.slash")
            }
        }
        .task(id: model.totalSamples) {
            samples = model.samples(of: personID)
        }
    }

    private func form(_ summary: PersonSummary) -> some View {
        let person = summary.person
        let others = model.people.filter { $0.id != personID }
        return Form {
            Section("称呼") {
                HStack {
                    TextField("称呼", text: $name)
                    Button("保存") { model.renamePerson(personID, to: name) }
                        .disabled(name.trimmingCharacters(in: .whitespaces).isEmpty || name == person.name)
                }
            }

            Section("信息") {
                LabeledContent("新建于", value: person.createdAt.formatted(date: .abbreviated, time: .shortened))
                LabeledContent("同意", value: consentText(person))
                LabeledContent("已确认样本", value: "\(summary.sampleCount)")
            }

            Section {
                if samples.isEmpty {
                    Text("还没有样本。").foregroundStyle(.secondary)
                }
                ForEach(samples) { sample in
                    SampleRow(sample: sample)
                        .swipeActions {
                            Button("删除", role: .destructive) { samplePendingDeletion = sample }
                        }
                }
            } header: {
                Text("样本")
            } footer: {
                Text("模板只用最近 \(model.matcherConfiguration.templateSampleLimit) 个已确认样本。采得明显不好的样本可以左滑删除。")
            }

            Section {
                Menu("合并到另一个用户…") {
                    ForEach(others) { other in
                        Button(other.person.name) { mergeTarget = other }
                    }
                }
                .disabled(others.isEmpty)
                Button("删除用户和全部样本", role: .destructive) { confirmingDelete = true }
            } footer: {
                Text("系统没认出来、误建了重复用户时，把重复的那个合并到原来的用户里。")
            }
        }
        .navigationTitle(person.name)
        .onAppear { name = person.name }
        .onChange(of: person.name) { name = person.name }
        // 用 presenting: 把对象直接交给按钮（按钮被点时 isPresented 会先变成 false，状态已被清空）
        .confirmationDialog(
            "把「\(person.name)」合并到「\(mergeTarget?.person.name ?? "")」？",
            isPresented: Binding(get: { mergeTarget != nil }, set: { if !$0 { mergeTarget = nil } }),
            titleVisibility: .visible,
            presenting: mergeTarget
        ) { target in
            Button("合并", role: .destructive) {
                model.mergePerson(personID, into: target.id)
                dismiss()
            }
        } message: { target in
            Text("「\(person.name)」的 \(summary.sampleCount) 个样本和识别记录都归到「\(target.person.name)」，然后删除「\(person.name)」。保留「\(target.person.name)」的称呼和同意记录。无法撤销。")
        }
        .confirmationDialog(
            "删除这个样本？",
            isPresented: Binding(get: { samplePendingDeletion != nil },
                                 set: { if !$0 { samplePendingDeletion = nil } }),
            titleVisibility: .visible,
            presenting: samplePendingDeletion
        ) { sample in
            Button("删除样本", role: .destructive) {
                model.deleteSample(sample.id)
            }
        } message: { _ in
            Text("样本的原始帧和对应的识别记录一起删除，无法恢复。")
        }
        .confirmationDialog("删除「\(person.name)」？", isPresented: $confirmingDelete, titleVisibility: .visible) {
            Button("删除用户和全部样本", role: .destructive) {
                model.deletePerson(personID)
                dismiss()
            }
        } message: {
            Text("他的 \(summary.sampleCount) 个样本、原始数据和识别记录会一起删除，无法恢复。撤回同意时也用这个操作。")
        }
    }

    private func consentText(_ person: Person) -> String {
        guard let consentBy = person.consentBy else { return "未记录" }
        let who = consentBy == .wearer ? "本人" : "监护人"
        guard let at = person.consentAt else { return who }
        return "\(who)，\(at.formatted(date: .abbreviated, time: .shortened))"
    }
}

private struct SampleRow: View {
    var sample: SampleRecord

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text(sample.capturedAt.formatted(date: .abbreviated, time: .shortened))
                Spacer()
                if !sample.confirmed {
                    Text("未确认").font(.caption).foregroundStyle(.orange)
                }
            }
            Text(details)
                .font(.footnote)
                .foregroundStyle(.secondary)
                .monospacedDigit()
        }
    }

    private var details: String {
        var parts = [sample.posture == .standing ? "站" : "坐"]
        if let height = sample.headHeight {
            parts.append(String(format: "离地 %.1f cm", height * 100))
        }
        parts.append("有效帧 左 \(sample.leftValidFrames) / 右 \(sample.rightValidFrames)")
        if let mode = sample.deviceMode {
            parts.append(mode == .owner ? "主人模式" : "访客模式")
        }
        return parts.joined(separator: " · ")
    }
}

// MARK: - 识别记录

struct AttemptsView: View {
    var model: AppModel

    var body: some View {
        List {
            if model.recentAttempts.isEmpty {
                Text("还没有识别记录。").foregroundStyle(.secondary)
            }
            ForEach(model.recentAttempts) { attempt in
                AttemptRow(model: model, attempt: attempt)
            }
        }
        .navigationTitle("识别记录（最近 \(model.recentAttempts.count) 次）")
    }
}

private struct AttemptRow: View {
    var model: AppModel
    var attempt: AttemptRecord

    var body: some View {
        HStack(alignment: .top, spacing: 12) {
            outcomeIcon
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text(decisionText).bold()
                    Spacer()
                    Text(attempt.at.formatted(date: .abbreviated, time: .shortened))
                        .foregroundStyle(.secondary)
                }
                Text("确认为：" + (attempt.confirmedPersonID.map { model.name(of: $0) } ?? "未确认"))
                if let d1 = attempt.d1 {
                    Text(attempt.d2.map { String(format: "D1 = %.2f，D2 = %.2f", d1, $0) }
                         ?? String(format: "D1 = %.2f", d1))
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                        .monospacedDigit()
                }
            }
        }
    }

    private var decisionText: String {
        switch attempt.decision {
        case "recognized": "识别为 " + model.name(of: attempt.predictedPersonID)
        case "ambiguous": "不确定"
        case "new": "没认出来"
        default: attempt.decision
        }
    }

    @ViewBuilder
    private var outcomeIcon: some View {
        if let truth = attempt.confirmedPersonID {
            if attempt.decision == "recognized" {
                if attempt.predictedPersonID == truth {
                    Image(systemName: "checkmark.circle.fill").foregroundStyle(.green)
                } else {
                    Image(systemName: "xmark.octagon.fill").foregroundStyle(.red)
                }
            } else {
                Image(systemName: "questionmark.circle.fill").foregroundStyle(.orange)
            }
        } else {
            Image(systemName: "circle.dashed").foregroundStyle(.secondary)
        }
    }
}

// MARK: - 阈值与权重（设计文档 5.2、5.3 节）

struct MatcherSettingsView: View {
    @Bindable var model: AppModel

    var body: some View {
        Form {
            Section {
                stepper("识别阈值 T_accept", value: $model.matcherConfiguration.acceptThreshold,
                        range: 0.5...model.matcherConfiguration.newThreshold)
                stepper("新人阈值 T_new", value: $model.matcherConfiguration.newThreshold,
                        range: model.matcherConfiguration.acceptThreshold...10)
                stepper("差距 M", value: $model.matcherConfiguration.margin, range: 0...5)
            } header: {
                Text("判定")
            } footer: {
                Text("D1 ≤ T_accept 且 D2 − D1 ≥ M → 直接识别；D1 > T_new → 没认出来；其他 → 不确定。同一个人的 D 期望约为 1。这些值要用 P3 的实验数据重新标定。")
            }

            Section {
                ForEach(FeatureGroup.allCases, id: \.self) { group in
                    stepper(GroupDistanceText.name(group), value: weight(group), range: 0...3, step: 0.5)
                }
            } header: {
                Text("组权重")
            } footer: {
                Text("某一组被证实没有区分力时把权重设为 0（例如 ARKit 只做整体缩放时的形状组），否则它会把所有人的距离都拉近。")
            }

            Section {
                Stepper(value: $model.matcherConfiguration.templateSampleLimit, in: 3...30) {
                    LabeledContent("模板样本数", value: "\(model.matcherConfiguration.templateSampleLimit)")
                }
            } footer: {
                Text("每个用户的模板只用最近这么多个已确认样本。")
            }

            Section {
                Button("恢复默认值") { model.resetMatcherConfiguration() }
                    .disabled(model.matcherConfiguration == MatcherConfiguration())
            } footer: {
                Text("每次识别都会把当时的阈值和权重存进识别记录，改了以后旧记录仍可复盘。")
            }
        }
        .navigationTitle("阈值与权重")
    }

    private func stepper(_ title: String, value: Binding<Double>, range: ClosedRange<Double>,
                         step: Double = 0.1) -> some View {
        Stepper(value: value, in: range, step: step) {
            LabeledContent(title, value: String(format: "%.1f", value.wrappedValue))
                .monospacedDigit()
        }
    }

    private func weight(_ group: FeatureGroup) -> Binding<Double> {
        Binding(
            get: { model.matcherConfiguration.weight(group) },
            set: { model.matcherConfiguration.weights[group] = $0 }
        )
    }
}
