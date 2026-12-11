import SwiftUI
import WearerIDCore

/// 识别结果卡片（设计文档第 2 节）：
/// - 识别为某人 → [是我] [不是我]
/// - 不确定 → 前三名候选 + [都不是，新建]
/// - 没认出来 → [新建用户]（已有用户时还可以选"其实是…"）
/// 选错了可以纠正：[不是我] / [其他人…] 打开全部用户列表。
struct RecognitionCard: View {
    var model: AppModel
    var pending: PendingRecognition

    private enum Step: Equatable {
        case result
        case choosePerson
        case newPerson
    }

    @State private var step: Step = .result
    @State private var newName = ""
    @State private var consentBy: ConsentGiver = .wearer
    @State private var consented = false

    var body: some View {
        VStack(spacing: 16) {
            switch step {
            case .result: resultView
            case .choosePerson: choosePersonView
            case .newPerson: newPersonView
            }
        }
        .frame(maxWidth: .infinity)
        .onChange(of: pending.attempt.id) {
            step = .result
            newName = ""
            consented = false
        }
    }

    // MARK: 结果

    @ViewBuilder
    private var resultView: some View {
        switch pending.result.decision {
        case .recognized(let id):
            Text("识别为")
                .foregroundStyle(.secondary)
            Text(model.name(of: id))
                .font(.system(size: 44, weight: .bold))
            distanceSummary
            HStack(spacing: 16) {
                Button("是我") { model.confirm(id) }
                    .buttonStyle(.borderedProminent)
                    .controlSize(.large)
                Button("不是我") { step = .choosePerson }
                    .controlSize(.large)
            }

        case .ambiguous:
            Text("是哪一位？")
                .font(.title.bold())
            distanceSummary
            VStack(spacing: 10) {
                ForEach(pending.result.candidates, id: \.personID) { candidate in
                    CandidateButton(name: model.name(of: candidate.personID), candidate: candidate) {
                        model.confirm(candidate.personID)
                    }
                }
            }
            HStack(spacing: 16) {
                Button("都不是，新建") { step = .newPerson }
                if model.people.count > pending.result.candidates.count {
                    Button("其他人…") { step = .choosePerson }
                }
            }

        case .new:
            Text(model.people.isEmpty ? "还没有用户" : "没认出来")
                .font(.title.bold())
            if !model.people.isEmpty {
                distanceSummary
            }
            HStack(spacing: 16) {
                Button("新建用户") { step = .newPerson }
                    .buttonStyle(.borderedProminent)
                    .controlSize(.large)
                if !model.people.isEmpty {
                    Button("其实是已有用户…") { step = .choosePerson }
                }
            }
        }

        Divider()
        HStack(spacing: 16) {
            Button("重来") { model.retry() }
            Button("放弃", role: .destructive) { model.discardResult() }
        }
        .controlSize(.small)
    }

    /// 第一、二名的距离，以及第一名各组的距离。同一个人期望 D ≈ 1。
    @ViewBuilder
    private var distanceSummary: some View {
        let configuration = model.matcherConfiguration
        if let d1 = pending.result.d1 {
            VStack(spacing: 4) {
                Text(pending.result.d2.map { String(format: "D1 = %.2f，D2 = %.2f", d1, $0) }
                     ?? String(format: "D1 = %.2f", d1))
                    .monospacedDigit()
                if let first = pending.result.ranked.first {
                    Text(GroupDistanceText.text(first.distance))
                        .font(.footnote)
                        .monospacedDigit()
                }
                Text(String(format: "阈值：识别 ≤ %.1f，差距 ≥ %.1f，新人 > %.1f",
                            configuration.acceptThreshold, configuration.margin, configuration.newThreshold))
                    .font(.caption)
                    .foregroundStyle(.tertiary)
            }
            .foregroundStyle(.secondary)
        }
    }

    // MARK: 纠正：从全部用户里选

    private var choosePersonView: some View {
        VStack(spacing: 12) {
            Text("这次戴设备的是谁？")
                .font(.title2.bold())
            ScrollView {
                VStack(spacing: 8) {
                    ForEach(orderedPeople, id: \.id) { summary in
                        let candidate = pending.result.ranked.first { $0.personID == summary.id }
                        Button {
                            model.confirm(summary.id)
                        } label: {
                            HStack {
                                Text(summary.person.name)
                                Spacer()
                                if let candidate {
                                    Text(String(format: "D = %.2f", candidate.distance.total))
                                        .monospacedDigit()
                                        .foregroundStyle(.secondary)
                                } else {
                                    Text("没有样本").foregroundStyle(.secondary)
                                }
                            }
                            .frame(maxWidth: .infinity)
                        }
                    }
                }
            }
            .frame(maxHeight: 280)
            HStack(spacing: 16) {
                Button("新建用户") { step = .newPerson }
                Button("返回") { step = .result }
            }
        }
    }

    /// 按距离从近到远，没有样本（无法比较）的排在最后。
    private var orderedPeople: [PersonSummary] {
        let rank = Dictionary(uniqueKeysWithValues: pending.result.ranked.enumerated().map { ($1.personID, $0) })
        return model.people.sorted {
            (rank[$0.id] ?? Int.max, $0.person.name) < (rank[$1.id] ?? Int.max, $1.person.name)
        }
    }

    // MARK: 新建

    private var newPersonView: some View {
        VStack(alignment: .leading, spacing: 14) {
            Text("新建用户")
                .font(.title2.bold())
            TextField("称呼（可以先留空）", text: $newName)
                .textFieldStyle(.roundedBorder)
            Picker("同意人", selection: $consentBy) {
                Text("本人").tag(ConsentGiver.wearer)
                Text("监护人").tag(ConsentGiver.guardian)
            }
            .pickerStyle(.segmented)
            Toggle("已告知并取得同意", isOn: $consented)
            Text("手部骨骼尺寸和身高属于生物特征，只保存在这台设备上，用于识别佩戴者。删除用户时一并删除。")
                .font(.footnote)
                .foregroundStyle(.secondary)
            HStack(spacing: 16) {
                Button("新建并确认") { model.confirmAsNewPerson(name: newName, consentBy: consentBy) }
                    .buttonStyle(.borderedProminent)
                    .disabled(!consented)
                Button("返回") { step = .result }
            }
        }
    }
}

/// 不确定时的候选按钮：称呼 + 距离。
private struct CandidateButton: View {
    var name: String
    var candidate: MatchCandidate
    var action: () -> Void

    var body: some View {
        Button(action: action) {
            HStack {
                Text(name).font(.title3)
                Spacer()
                VStack(alignment: .trailing) {
                    Text(String(format: "D = %.2f", candidate.distance.total))
                    Text(GroupDistanceText.text(candidate.distance))
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
                .monospacedDigit()
            }
            .frame(maxWidth: .infinity)
        }
    }
}

enum GroupDistanceText {
    static func name(_ group: FeatureGroup) -> String {
        switch group {
        case .size: "尺寸"
        case .shape: "形状"
        case .height: "身高"
        }
    }

    /// 例："尺寸 0.8  形状 1.1  身高 0.4"
    static func text(_ distance: DistanceBreakdown) -> String {
        distance.groups.sorted { $0.key < $1.key }
            .map { String(format: "%@ %.1f", name($0.key), $0.value) }
            .joined(separator: "  ")
    }

    static func text(_ groups: [String: Double]) -> String {
        FeatureGroup.allCases.compactMap { group in
            groups[group.rawValue].map { String(format: "%@ %.1f", name(group), $0) }
        }
        .joined(separator: "  ")
    }
}

/// 确认之后：告诉操作者结果，建议新用户马上补一个样本。
struct ConfirmationView: View {
    var model: AppModel
    var confirmation: AppModel.Confirmation

    var body: some View {
        let summary = model.person(confirmation.personID)
        VStack(spacing: 14) {
            Label("已确认：\(model.name(of: confirmation.personID))", systemImage: "checkmark.circle.fill")
                .font(.title2.bold())
                .foregroundStyle(.green)
            switch confirmation.systemWasRight {
            case .some(true):
                Text("系统直接认对了。")
            case .some(false):
                Text("系统认错了人，已按你的选择纠正，并记进识别记录。")
                    .foregroundStyle(.orange)
            case .none:
                EmptyView()
            }
            if let summary {
                Text("模板里现在有 \(summary.sampleCount) 个样本（只用最近 \(model.matcherConfiguration.templateSampleLimit) 个）。")
                    .foregroundStyle(.secondary)
            }
            if confirmation.isNewPerson || (summary?.sampleCount ?? 0) < 3 {
                Text("样本还少，建议不摘设备再补采一次。")
                    .font(.footnote)
                    .foregroundStyle(.secondary)
            }
            // 新用户优先补采样本；老用户优先识别下一位
            HStack(spacing: 16) {
                if confirmation.isNewPerson {
                    Button("补采一个样本") { model.beginEnrollment(for: confirmation.personID) }
                        .buttonStyle(.borderedProminent)
                    Button("识别下一位") { model.beginRecognition() }
                } else {
                    Button("识别下一位") { model.beginRecognition() }
                        .buttonStyle(.borderedProminent)
                    Button("补采一个样本") { model.beginEnrollment(for: confirmation.personID) }
                }
            }
        }
    }
}
