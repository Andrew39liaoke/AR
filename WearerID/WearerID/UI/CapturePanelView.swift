import SwiftUI
import WearerIDCore

/// 沉浸空间里视线前方的提示面板：当前步骤、倒计时、每只手的进度环，以及采完后的结果卡片。
struct CapturePanelView: View {
    var model: AppModel
    private var capture: CaptureSession { model.capture }

    var body: some View {
        VStack(spacing: 20) {
            header
            content
        }
        .frame(width: 560)
        .padding(32)
        .glassBackgroundEffect()
    }

    private var header: some View {
        HStack {
            Text(title)
                .font(.title2.bold())
            Spacer()
            Text(model.posture == .standing ? "站着" : "坐着")
            Text(model.deviceMode == .owner ? "主人模式" : "访客模式")
        }
        .foregroundStyle(.secondary)
    }

    /// 识别时显示"识别"；标注采集时显示这次标注的人。
    private var title: String {
        let labelTarget: UUID?? = switch capture.phase {
        case .ready, .stopped:
            model.mode == .label ? .some(model.wearerID) : nil
        default:
            if case .label(let id) = model.activeIntent { .some(id) } else { nil }
        }
        guard let labelTarget else { return "识别" }
        return labelTarget.map { "标注：" + model.name(of: $0) } ?? "未标注"
    }

    @ViewBuilder
    private var content: some View {
        switch capture.phase {
        case .stopped:
            ProgressView("正在启动手部追踪…")

        case .ready:
            if let confirmation = model.confirmation {
                ConfirmationView(model: model, confirmation: confirmation)
            } else {
                if model.lastSaved != nil {
                    Label("已保存。可以不摘设备再采一次。", systemImage: "checkmark.circle.fill")
                        .foregroundStyle(.green)
                }
                Text("护工退开后，点「开始」。先站直测身高，再把双手举到胸前。")
                    .multilineTextAlignment(.center)
                Button(model.mode == .recognize ? "开始识别" : "开始采集") { model.beginCapture() }
                    .buttonStyle(.borderedProminent)
                    .controlSize(.large)
            }

        case .preparing(let seconds):
            Text("请站直，看向前方")
                .font(.title)
            Text("\(seconds)")
                .font(.system(size: 96, weight: .bold, design: .rounded))
                .monospacedDigit()

        case .measuringHeight(let progress):
            Text("保持不动，正在测身高")
                .font(.title)
            ProgressView(value: progress)

        case .capturingHands(let seconds):
            Text("两只手张开，手指自然伸直，手背朝向自己，举到胸前，保持不动。")
                .font(.title3)
                .multilineTextAlignment(.center)
            HStack(spacing: 48) {
                ForEach(Chirality.allCases, id: \.self) { chirality in
                    HandProgressRing(
                        title: chirality.displayName,
                        value: capture.validFrames[chirality] ?? 0,
                        target: model.captureConfiguration.targetFramesPerHand
                    )
                }
            }
            Text("还剩 \(seconds) 秒")
                .foregroundStyle(.secondary)
                .monospacedDigit()

        case .finished:
            if model.activeIntent == .recognize {
                if let pending = model.pending {
                    RecognitionCard(model: model, pending: pending)
                } else {
                    // 识别出错（错误信息在主窗口弹出）；仍然显示采集结果，方便判断是不是采集本身的问题
                    if let output = capture.output { CaptureResultCard(output: output) }
                    Label("没能完成识别", systemImage: "exclamationmark.triangle.fill")
                        .foregroundStyle(.orange)
                    HStack(spacing: 16) {
                        Button("重来") { model.retry() }
                        Button("放弃", role: .destructive) { model.discardResult() }
                    }
                }
            } else {
                if let output = capture.output {
                    CaptureResultCard(output: output)
                }
                HStack(spacing: 16) {
                    Button("保存") { model.saveLabeledCapture() }
                        .buttonStyle(.borderedProminent)
                    Button("重来") { model.retry() }
                    Button("放弃", role: .destructive) { model.discardResult() }
                }
            }

        case .failed(let message):
            Label(message, systemImage: "exclamationmark.triangle.fill")
                .foregroundStyle(.orange)
                .multilineTextAlignment(.center)
            Button("重试") {
                if capture.isRunning {
                    model.retry()
                } else {
                    Task { await capture.restart() }
                }
            }
        }
    }
}

/// 一只手的进度环：已采有效帧 / 目标帧数。
struct HandProgressRing: View {
    var title: String
    var value: Int
    var target: Int

    var body: some View {
        let fraction = min(1, Double(value) / Double(max(target, 1)))
        VStack {
            ZStack {
                Circle().stroke(.quaternary, lineWidth: 10)
                Circle()
                    .trim(from: 0, to: fraction)
                    .stroke(fraction >= 1 ? Color.green : Color.accentColor,
                            style: StrokeStyle(lineWidth: 10, lineCap: .round))
                    .rotationEffect(.degrees(-90))
                Text("\(min(value, target))")
                    .font(.title2.monospacedDigit())
            }
            .frame(width: 96, height: 96)
            Text(title)
        }
    }
}

/// 采集结果：身高和每只手的尺寸特征，以及没通过有效帧条件的主要原因。
/// 设计文档 10.1 节的"两人手掌宽是否不同"可以直接在这里看。
struct CaptureResultCard: View {
    var output: CaptureOutput

    var body: some View {
        VStack(alignment: .leading, spacing: 12) {
            if let height = output.features.height {
                Text(String(format: "离地高度 %.1f cm（IQR %.1f cm，%d 帧）",
                            height.median * 100, height.iqr * 100, height.validFrames))
                ForEach(height.warnings, id: \.self) { warning in
                    Label(warning, systemImage: "exclamationmark.triangle").foregroundStyle(.orange)
                }
            } else {
                Label("没测到身高（头部在动或低头）", systemImage: "exclamationmark.triangle")
                    .foregroundStyle(.orange)
            }

            if case .timedOut(let hands) = output.status, hands.count < 2 {
                Label("超时，只采到了\(hands.map(\.displayName).joined(separator: "、"))",
                      systemImage: "clock").foregroundStyle(.orange)
            }

            Grid(alignment: .leading, horizontalSpacing: 24, verticalSpacing: 6) {
                GridRow {
                    Text("")
                    Text("有效帧")
                    Text("手掌宽")
                    Text("手掌长")
                    Text("手长")
                }
                .foregroundStyle(.secondary)
                ForEach(Chirality.allCases, id: \.self) { chirality in
                    GridRow {
                        Text(chirality.displayName)
                        if let hand = output.features.hand(chirality) {
                            Text("\(hand.validFrames)")
                            Text(Self.millimeters(hand.size["palmWidth"]))
                            Text(Self.millimeters(hand.size["palmLength"]))
                            Text(Self.millimeters(hand.size["handLength"]))
                        } else {
                            Text("0")
                            Text("—")
                            Text("—")
                            Text("—")
                        }
                    }
                    .monospacedDigit()
                }
            }

            let reasons = topRejections
            if !reasons.isEmpty {
                Text("被剔除的帧：" + reasons.map { "\($0.key.displayName) \($0.value)" }.joined(separator: "，"))
                    .font(.footnote)
                    .foregroundStyle(.secondary)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    private var topRejections: [(key: HandFrameRejection, value: Int)] {
        var total: [HandFrameRejection: Int] = [:]
        for counts in output.rejections.values {
            for (reason, count) in counts where reason != .noPreviousFrame {
                total[reason, default: 0] += count
            }
        }
        return total.sorted { $0.value > $1.value }.prefix(3).map { $0 }
    }

    /// 中位数（毫米）± 帧间标准差。
    static func millimeters(_ stat: FeatureStat?) -> String {
        guard let stat else { return "—" }
        return String(format: "%.1f ±%.1f", stat.median * 1000, stat.std * 1000)
    }
}

extension WearerIDCore.Chirality {
    var displayName: String { self == .left ? "左手" : "右手" }
}

extension HandFrameRejection {
    var displayName: String {
        switch self {
        case .untracked: "关节没追踪到"
        case .noPreviousFrame: "首帧"
        case .moving: "手在动"
        case .noHeadPose: "没有头部位姿"
        case .outOfReach: "位置不对"
        case .forearmNotTowardBody: "不像佩戴者的手"
        }
    }
}
