#if targetEnvironment(simulator)
import SwiftUI
import simd

@MainActor
struct SimulationControls: View {
    private enum Preset: String, Identifiable {
        case flat = "平地预设", stairs = "双跑楼梯预设"
        var id: Self { self }
        var points: [SIMD3<Float>] {
            switch self {
            case .flat: return SimulatedIndoorScene.flatRoute
            case .stairs: return SimulatedIndoorScene.stairRoute
            }
        }
    }

    @ObservedObject var route: RouteModel
    @ObservedObject var tracking: SimulatorTrackingService
    @FocusState private var keyboardFocused: Bool
    @State private var pendingPreset: Preset?
    @State private var preparingPreset = false
    @State private var notice: String?
    @State private var showingControls = true
    @State private var opening = false
    @Environment(\.openImmersiveSpace) private var openImmersiveSpace

    var body: some View {
        DisclosureGroup("电脑仿真", isExpanded: $showingControls) {
            VStack(alignment: .leading, spacing: 9) {
                if route.isImmersivePresented {
                    readouts
                    motionControls
                    trialControls
                    faultControls
                    if let notice { Text(notice).font(.caption).foregroundStyle(.secondary) }
                } else {
                    Button("打开模拟楼道") {
                        opening = true
                        Task {
                            defer { opening = false }
                            if route.entryMode == nil { await route.chooseMode(.custom) }
                            let result = await openImmersiveSpace(id: "navigation")
                            if case .opened = result { route.isImmersivePresented = true }
                        }
                    }
                    .disabled(opening || route.isBusy)
                }
            }
            .padding(.top, 8)
            .disabled(route.isImmersivePresented && (!route.isSessionActive || preparingPreset))
        }
        .confirmationDialog("替换当前未保存的仿真路线？", isPresented: Binding(get: { pendingPreset != nil }, set: {
            if !$0 { pendingPreset = nil }
        }), titleVisibility: .visible, presenting: pendingPreset) { preset in
            Button("放弃草稿并录入预设", role: .destructive) { selectPreset(preset, discardDraft: true) }
            Button("取消", role: .cancel) {}
        }
    }

    private var readouts: some View {
        let status = tracking.status
        return VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text("脚下高度 \(meters(status.ground))")
                Text("离地眼高 \(meters(status.eyeHeight))")
                    .foregroundStyle((status.eyeHeight ?? 1.6) < 1.1 ? .orange : .primary)
                Text("地面 \(route.floorPlaneCount) · 踏面 \(status.visibleTreads) · 箭头 \(route.layout.statistics.visible)")
            }
            .monospacedDigit()
            if (status.eyeHeight ?? 1.6) < 1.1 {
                Text("眼高过低，按 E 或点「升高」。").foregroundStyle(.orange)
            }
        }
        .font(.caption)
    }

    private var motionControls: some View {
        VStack(alignment: .leading, spacing: 5) {
            HStack(spacing: 6) {
                Button(keyboardFocused ? "键盘控制已启用" : "启用键盘控制") { keyboardFocused = true }
                Text(tracking.status.usesManualView || !tracking.status.hasNativePose
                     ? "WASD 平移 · E/Q 升降 · 方向键转头" : "原生视角可用")
                    .font(.caption).foregroundStyle(.secondary)
                if tracking.status.hasNativePose && tracking.status.usesManualView {
                    Button("使用原生视角") { tracking.useNativeCamera() }
                }
            }
            HStack(spacing: 5) {
                moveButton("前进", .forward)
                moveButton("后退", .back)
                moveButton("左移", .left)
                moveButton("右移", .right)
                moveButton("升高", .raise)
                moveButton("降低", .lower)
            }
            HStack(spacing: 5) {
                moveButton("左转", .turnLeft)
                moveButton("右转", .turnRight)
                moveButton("抬头", .lookUp)
                moveButton("低头", .lookDown)
            }
        }
        .focusable()
        .focused($keyboardFocused)
        .onKeyPress(phases: [.down, .repeat]) { press in
            let input: SimulatorTrackingService.Input?
            switch press.key {
            case .leftArrow: input = .turnLeft
            case .rightArrow: input = .turnRight
            case .upArrow: input = .lookUp
            case .downArrow: input = .lookDown
            default: input = SimulatorTrackingService.Input(rawValue: press.characters.lowercased())
            }
            guard let input else { return .ignored }
            tracking.move(input)
            return .handled
        }
    }

    private var trialControls: some View {
        HStack(spacing: 6) {
            Button(Preset.flat.rawValue) { selectPreset(.flat) }
                .disabled(route.isBusy)
            Button(Preset.stairs.rawValue) { selectPreset(.stairs) }
                .disabled(route.isBusy)
            Button("回路线起点") { returnToStart() }
                .disabled(route.usablePosition(for: 0) == nil || route.phase == .navigating)
            if tracking.status.isWalking {
                Button("暂停自动试走") { tracking.stopWalk() }
            } else {
                Button("自动沿路线试走") { Task { await startWalk() } }
                    .disabled(!route.canStartNavigation && route.phase != .navigating)
            }
        }
    }

    private var faultControls: some View {
        HStack(spacing: 6) {
            Button("失追 1 秒") { tracking.injectTrackingLoss() }
                .disabled(tracking.status.hasInjectedLoss)
            Button(tracking.status.hasAnchorDrift ? "撤销二楼锚点漂移" : "二楼锚点漂移 25 cm") {
                tracking.toggleAnchorDrift()
            }
            Button("遮挡台阶网格") { tracking.occludeTreads() }
                .disabled(tracking.status.isOccluded)
        }
    }

    private func moveButton(_ title: String, _ input: SimulatorTrackingService.Input) -> some View {
        Button(title) { tracking.move(input) }
            .controlSize(.small)
    }

    private func meters(_ value: Float?) -> String {
        value.map { "\($0.formatted(.number.precision(.fractionLength(2)))) m" } ?? "—"
    }

    private func selectPreset(_ preset: Preset, discardDraft: Bool = false) {
        if route.hasUnsavedRoute && !discardDraft {
            pendingPreset = preset
            return
        }
        preparingPreset = true
        notice = nil
        Task {
            defer { preparingPreset = false }
            tracking.stopWalk()
            await route.chooseMode(.custom, discardDraft: discardDraft)
            await route.beginMarking()
            let points = preset.points
            for (index, point) in points.enumerated() {
                let next = index + 1 < points.count ? points[index + 1] : nil
                tracking.place(at: point, facing: next)
                route.samplePosition()
                switch index {
                case 0: await route.recordStart()
                case points.count - 1: await route.recordEnd()
                default: await route.addTurn()
                }
                guard route.waypoints.count == index + 1 else {
                    notice = route.message ?? "预设路线录入中断，请检查追踪状态。"
                    return
                }
            }
            returnToStart()
        }
    }

    private func returnToStart() {
        guard let start = route.usablePosition(for: 0) else { return }
        if route.phase == .arrived { route.repeatNavigation() }
        tracking.place(at: start, facing: route.usablePosition(for: 1))
        route.samplePosition()
    }

    private func startWalk() async {
        if route.phase == .returning { await route.startNavigation() }
        guard route.phase == .navigating, let position = route.currentPosition,
              route.coordinateValidity == .usable else { return }
        let remaining = route.targetIndex..<route.waypoints.count
        let segments = remaining.compactMap(route.segment(at:))
        guard !segments.isEmpty, segments.count == remaining.count else {
            notice = "后续路段尚未就绪，自动试走未启动。"
            return
        }
        notice = nil
        tracking.startWalk(path: tracking.scene.walkPath(from: position, segments: segments))
    }
}
#endif
