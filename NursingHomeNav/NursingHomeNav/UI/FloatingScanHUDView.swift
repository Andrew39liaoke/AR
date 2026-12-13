import NursingHomeNavCore
import SwiftUI

/// Bottom-right head-anchored quick panel matching VisionArrowDemo's ergonomic arm-reach position
/// `(0.22, -0.22, -0.55)` in head space.
/// Provides direct one-tap access to POI add/undo/delete and 3D miniature map inspection in every phase.
struct FloatingScanHUDView: View {
    @Bindable var coordinator: AppCoordinator
    @Environment(\.openWindow) private var openWindow
    @State private var showPOICategories = false
    @State private var showPOIManager = false

    private let quickCategories: [POICategory] = [
        .room, .nurseStation, .corridor, .activityRoom, .dining, .restroom, .entrance
    ]

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            headerRow

            if coordinator.mode == .navigation {
                navigationModeControls
            } else {
                mappingControls
            }

            if !coordinator.statusMessage.isEmpty {
                Text(coordinator.statusMessage)
                    .font(.caption2)
                    .foregroundStyle(.white.opacity(0.75))
                    .lineLimit(2)
                    .fixedSize(horizontal: false, vertical: true)
            }
        }
        .buttonStyle(.plain)
        .controlSize(.regular)
        .padding(12)
        .frame(width: 280)
        .background(.black.opacity(0.46), in: RoundedRectangle(cornerRadius: 10))
    }

    @ViewBuilder
    private var mappingControls: some View {
            switch coordinator.phase {
            case .scanning:
                scanningControls
            case .processing:
                HStack(spacing: 8) {
                    ProgressView()
                        .controlSize(.small)
                    Text("正在生成并保存 3D 地图...")
                        .font(.caption)
                        .foregroundStyle(.white)
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .padding(.vertical, 6)
            case .inspectingMiniature:
                miniatureControls
            case .relocalizingForRealScale, .relocalizingForResumeScan:
                relocalizingControls
            case .inspectingRealScale:
                realScaleControls
            case .library, .error:
                libraryShortcutControls
            }
    }

    // MARK: - Navigation function (no 3D model, only guidance)

    @ViewBuilder
    private var navigationModeControls: some View {
        switch coordinator.phase {
        case .processing:
            HStack(spacing: 8) {
                ProgressView()
                    .controlSize(.small)
                Text("正在加载地图...")
                    .font(.callout)
                    .foregroundStyle(.white)
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(.vertical, 6)
        case .relocalizingForRealScale:
            VStack(spacing: 8) {
                relocalizeProgressView(large: true)
                secondaryButton("退出导航") {
                    coordinator.returnToLibrary()
                }
            }
        case .inspectingRealScale:
            if coordinator.isMiniatureChoosing {
                choosingCard
            } else if coordinator.navigationTargetID != nil {
                navigationCard
                    .allowsHitTesting(!coordinator.isNavigationJustStarted)
            } else {
                VStack(alignment: .leading, spacing: 8) {
                    Text("要去哪里？")
                        .font(.title3.bold())
                        .foregroundStyle(.white)
                    navigationTargetList
                    floorMiniatureButton
                    if !coordinator.isMainWindowOpen {
                        secondaryButton("打开主界面（测试记录）") { openWindow(id: NursingHomeNavApp.mainWindowID) }
                    }
                    HStack(spacing: 6) {
                        secondaryButton("重新定位") {
                            Task { await coordinator.relocalizeAgain() }
                        }
                        secondaryButton("退出导航") {
                            coordinator.returnToLibrary()
                        }
                    }
                }
            }
        default:
            secondaryButton("返回地图库") {
                coordinator.returnToLibrary()
            }
        }
    }

    private var headerRow: some View {
        HStack {
            Text(coordinator.displayPhaseTitle)
                .font(.caption.bold())
                .foregroundStyle(phaseTint)
            Spacer()
            if coordinator.phase == .scanning {
                Text("\(String(format: "%.1f", coordinator.scannedFloorArea))m² · \(coordinator.scannedPOICount) POI")
                    .font(.caption2.monospacedDigit())
                    .foregroundStyle(.white.opacity(0.85))
            } else if let manifest = coordinator.activeManifest {
                Text("\(String(format: "%.1f", manifest.estimatedFloorArea))m² · \(manifest.pois.count) POI")
                    .font(.caption2.monospacedDigit())
                    .foregroundStyle(.white.opacity(0.85))
            }
        }
    }

    // MARK: - Phase Controls

    @ViewBuilder
    private var scanningControls: some View {
        VStack(spacing: 6) {
            primaryButton(
                showPOICategories ? "收起 POI 分类" : "+ 标注 POI（当前脚下）",
                accent: .orange
            ) {
                withAnimation(.snappy) {
                    showPOICategories.toggle()
                    if showPOICategories { showPOIManager = false }
                }
            }

            if showPOICategories {
                poiCategoryGrid
            }

            if !coordinator.currentPOIs.isEmpty {
                HStack(spacing: 6) {
                    destructiveSecondaryButton("撤销上个 POI") {
                        coordinator.undoLastPOI()
                    }
                    secondaryButton(showPOIManager ? "收起 POI 列表" : "管理/删除(\(coordinator.currentPOIs.count))") {
                        withAnimation(.snappy) {
                            showPOIManager.toggle()
                            if showPOIManager { showPOICategories = false }
                        }
                    }
                }
            }

            if showPOIManager {
                poiDeleteList
            }

            primaryButton(
                coordinator.isResumingExistingMap ? "保存补扫更新 · 看 3D 沙盘" : "完成保存 · 查看 3D 沙盘",
                accent: .teal
            ) {
                showPOICategories = false
                showPOIManager = false
                Task { await coordinator.finishScanningAndSave() }
            }

            if coordinator.isResumingExistingMap {
                secondaryButton(coordinator.showFullModelDuringResume ? "旧地图：只看地面墙面" : "旧地图：显示完整模型") {
                    coordinator.showFullModelDuringResume.toggle()
                }
                destructiveSecondaryButton("取消补扫（返回沙盘）") {
                    showPOICategories = false
                    showPOIManager = false
                    Task { await coordinator.cancelResumeScanning() }
                }
            } else {
                secondaryButton("返回地图库") {
                    showPOICategories = false
                    showPOIManager = false
                    coordinator.returnToLibrary()
                }
            }
        }
    }

    @ViewBuilder
    private var miniatureControls: some View {
        VStack(spacing: 6) {
            HStack(spacing: 6) {
                secondaryButton("左转") { coordinator.rotateMiniature(deltaYaw: -.pi / 6, deltaPitch: 0) }
                secondaryButton("右转") { coordinator.rotateMiniature(deltaYaw: .pi / 6, deltaPitch: 0) }
                secondaryButton("放大") { coordinator.scaleMiniature(multiplier: 1.2) }
                secondaryButton("缩小") { coordinator.scaleMiniature(multiplier: 0.83) }
            }

            HStack(spacing: 6) {
                primaryButton("切 1:1 实景", accent: .green) {
                    showPOIManager = false
                    Task { await coordinator.switchToRealScaleInspection() }
                }
                primaryButton("继续补扫", accent: .orange) {
                    showPOIManager = false
                    Task { await coordinator.startResumeScanningCurrentMap() }
                }
            }

            HStack(spacing: 6) {
                secondaryButton("复位视角") {
                    coordinator.resetMiniatureView()
                }
                if !coordinator.currentPOIs.isEmpty {
                    secondaryButton(showPOIManager ? "收起 POI" : "删 POI(\(coordinator.currentPOIs.count))") {
                        withAnimation(.snappy) {
                            showPOIManager.toggle()
                        }
                    }
                }
            }

            if showPOIManager {
                poiDeleteList
            }

            HStack(spacing: 6) {
                secondaryButton(coordinator.showNavMeshPreview ? "隐藏连通区" : "看门洞连通") {
                    coordinator.showNavMeshPreview.toggle()
                }
                secondaryButton("返回地图库") {
                    showPOIManager = false
                    coordinator.returnToLibrary()
                }
            }
        }
    }

    /// Stage, progress bar, what to do now, and how many saved anchors are recognised.
    private func relocalizeProgressView(large: Bool) -> some View {
        let progress = coordinator.relocalizationProgress
        return VStack(alignment: .leading, spacing: 6) {
            HStack(spacing: 8) {
                Image(systemName: progress?.stage == .converging ? "scope" : "eye")
                    .foregroundStyle(.yellow)
                Text(progress?.title ?? "正在识别周围环境")
                    .font(large ? .callout.bold() : .caption.bold())
                    .foregroundStyle(.yellow)
                Spacer(minLength: 4)
                if let progress {
                    Text("\(Int(progress.elapsed)) 秒")
                        .font(.caption2.monospacedDigit())
                        .foregroundStyle(.secondary)
                }
            }
            ProgressView(value: progress?.fraction ?? 0.05)
                .tint(progress?.stage == .converging ? .green : .yellow)
                .animation(.easeInOut(duration: 0.4), value: progress?.fraction)
            Text(progress?.hint ?? "请站在建图时走过的地方，慢慢环视四周的墙面和家具。")
                .font(large ? .callout : .caption)
                .foregroundStyle(.white.opacity(0.9))
                .fixedSize(horizontal: false, vertical: true)
            if let progress, progress.totalAnchors > 0 {
                Text("已识别 \(progress.trackedAnchors)/\(progress.totalAnchors) 个空间锚点")
                    .font(.caption2.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(.vertical, 2)
    }

    @ViewBuilder
    private var relocalizingControls: some View {
        VStack(spacing: 6) {
            if coordinator.phase == .relocalizingForResumeScan {
                Text("补扫前先对齐原地图")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, alignment: .leading)
            }
            relocalizeProgressView(large: false)

            primaryButton("返回 3D 沙盘", accent: .teal) {
                coordinator.switchToMiniatureInspection()
            }
            secondaryButton("返回地图库") {
                coordinator.returnToLibrary()
            }
        }
    }

    @ViewBuilder
    private var realScaleControls: some View {
        realScaleIdleControls
    }

    /// Big, calm status card while walking: target, next action, remaining distance, one button.
    private var navigationCard: some View {
        VStack(alignment: .leading, spacing: 8) {
            if coordinator.navigationHasArrived {
                Label("已到达 \(coordinator.navigationTargetName ?? "")", systemImage: "checkmark.circle.fill")
                    .font(.title3.bold())
                    .foregroundStyle(.green)
                groundTruthRow
                primaryButton("选择下一个目的地", accent: .green) {
                    coordinator.stopNavigation()
                }
            } else {
                Text("前往 \(coordinator.navigationTargetName ?? "")")
                    .font(.callout.bold())
                    .foregroundStyle(.white.opacity(0.85))
                    .lineLimit(1)
                Text(coordinator.isComputingRoute && coordinator.navigationRemainingMeters == 0 ? "正在规划路线…" : coordinator.navigationInstruction)
                    .font(.title2.bold())
                    .foregroundStyle(instructionTint)
                    .lineLimit(2)
                    .minimumScaleFactor(0.7)
                    .fixedSize(horizontal: false, vertical: true)
                if let final = coordinator.navigationFinalApproach {
                    Text(String(format: "还剩 %.1f 米", final.distance))
                        .font(.callout.monospacedDigit().bold())
                        .foregroundStyle(.green)
                } else if coordinator.navigationRemainingMeters > 0 {
                    Text("剩余 \(max(1, Int(coordinator.navigationRemainingMeters.rounded()))) 米")
                        .font(.callout.monospacedDigit())
                        .foregroundStyle(.white.opacity(0.85))
                }
                // Not where "开始导航" was a moment ago.
                floorMiniatureButton
                groundTruthRow
                secondaryButton(coordinator.showCompanion ? "隐藏小导机器人" : "显示小导机器人") {
                    coordinator.showCompanion.toggle()
                }
                destructiveSecondaryButton("结束导航") {
                    coordinator.stopNavigation()
                }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    /// "选择目的地" on the stacked floor miniature, and showing / hiding it.
    @ViewBuilder
    private var floorMiniatureButton: some View {
        primaryButton(coordinator.navigationTargetID == nil ? "选择目的地" : "改选目的地", accent: .cyan) {
            Task { await coordinator.chooseDestinationOnMiniature() }
        }
        .disabled(coordinator.isFloorMiniatureHiddenOnStairs)
        secondaryButton(coordinator.isFloorMiniatureShown ? "收起小楼" : "查看小楼") {
            Task { await coordinator.toggleFloorMiniature() }
        }
        if coordinator.isFloorMiniatureShown && coordinator.isFloorMiniatureHiddenOnStairs {
            Text("走楼梯时小楼先收起，走完楼梯再显示。")
                .font(.caption2)
                .foregroundStyle(.orange)
        }
    }

    /// While choosing on the miniature: the next thing to do, or what was chosen with "开始导航".
    private var choosingCard: some View {
        VStack(alignment: .leading, spacing: 10) {
            if let picked = coordinator.pickedDestination {
                Text(coordinator.navigationTargetID == nil ? "去这里？" : "改去这里？")
                    .font(.callout.bold())
                    .foregroundStyle(.white.opacity(0.85))
                Text(picked.name.hasPrefix(picked.storeyLabel) ? picked.name : "\(picked.storeyLabel) · \(picked.name)")
                    .font(.title2.bold())
                    .foregroundStyle(.cyan)
                    .lineLimit(2)
                Text("想更准，就在放大镜里拖红点。")
                    .font(.caption)
                    .foregroundStyle(.white.opacity(0.85))
                primaryButton(coordinator.isComputingRoute ? "正在规划路线…" : "开始导航", accent: .cyan) {
                    Task { await coordinator.confirmPickedDestination() }
                }
                .disabled(!coordinator.canStartNavigation || coordinator.isComputingRoute)
            } else if let storey = coordinator.openStoreyLabel {
                choosingHint(storey, "点一下想去的地方", "换楼层点右上角的小楼。")
            } else {
                choosingHint("想去哪里？", "点一下那一层", "也可以直接点想去的位置。拖动能转着看。")
            }
            HStack(spacing: 6) {
                if coordinator.openStoreyLabel != nil {
                    secondaryButton("看整栋") { coordinator.openMiniatureStorey(nil) }
                }
                secondaryButton("取消") { coordinator.setMiniatureChoosing(false) }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    @ViewBuilder
    private func choosingHint(_ title: String, _ action: String, _ more: String) -> some View {
        Text(title)
            .font(.callout.bold())
            .foregroundStyle(.white.opacity(0.85))
        Text(action)
            .font(.title2.bold())
            .foregroundStyle(.cyan)
        Text(more)
            .font(.caption)
            .foregroundStyle(.white.opacity(0.85))
            .fixedSize(horizontal: false, vertical: true)
    }

    /// Field test: stand on the real destination spot and tap to log the alignment error there.
    @ViewBuilder
    private var groundTruthRow: some View {
        if let error = coordinator.currentGroundTruthError {
            Text(String(format: "实际到达点偏差 %.2f 米", error))
                .font(.caption.monospacedDigit().bold())
                .foregroundStyle(error <= 0.5 ? .green : .orange)
        }
        secondaryButton(coordinator.currentGroundTruthError == nil ? "标记实际到达点" : "重新标记实际到达点") {
            coordinator.markActualArrivalPoint()
        }
    }

    private var instructionTint: Color {
        let text = coordinator.navigationInstruction
        if text.contains("台阶") { return .orange }
        if text.hasPrefix("请向") { return .yellow }
        return .cyan
    }

    @ViewBuilder
    private var navigationTargetList: some View {
        if coordinator.currentPOIs.isEmpty {
            Text("这张地图还没有目的地。请先在“建图”里切到 1:1 实景，到各房间标注 POI。")
                .font(.caption2)
                .foregroundStyle(.white.opacity(0.7))
                .fixedSize(horizontal: false, vertical: true)
        } else {
            ScrollView {
                VStack(spacing: 5) {
                    ForEach(coordinator.currentPOIs.sortedForDestinationList) { poi in
                        let reachable = coordinator.isPOIReachable(poi)
                        Button {
                            Task { await coordinator.startNavigation(to: poi.id) }
                        } label: {
                            HStack(spacing: 6) {
                                if poi.isFavorite {
                                    Image(systemName: "star.fill")
                                        .font(.caption2)
                                        .foregroundStyle(.yellow)
                                }
                                Image(systemName: poi.category.systemImage)
                                    .font(.caption)
                                    .foregroundStyle(color(for: poi.category))
                                Text(poi.name)
                                    .font(.callout.bold())
                                    .foregroundStyle(.white)
                                    .lineLimit(1)
                                Spacer(minLength: 2)
                                Text(reachable ? "导航" : "未连通")
                                    .font(.caption2.bold())
                                    .foregroundStyle(reachable ? .cyan : .orange)
                            }
                            .frame(maxWidth: .infinity, minHeight: 36, alignment: .leading)
                            .padding(.horizontal, 8)
                            .background(.white.opacity(0.10), in: RoundedRectangle(cornerRadius: 6))
                            .contentShape(Rectangle())
                        }
                        .hoverEffect(.highlight)
                        .disabled(!reachable || !coordinator.canStartNavigation)
                        .opacity(reachable ? 1 : 0.55)
                    }
                }
            }
            .frame(maxHeight: 170)
        }
    }

    @ViewBuilder
    private var realScaleIdleControls: some View {
        VStack(spacing: 6) {
            primaryButton(
                showPOICategories ? "收起 POI 分类" : "+ 标注 POI（1:1 补标）",
                accent: .orange
            ) {
                withAnimation(.snappy) {
                    showPOICategories.toggle()
                    if showPOICategories { showPOIManager = false }
                }
            }

            if showPOICategories {
                poiCategoryGrid
            }

            if !coordinator.currentPOIs.isEmpty {
                HStack(spacing: 6) {
                    destructiveSecondaryButton("撤销上个 POI") {
                        coordinator.undoLastPOI()
                    }
                    secondaryButton(showPOIManager ? "收起目的地管理" : "目的地管理(\(coordinator.currentPOIs.count))") {
                        withAnimation(.snappy) {
                            showPOIManager.toggle()
                            if showPOIManager { showPOICategories = false }
                        }
                    }
                }
            }

            if showPOIManager {
                poiManageList
            }

            HStack(spacing: 6) {
                primaryButton("看 3D 沙盘", accent: .teal) {
                    showPOICategories = false
                    showPOIManager = false
                    coordinator.switchToMiniatureInspection()
                }
                primaryButton("继续补扫", accent: .orange) {
                    showPOICategories = false
                    showPOIManager = false
                    Task { await coordinator.startResumeScanningCurrentMap() }
                }
            }

            HStack(spacing: 6) {
                secondaryButton(coordinator.showRealScaleModel ? "隐藏模型" : "显示模型") {
                    coordinator.showRealScaleModel.toggle()
                }
                secondaryButton(coordinator.showNavMeshPreview ? "隐藏连通区" : "看门洞连通") {
                    coordinator.showNavMeshPreview.toggle()
                }
            }
            HStack(spacing: 6) {
                secondaryButton("重新定位") {
                    Task { await coordinator.relocalizeAgain() }
                }
                secondaryButton("返回地图库") {
                    showPOICategories = false
                    showPOIManager = false
                    coordinator.returnToLibrary()
                }
            }
        }
    }

    @ViewBuilder
    private var libraryShortcutControls: some View {
        VStack(spacing: 6) {
            if let latest = coordinator.savedMaps.first {
                primaryButton("开始导航（\(latest.displayName)）", accent: .cyan) {
                    Task { await coordinator.enterNavigation(mapID: latest.mapID) }
                }
            }
            primaryButton("开始新建扫描", accent: .blue) {
                Task { await coordinator.beginScanning() }
            }
            if let latest = coordinator.savedMaps.first {
                primaryButton("查看 3D 沙盘（\(latest.displayName)）", accent: .teal) {
                    Task { await coordinator.loadAndInspectSavedMap(mapID: latest.mapID) }
                }
            }
        }
    }

    // MARK: - Inline POI Category Picker & Delete List

    private var poiCategoryGrid: some View {
        LazyVGrid(columns: [GridItem(.flexible()), GridItem(.flexible())], spacing: 6) {
            ForEach(quickCategories) { category in
                let c = category.rgbColor
                let tint = Color(red: Double(c.x), green: Double(c.y), blue: Double(c.z))
                Button {
                    coordinator.addQuickPOIAtCurrentPosition(category: category)
                    withAnimation(.snappy) {
                        showPOICategories = false
                    }
                } label: {
                    HStack(spacing: 4) {
                        Image(systemName: category.systemImage)
                            .font(.caption)
                        Text(category.displayTitle)
                            .font(.caption.bold())
                            .lineLimit(1)
                    }
                    .foregroundStyle(.white)
                    .frame(maxWidth: .infinity, minHeight: 34)
                    .background(tint.opacity(0.65), in: RoundedRectangle(cornerRadius: 6))
                    .contentShape(Rectangle())
                }
                .hoverEffect(.highlight)
            }
        }
        .padding(.vertical, 2)
    }

    @ViewBuilder
    /// 1:1 mapping: manage destinations on site — stand on the spot and set it as the navigation end point.
    private var poiManageList: some View {
        VStack(alignment: .leading, spacing: 5) {
            Text("站到门内空地，点“设为终点”；☆ = 常用目的地。改名请用主面板。")
                .font(.caption2)
                .foregroundStyle(.white.opacity(0.7))
                .fixedSize(horizontal: false, vertical: true)
            ScrollView {
                VStack(spacing: 6) {
                    ForEach(coordinator.currentPOIs.sortedForDestinationList) { poi in
                        VStack(alignment: .leading, spacing: 4) {
                            HStack(spacing: 6) {
                                Button {
                                    coordinator.setPOIFavorite(id: poi.id, !poi.isFavorite)
                                } label: {
                                    Image(systemName: poi.isFavorite ? "star.fill" : "star")
                                        .font(.caption)
                                        .foregroundStyle(poi.isFavorite ? .yellow : .white.opacity(0.6))
                                        .frame(width: 24, height: 24)
                                        .contentShape(Rectangle())
                                }
                                .hoverEffect(.highlight)
                                Button {
                                    coordinator.selectAndHighlightPOI(coordinator.highlightedPOIID == poi.id ? nil : poi.id)
                                } label: {
                                    HStack(spacing: 5) {
                                        Image(systemName: poi.category.systemImage)
                                            .font(.caption2)
                                            .foregroundStyle(color(for: poi.category))
                                        Text(poi.name)
                                            .font(.caption.bold())
                                            .foregroundStyle(.white)
                                            .lineLimit(1)
                                        Spacer(minLength: 2)
                                        Text(poi.entrancePositionInMap == nil ? "未设终点" : "已设终点")
                                            .font(.caption2.bold())
                                            .foregroundStyle(poi.entrancePositionInMap == nil ? .white.opacity(0.5) : .green)
                                    }
                                    .contentShape(Rectangle())
                                }
                                .hoverEffect(.highlight)
                            }
                            HStack(spacing: 5) {
                                smallHUDButton("设为终点", tint: .green) {
                                    coordinator.setPOIEntranceToCurrentPosition(id: poi.id)
                                }
                                if poi.entrancePositionInMap != nil {
                                    smallHUDButton("清除终点", tint: .white) {
                                        coordinator.clearPOIEntrance(id: poi.id)
                                    }
                                }
                                smallHUDButton("移到此处", tint: .cyan) {
                                    coordinator.movePOIToCurrentPosition(id: poi.id)
                                }
                                smallHUDButton("删除", tint: .red) {
                                    coordinator.deletePOI(id: poi.id)
                                    if coordinator.currentPOIs.isEmpty { showPOIManager = false }
                                }
                            }
                        }
                        .padding(6)
                        .background(
                            (coordinator.highlightedPOIID == poi.id ? Color.orange.opacity(0.30) : Color.white.opacity(0.08)),
                            in: RoundedRectangle(cornerRadius: 6)
                        )
                    }
                }
            }
            .frame(maxHeight: 260)
        }
    }

    private func smallHUDButton(_ title: String, tint: Color, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.caption2.bold())
                .foregroundStyle(tint)
                .frame(maxWidth: .infinity, minHeight: 26)
                .background(tint.opacity(0.16), in: RoundedRectangle(cornerRadius: 5))
                .contentShape(Rectangle())
        }
        .hoverEffect(.highlight)
    }

    @ViewBuilder
    private var poiDeleteList: some View {
        if coordinator.currentPOIs.isEmpty {
            Text("暂无 POI 标注")
                .font(.caption2)
                .foregroundStyle(.white.opacity(0.6))
                .padding(.vertical, 4)
        } else {
            ScrollView {
                VStack(spacing: 5) {
                    ForEach(coordinator.currentPOIs.reversed()) { poi in
                        HStack(spacing: 6) {
                            Button {
                                if coordinator.phase != .scanning {
                                    coordinator.selectAndHighlightPOI(
                                        coordinator.highlightedPOIID == poi.id ? nil : poi.id
                                    )
                                }
                            } label: {
                                HStack(spacing: 5) {
                                    Image(systemName: poi.category.systemImage)
                                        .font(.caption2)
                                        .foregroundStyle(color(for: poi.category))
                                    Text(poi.name)
                                        .font(.caption.bold())
                                        .foregroundStyle(.white)
                                        .lineLimit(1)
                                    Spacer(minLength: 2)
                                }
                                .frame(maxWidth: .infinity, minHeight: 32, alignment: .leading)
                                .padding(.horizontal, 6)
                                .background(
                                    (coordinator.highlightedPOIID == poi.id ? Color.orange.opacity(0.35) : Color.white.opacity(0.08)),
                                    in: RoundedRectangle(cornerRadius: 5)
                                )
                                .contentShape(Rectangle())
                            }
                            .hoverEffect(.highlight)

                            Button {
                                coordinator.deletePOI(id: poi.id)
                                if coordinator.currentPOIs.isEmpty {
                                    showPOIManager = false
                                }
                            } label: {
                                Text("删除")
                                    .font(.caption2.bold())
                                    .foregroundStyle(.white)
                                    .frame(width: 44, height: 32)
                                    .background(Color.red.opacity(0.75), in: RoundedRectangle(cornerRadius: 5))
                                    .contentShape(Rectangle())
                            }
                            .hoverEffect(.highlight)
                        }
                    }
                }
            }
            .frame(maxHeight: 140)
        }
    }

    // MARK: - Button Styles

    private func primaryButton(_ title: String, accent: Color, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.callout.bold())
                .foregroundStyle(.white)
                .lineLimit(1)
                .minimumScaleFactor(0.8)
                .frame(maxWidth: .infinity, minHeight: 38)
                .padding(.horizontal, 8)
                .background(accent.opacity(0.75), in: RoundedRectangle(cornerRadius: 6))
                .contentShape(Rectangle())
        }
        .hoverEffect(.highlight)
    }

    private func secondaryButton(_ title: String, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.caption.bold())
                .foregroundStyle(.white.opacity(0.92))
                .lineLimit(1)
                .minimumScaleFactor(0.8)
                .frame(maxWidth: .infinity, minHeight: 34)
                .padding(.horizontal, 6)
                .background(.white.opacity(0.12), in: RoundedRectangle(cornerRadius: 6))
                .contentShape(Rectangle())
        }
        .hoverEffect(.highlight)
    }

    private func destructiveSecondaryButton(_ title: String, action: @escaping () -> Void) -> some View {
        Button(action: action) {
            Text(title)
                .font(.caption.bold())
                .foregroundStyle(.white)
                .lineLimit(1)
                .minimumScaleFactor(0.8)
                .frame(maxWidth: .infinity, minHeight: 34)
                .padding(.horizontal, 6)
                .background(Color.red.opacity(0.62), in: RoundedRectangle(cornerRadius: 6))
                .contentShape(Rectangle())
        }
        .hoverEffect(.highlight)
    }

    private func color(for category: POICategory) -> Color {
        let c = category.rgbColor
        return Color(red: Double(c.x), green: Double(c.y), blue: Double(c.z))
    }

    private var phaseTint: Color {
        switch coordinator.phase {
        case .library: return .blue
        case .scanning: return .cyan
        case .processing: return .purple
        case .inspectingMiniature: return .teal
        case .relocalizingForRealScale, .relocalizingForResumeScan: return .yellow
        case .inspectingRealScale: return .green
        case .error: return .red
        }
    }
}
