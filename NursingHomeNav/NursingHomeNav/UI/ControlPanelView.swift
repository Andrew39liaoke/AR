import NursingHomeNavCore
import SwiftUI

struct ControlPanelView: View {
    @Bindable var coordinator: AppCoordinator
    @Environment(\.openImmersiveSpace) private var openImmersiveSpace
    @Environment(\.dismissImmersiveSpace) private var dismissImmersiveSpace

    @State private var customPOIName = ""
    @State private var selectedPOICategory: POICategory = .room
    @State private var editingPOI: NamedPOI?
    @State private var editPOINameText = ""
    @State private var editPOICategory: POICategory = .room
    @State private var showRenameMapSheet = false
    @State private var renameMapText = ""
    @State private var confirmClearLogs = false

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 20) {
                headerBanner

                switch coordinator.phase {
                case .library, .error:
                    librarySection
                case _ where coordinator.mode == .navigation:
                    navigationSection
                case .scanning:
                    scanningSection
                case .processing:
                    processingSection
                case .inspectingMiniature, .relocalizingForRealScale, .relocalizingForResumeScan, .inspectingRealScale:
                    inspectionSection
                }
            }
            .padding(26)
        }
        .background(.regularMaterial)
        .sheet(item: $editingPOI) { poi in
            poiEditSheet(poi: poi)
        }
        .sheet(isPresented: $showRenameMapSheet) {
            renameMapSheet
        }
    }

    // MARK: - Header

    private var headerBanner: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text(coordinator.mode == .navigation ? "NursingHomeNav · 导航" : "NursingHomeNav · 建图与导航")
                    .font(.title2.bold())
                Spacer()
                Text(coordinator.displayPhaseTitle)
                    .font(.headline)
                    .padding(.horizontal, 14)
                    .padding(.vertical, 6)
                    .background(statusBadgeColor.opacity(0.22), in: Capsule())
                    .foregroundStyle(statusBadgeColor)
            }
            Text(coordinator.statusMessage)
                .font(.callout)
                .foregroundStyle(.secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
        .padding(18)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 20))
    }

    // MARK: - 1. Map Library

    private var librarySection: some View {
        VStack(alignment: .leading, spacing: 18) {
            Button {
                coordinator.prepareNewScanAction()
                Task {
                    if !coordinator.isImmersiveSpaceOpen {
                        _ = await openImmersiveSpace(id: "NavigationSpace")
                    } else {
                        await coordinator.beginScanning()
                    }
                }
            } label: {
                HStack(spacing: 16) {
                    Image(systemName: "viewfinder.circle.fill")
                        .font(.largeTitle)
                    VStack(alignment: .leading, spacing: 4) {
                        Text("新建室内扫描地图")
                            .font(.title2.bold())
                        Text("实时语义建图 · 随身沿途标 POI · 自动锚点链持久化")
                            .font(.callout)
                            .opacity(0.9)
                    }
                    Spacer()
                }
                .padding(20)
                .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)
            .tint(.blue)
            .controlSize(.extraLarge)

            VStack(alignment: .leading, spacing: 12) {
                HStack {
                    Text("已保存的室内地图（\(coordinator.savedMaps.count)）")
                        .font(.title3.bold())
                    Spacer()
                    Button {
                        coordinator.refreshSavedMaps()
                    } label: {
                        Image(systemName: "arrow.clockwise")
                    }
                    .buttonStyle(.bordered)
                }

                if coordinator.savedMaps.isEmpty {
                    VStack(spacing: 8) {
                        Image(systemName: "map")
                            .font(.largeTitle)
                            .foregroundStyle(.secondary)
                        Text("暂无已保存地图")
                            .font(.headline)
                            .foregroundStyle(.secondary)
                        Text("点击上方“新建室内扫描地图”走一遍房间和走廊即可自动保存。")
                            .font(.footnote)
                            .foregroundStyle(.tertiary)
                    }
                    .frame(maxWidth: .infinity)
                    .padding(28)
                    .background(.thinMaterial, in: RoundedRectangle(cornerRadius: 16))
                } else {
                    ForEach(coordinator.savedMaps) { item in
                        savedMapRow(item)
                    }
                }
            }

            if let frames = coordinator.frameSummary { smoothness(frames) }
        }
    }

    private func savedMapRow(_ item: SavedMapListItem) -> some View {
        HStack(spacing: 14) {
            VStack(alignment: .leading, spacing: 5) {
                Text(item.displayName)
                    .font(.title3.bold())
                Text("\(String(format: "%.1f", item.estimatedFloorArea)) m² · 最大跨度 \(String(format: "%.1f", item.maxSpanMeters)) m · \(item.poiCount) 个 POI · \(item.anchorCount) 个锚点")
                    .font(.subheadline.monospacedDigit())
                    .foregroundStyle(.secondary)
                Text(item.updatedAt.formatted(date: .abbreviated, time: .shortened))
                    .font(.caption)
                    .foregroundStyle(.tertiary)
            }
            Spacer()

            Button {
                coordinator.prepareNavigateSavedMapAction(mapID: item.mapID)
                Task {
                    if !coordinator.isImmersiveSpaceOpen {
                        _ = await openImmersiveSpace(id: "NavigationSpace")
                    } else {
                        await coordinator.enterNavigation(mapID: item.mapID)
                    }
                }
            } label: {
                Label("开始导航", systemImage: "figure.walk")
            }
            .buttonStyle(.borderedProminent)
            .tint(.cyan)
            .controlSize(.large)

            Button {
                coordinator.prepareOpenSavedMapAction(mapID: item.mapID)
                Task {
                    if !coordinator.isImmersiveSpaceOpen {
                        _ = await openImmersiveSpace(id: "NavigationSpace")
                    } else {
                        await coordinator.loadAndInspectSavedMap(mapID: item.mapID)
                    }
                }
            } label: {
                Label("建图编辑", systemImage: "cube.transparent")
            }
            .buttonStyle(.bordered)
            .tint(.teal)
            .controlSize(.large)

            Button(role: .destructive) {
                coordinator.deleteSavedMap(mapID: item.mapID)
            } label: {
                Image(systemName: "trash")
            }
            .buttonStyle(.bordered)
            .controlSize(.large)
        }
        .padding(16)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
    }

    // MARK: - Navigation Function

    /// Navigation-only panel: no layers, no editing — just where you are and where to go.
    private var navigationSection: some View {
        VStack(alignment: .leading, spacing: 18) {
            if let manifest = coordinator.activeManifest {
                VStack(alignment: .leading, spacing: 6) {
                    Text(manifest.displayName)
                        .font(.title2.bold())
                    Text(navigationLocationText)
                        .font(.callout)
                        .foregroundStyle(.secondary)
                }
                .padding(16)
                .frame(maxWidth: .infinity, alignment: .leading)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

                if coordinator.navigationTargetID != nil {
                    VStack(alignment: .leading, spacing: 10) {
                        if coordinator.navigationHasArrived {
                            Label("已到达 \(coordinator.navigationTargetName ?? "")", systemImage: "checkmark.circle.fill")
                                .font(.title.bold())
                                .foregroundStyle(.green)
                            groundTruthControls
                            Button("选择下一个目的地") { coordinator.stopNavigation() }
                                .buttonStyle(.borderedProminent)
                                .tint(.green)
                                .controlSize(.large)
                        } else {
                            Text("前往 \(coordinator.navigationTargetName ?? "")")
                                .font(.title3.bold())
                            Text(coordinator.navigationInstruction)
                                .font(.largeTitle.bold())
                                .foregroundStyle(.cyan)
                            if coordinator.navigationRemainingMeters > 0 {
                                Text("剩余 \(max(1, Int(coordinator.navigationRemainingMeters.rounded()))) 米")
                                    .font(.title3.monospacedDigit())
                                    .foregroundStyle(.secondary)
                            }
                            groundTruthControls
                            Button("结束导航", role: .destructive) { coordinator.stopNavigation() }
                                .buttonStyle(.bordered)
                                .controlSize(.large)
                        }
                    }
                    .padding(18)
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
                } else {
                    VStack(alignment: .leading, spacing: 10) {
                        Text("选择目的地")
                            .font(.title3.bold())
                        if manifest.pois.isEmpty {
                            Text("这张地图还没有目的地。请回到地图库，点“建图编辑” → 切 1:1 实景 → 到各房间标注 POI。")
                                .font(.callout)
                                .foregroundStyle(.secondary)
                        }
                        ForEach(manifest.pois.sortedForDestinationList) { poi in
                            let reachable = coordinator.isPOIReachable(poi)
                            Button {
                                Task { await coordinator.startNavigation(to: poi.id) }
                            } label: {
                                HStack(spacing: 12) {
                                    if poi.isFavorite {
                                        Image(systemName: "star.fill").foregroundStyle(.yellow)
                                    }
                                    Image(systemName: poi.category.systemImage)
                                        .font(.title2)
                                        .foregroundStyle(color(for: poi.category))
                                        .frame(width: 32)
                                    Text(poi.name)
                                        .font(.title3.bold())
                                    Spacer()
                                    Text(reachable ? "出发" : "未连通")
                                        .font(.headline)
                                        .foregroundStyle(reachable ? .cyan : .orange)
                                }
                                .padding(.vertical, 6)
                                .frame(maxWidth: .infinity)
                            }
                            .buttonStyle(.bordered)
                            .controlSize(.large)
                            .disabled(!reachable || !coordinator.canStartNavigation)
                        }
                    }
                    .padding(18)
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
                }
            } else {
                ProgressView("正在加载地图...")
                    .frame(maxWidth: .infinity)
                    .padding(28)
            }

            if coordinator.activeManifest != nil {
                navigationLogCard
            }

            Button("退出导航，返回地图库") {
                coordinator.returnToLibrary()
            }
            .buttonStyle(.bordered)
            .controlSize(.large)
        }
        .confirmationDialog("清空这张地图的全部导航测试记录？", isPresented: $confirmClearLogs, titleVisibility: .visible) {
            Button("清空记录", role: .destructive) { Task { await coordinator.clearNavigationRunLogs() } }
        }
    }

    // MARK: - Navigation test log

    @ViewBuilder
    private var groundTruthControls: some View {
        HStack(spacing: 12) {
            Button {
                coordinator.markActualArrivalPoint()
            } label: {
                Label(coordinator.currentGroundTruthError == nil ? "标记实际到达点" : "重新标记", systemImage: "scope")
            }
            .buttonStyle(.bordered)
            if let error = coordinator.currentGroundTruthError {
                Text(String(format: "偏差 %.2f 米", error))
                    .font(.headline.monospacedDigit())
                    .foregroundStyle(error <= 0.5 ? .green : .orange)
            }
        }
        Text("测试用：站到真实目的地的位置上点一下，记录地图与现场的偏差。")
            .font(.caption)
            .foregroundStyle(.secondary)
    }

    private var navigationLogCard: some View {
        let summary = coordinator.navigationRunSummary
        let runs = coordinator.navigationRunLogs
        return VStack(alignment: .leading, spacing: 12) {
            HStack {
                Label("导航测试记录（\(summary.runCount) 次）", systemImage: "chart.bar.doc.horizontal")
                    .font(.headline)
                Spacer()
                Button {
                    Task { await coordinator.exportNavigationRunLogs() }
                } label: {
                    Label("导出", systemImage: "square.and.arrow.up")
                }
                .buttonStyle(.bordered)
                .controlSize(.small)
                .disabled(runs.isEmpty)
                if let url = coordinator.exportedNavLogURL {
                    ShareLink(item: url) { Label("分享", systemImage: "paperplane") }
                        .buttonStyle(.borderedProminent)
                        .controlSize(.small)
                }
                Button(role: .destructive) {
                    confirmClearLogs = true
                } label: {
                    Image(systemName: "trash")
                }
                .buttonStyle(.bordered)
                .controlSize(.small)
                .disabled(runs.isEmpty)
            }

            if runs.isEmpty {
                Text("每次导航都会自动记录：定位用时、路线、重新规划、跟踪丢失、锚点切换和行走轨迹。到达后站到真实目的地点“标记实际到达点”，就能得到定位偏差。")
                    .font(.footnote)
                    .foregroundStyle(.secondary)
            } else {
                LazyVGrid(columns: [GridItem(.flexible()), GridItem(.flexible()), GridItem(.flexible())], spacing: 10) {
                    metricCard(title: "到达率", value: String(format: "%.0f%%（%d/%d）", summary.arrivalRate * 100, summary.arrivedCount, summary.runCount))
                    metricCard(title: "首次定位用时（中位）", value: summary.medianRelocalizeSeconds.map { String(format: "%.1f 秒", $0) } ?? "—")
                    metricCard(title: "实际到达偏差（中位/最大）", value: summary.medianGroundTruthError.map {
                        String(format: "%.2f / %.2f 米（%d 次）", $0, summary.maxGroundTruthError ?? $0, summary.groundTruthCount)
                    } ?? "未标记")
                    metricCard(title: "每次重新规划", value: String(format: "%.1f 次", summary.reroutesPerRun))
                    metricCard(title: "每次跟踪丢失", value: String(format: "%.1f 次", summary.trackingGapsPerRun))
                    metricCard(title: "每次锚点切换", value: String(format: "%.1f 次", summary.anchorSwitchesPerRun))
                }

                ForEach(runs.prefix(8)) { run in
                    HStack(spacing: 10) {
                        Image(systemName: run.outcome == .arrived ? "checkmark.circle.fill" : (run.outcome == .inProgress ? "clock" : "xmark.circle"))
                            .foregroundStyle(run.outcome == .arrived ? .green : (run.outcome == .inProgress ? .blue : .orange))
                        VStack(alignment: .leading, spacing: 2) {
                            Text("\(run.startedAt.formatted(date: .omitted, time: .shortened)) → \(run.targetName)")
                                .font(.subheadline.bold())
                            Text(Self.runDetail(run))
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(.secondary)
                        }
                        Spacer()
                        if let error = run.groundTruthError {
                            Text(String(format: "%.2f m", error))
                                .font(.subheadline.monospacedDigit().bold())
                                .foregroundStyle(error <= 0.5 ? .green : .orange)
                        }
                    }
                }
            }
        }
        .padding(16)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
    }

    /// Whether the last navigation stuttered, by what the miniature showed.
    private func smoothness(_ summary: FrameSummary) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Text("上次导航的流畅度（屏幕每秒 \(Int(summary.refreshRate)) 帧）\(summary.thermal >= 2 ? " · 头显发热，可能自动降速" : "")")
                .font(.subheadline.bold())
            Grid(alignment: .leading, horizontalSpacing: 18, verticalSpacing: 4) {
                GridRow {
                    Text("小楼")
                    Text("时长")
                    Text("每秒帧数")
                    Text("每分钟掉帧")
                    Text("最长停顿")
                    Text("结论")
                }
                .foregroundStyle(.secondary)
                ForEach(summary.rows, id: \.miniature) { row in
                    GridRow {
                        Text(row.miniature == .hidden ? "没显示" : (row.miniature == .slabs ? "彩色楼板" : "沙盘"))
                        Text(String(format: "%.0f 秒", row.seconds))
                        Text(String(format: "%.0f", row.framesPerSecond))
                        Text(String(format: "%.0f（%.1f%%）", row.missedPerMinute, row.missedShare * 100))
                        Text(String(format: "%.0f 毫秒", row.worstMs))
                        switch row.verdict {
                        case .tooShort: Text("太短，看不准").foregroundStyle(.secondary)
                        case .smooth: Text("流畅").foregroundStyle(.green)
                        case .occasional: Text("偶尔掉帧").foregroundStyle(.yellow)
                        case .stutters: Text("卡顿").foregroundStyle(.orange)
                        }
                    }
                }
            }
            .font(.caption.monospacedDigit())
        }
        .padding(12)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
    }

    private static func runDetail(_ run: NavigationRunLog) -> String {
        var parts = [String(format: "路线 %.0f 米", run.initialRouteLength)]
        if let duration = run.durationSeconds { parts.append(String(format: "%.0f 秒", duration)) }
        if let seconds = run.relocalizeSeconds { parts.append(String(format: "定位 %.0f 秒", seconds)) }
        if !run.reroutes.isEmpty { parts.append("重规划 \(run.reroutes.count)") }
        if !run.trackingGaps.isEmpty { parts.append("跟踪丢失 \(run.trackingGaps.count)") }
        let switches = run.alignmentEvents.filter(\.anchorSwitched).count
        if switches > 0 { parts.append("锚点切换 \(switches)") }
        return parts.joined(separator: " · ")
    }

    private var navigationLocationText: String {
        switch coordinator.phase {
        case .processing: return "正在加载地图并生成可通行区域..."
        case .relocalizingForRealScale: return "正在定位：请站在扫描过的区域，原地缓慢环视四周 2～5 秒。"
        case .inspectingRealScale: return "已定位（识别 \(coordinator.matchedWorldAnchorCount) 个空间锚点）"
        default: return coordinator.statusMessage
        }
    }

    // MARK: - 2. Scanning Controls

    private var scanningSection: some View {
        VStack(alignment: .leading, spacing: 18) {
            LazyVGrid(columns: [GridItem(.flexible()), GridItem(.flexible())], spacing: 12) {
                metricCard(title: "估算扫描面积", value: "\(String(format: "%.1f", coordinator.scannedFloorArea)) m²")
                metricCard(title: "已标 POI / 空间锚点", value: "\(coordinator.scannedPOICount) / \(coordinator.scannedAnchorCount)")
                metricCard(title: "累计网格块 / 平面", value: "\(coordinator.scannedChunkCount) / \(coordinator.scannedPlaneCount)")
                metricCard(title: "反裁剪保留旧块", value: "\(coordinator.ignoredRemovalCount) 次")
            }

            // On-the-fly POI tagging card (mirrors wearable HUD + supports custom name input)
            VStack(alignment: .leading, spacing: 12) {
                Text("沿途标记 POI（也可直接用随身悬浮胶囊一键标）")
                    .font(.headline)

                ScrollView(.horizontal, showsIndicators: false) {
                    HStack(spacing: 8) {
                        ForEach(POICategory.allCases) { category in
                            Button {
                                selectedPOICategory = category
                            } label: {
                                Label(category.displayTitle, systemImage: category.systemImage)
                                    .font(.subheadline.bold())
                            }
                            .buttonStyle(.borderedProminent)
                            .tint(selectedPOICategory == category ? color(for: category) : .gray.opacity(0.35))
                        }
                    }
                }

                HStack(spacing: 10) {
                    TextField("留空自动编号（如：208房间 / 一楼护理站）", text: $customPOIName)
                        .textFieldStyle(.roundedBorder)
                    Button {
                        coordinator.addQuickPOIAtCurrentPosition(
                            category: selectedPOICategory,
                            customName: customPOIName
                        )
                        customPOIName = ""
                    } label: {
                        Label("标记当前脚下", systemImage: "mappin.and.ellipse")
                            .font(.headline.bold())
                    }
                    .buttonStyle(.borderedProminent)
                    .tint(.orange)
                    .controlSize(.large)
                }

                if !coordinator.liveScannedPOIs.isEmpty {
                    Divider()
                    HStack {
                        Text("本次已标 POI（\(coordinator.liveScannedPOIs.count)）")
                            .font(.subheadline.bold())
                            .foregroundStyle(.secondary)
                        Spacer()
                        Button(role: .destructive) {
                            coordinator.undoLastPOI()
                        } label: {
                            Label("撤销上一个", systemImage: "arrow.uturn.backward")
                                .font(.caption.bold())
                        }
                        .buttonStyle(.bordered)
                        .controlSize(.small)
                    }

                    ForEach(coordinator.liveScannedPOIs.reversed()) { poi in
                        HStack(spacing: 10) {
                            Image(systemName: poi.category.systemImage)
                                .foregroundStyle(color(for: poi.category))
                            Text(poi.name)
                                .font(.subheadline.bold())
                            Text(poi.category.displayTitle)
                                .font(.caption)
                                .foregroundStyle(.secondary)
                            Spacer()
                            Button(role: .destructive) {
                                coordinator.deletePOI(id: poi.id)
                            } label: {
                                Label("删除", systemImage: "trash")
                                    .font(.caption.bold())
                            }
                            .buttonStyle(.bordered)
                            .controlSize(.small)
                        }
                        .padding(.vertical, 4)
                    }
                }
            }
            .padding(16)
            .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

            Button {
                Task { await coordinator.finishScanningAndSave() }
            } label: {
                HStack(spacing: 14) {
                    Image(systemName: "checkmark.circle.fill")
                        .font(.title)
                    VStack(alignment: .leading, spacing: 2) {
                        Text(coordinator.isResumingExistingMap ? "完成补扫并更新原地图" : "完成建图并保存查看 3D 效果")
                            .font(.title3.bold())
                        Text(coordinator.isResumingExistingMap
                             ? "合并新增房间/走廊网格、瘦身修边、覆盖保存并重新体检门洞连通"
                             : "自动降噪、2.5cm 视觉瘦身修边、保存至地图库并弹出 3D 沙盘")
                            .font(.caption)
                            .opacity(0.9)
                    }
                    Spacer()
                }
                .padding(18)
                .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)
            .tint(.green)
            .controlSize(.extraLarge)

            if coordinator.isResumingExistingMap {
                Button("取消本次补扫（保留原地图）", role: .destructive) {
                    Task { await coordinator.cancelResumeScanning() }
                }
                .buttonStyle(.bordered)
                .controlSize(.large)
            } else {
                Button("放弃本次扫描并返回地图库", role: .destructive) {
                    Task { await dismissImmersiveSpace() }
                }
                .buttonStyle(.bordered)
                .controlSize(.large)
            }
        }
    }

    private var processingSection: some View {
        HStack(spacing: 14) {
            ProgressView()
                .controlSize(.large)
            Text("正在处理 3D 语义网格、平滑法线与持久化存盘...")
                .font(.title3.bold())
        }
        .frame(maxWidth: .infinity)
        .padding(30)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 18))
    }

    // MARK: - 3. Dual-View Inspection Studio

    private var inspectionSection: some View {
        VStack(alignment: .leading, spacing: 18) {
            if let manifest = coordinator.activeManifest {
                // Map summary + rename + mode switch
                VStack(alignment: .leading, spacing: 12) {
                    HStack {
                        VStack(alignment: .leading, spacing: 3) {
                            Text(manifest.displayName)
                                .font(.title2.bold())
                            Text("\(String(format: "%.1f", manifest.estimatedFloorArea)) m² · 跨度 \(String(format: "%.1f", manifest.maxSpanMeters)) m · 降噪 \(coordinator.removedNoiseTriangles) 碎面 · NavMesh \(coordinator.navMeshPolygonCount) 区")
                                .font(.caption.monospacedDigit())
                                .foregroundStyle(.secondary)
                        }
                        Spacer()
                        Button {
                            renameMapText = manifest.displayName
                            showRenameMapSheet = true
                        } label: {
                            Label("重命名", systemImage: "pencil")
                        }
                        .buttonStyle(.bordered)
                    }

                    // Dual-view toggle buttons + Incremental Resume-Scan button
                    HStack(spacing: 10) {
                        Button {
                            coordinator.switchToMiniatureInspection()
                        } label: {
                            Label("3D 迷你沙盘", systemImage: "cube.transparent.fill")
                                .font(.headline)
                                .frame(maxWidth: .infinity)
                                .padding(.vertical, 8)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(coordinator.phase == .inspectingMiniature ? .teal : .gray.opacity(0.4))

                        Button {
                            Task { await coordinator.switchToRealScaleInspection() }
                        } label: {
                            Label("1:1 实景叠加", systemImage: "arkit")
                                .font(.headline)
                                .frame(maxWidth: .infinity)
                                .padding(.vertical, 8)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(coordinator.phase == .inspectingRealScale ? .green : .blue)

                        Button {
                            Task { await coordinator.startResumeScanningCurrentMap() }
                        } label: {
                            Label("继续补扫 / 扩图", systemImage: "plus.viewfinder")
                                .font(.headline)
                                .frame(maxWidth: .infinity)
                                .padding(.vertical, 8)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(.orange)
                    }

                    // Miniature turntable helper buttons
                    if coordinator.phase == .inspectingMiniature {
                        HStack(spacing: 10) {
                            Button {
                                coordinator.rotateMiniature(deltaYaw: -.pi / 6, deltaPitch: 0)
                            } label: {
                                Label("左转", systemImage: "rotate.left")
                            }
                            Button {
                                coordinator.rotateMiniature(deltaYaw: .pi / 6, deltaPitch: 0)
                            } label: {
                                Label("右转", systemImage: "rotate.right")
                            }
                            Button {
                                coordinator.scaleMiniature(multiplier: 1.2)
                            } label: {
                                Label("放大", systemImage: "plus.magnifyingglass")
                            }
                            Button {
                                coordinator.scaleMiniature(multiplier: 0.83)
                            } label: {
                                Label("缩小", systemImage: "minus.magnifyingglass")
                            }
                            Spacer()
                            Button("复位") {
                                coordinator.resetMiniatureView()
                            }
                        }
                        .buttonStyle(.bordered)
                    }
                }
                .padding(16)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

                // Navigation Foundation Health Check Card
                healthDiagnosticsCard(manifest: manifest)

                // 7 Semantic Layers + Overlay Toggles
                VStack(alignment: .leading, spacing: 10) {
                    Text("语义图层与连通性检视开关")
                        .font(.headline)

                    LazyVGrid(columns: [GridItem(.flexible()), GridItem(.flexible()), GridItem(.flexible())], spacing: 10) {
                        layerChip("地面", color: layerColor(.floor), isOn: $coordinator.layerFloorVisible)
                        layerChip("墙体", color: layerColor(.wall), isOn: $coordinator.layerWallVisible)
                        layerChip("门", color: layerColor(.door), isOn: $coordinator.layerDoorVisible)
                        layerChip("玻璃/窗", color: layerColor(.window), isOn: $coordinator.layerWindowVisible)
                        layerChip("家具", color: layerColor(.furniture), isOn: $coordinator.layerFurnitureVisible)
                        layerChip("楼梯", color: layerColor(.stairs), isOn: $coordinator.layerStairsVisible)
                        layerChip("天花板", color: layerColor(.ceiling), isOn: $coordinator.layerCeilingVisible)
                    }

                    Divider()

                    HStack(spacing: 10) {
                        layerChip("步行轨迹", color: .mint, isOn: $coordinator.showTrajectory)
                        layerChip("空间锚点", color: .cyan, isOn: $coordinator.showAnchors)
                        layerChip("POI 标牌", color: .orange, isOn: $coordinator.showPOIs)
                    }

                    Toggle("叠加 NavMesh 可通行区域预览（绿色检查门洞连通）", isOn: $coordinator.showNavMeshPreview)
                        .font(.subheadline.bold())
                        .tint(.green)
                }
                .padding(16)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

                // POI List + Highlight / Edit / Delete
                VStack(alignment: .leading, spacing: 10) {
                    HStack {
                        Text("目的地管理（\(manifest.pois.count) 个 POI）")
                            .font(.headline)
                        Spacer()
                        if coordinator.highlightedPOIID != nil {
                            Button("取消高亮") {
                                coordinator.selectAndHighlightPOI(nil)
                            }
                            .buttonStyle(.bordered)
                            .controlSize(.small)
                        }
                    }

                    if manifest.pois.isEmpty {
                        Text("本次建图暂未添加 POI。可切换至 1:1 实景模式补标，或新建扫描时随手打点。")
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                    } else {
                        ForEach(manifest.pois.sortedForDestinationList) { poi in
                            poiManagementRow(poi)
                        }
                    }
                    if !manifest.pois.duplicateNames.isEmpty {
                        Label("有重名地点：\(manifest.pois.duplicateNames.sorted().joined(separator: "、"))。请改名，否则导航和连通性报告会混淆。", systemImage: "exclamationmark.triangle.fill")
                            .font(.footnote)
                            .foregroundStyle(.orange)
                    }
                    Text(coordinator.phase == .inspectingRealScale
                         ? "绿色圆盘是导航终点。站到门内空地，在“更多”里点“设为导航终点”；老人常去的地方点 ☆ 设为常用，会排在目的地列表最前面。"
                         : "切到 1:1 实景后，可以站到现场设置导航终点、移动地点标注。")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
                .padding(16)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

                // Export .usdz / .obj + AirDrop ShareLink
                VStack(alignment: .leading, spacing: 12) {
                    Text("导出 3D 模型（供 Mac / Reality Composer Pro 查看）")
                        .font(.headline)

                    HStack(spacing: 12) {
                        Button {
                            Task { await coordinator.exportCurrentMapModels() }
                        } label: {
                            Label(
                                coordinator.isExportingModel ? "正在导出..." : "生成 .usdz 与 .obj 模型",
                                systemImage: "square.and.arrow.up.on.square"
                            )
                            .font(.headline)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(.indigo)
                        .disabled(coordinator.isExportingModel)

                        if let usdzURL = coordinator.exportedUSDZURL {
                            ShareLink(item: usdzURL) {
                                Label("分享 .usdz", systemImage: "arkit")
                                    .font(.headline)
                            }
                            .buttonStyle(.borderedProminent)
                            .tint(.teal)
                        }

                        if let objURL = coordinator.exportedOBJURL {
                            ShareLink(item: objURL) {
                                Label("分享 .obj", systemImage: "doc")
                                    .font(.headline)
                            }
                            .buttonStyle(.bordered)
                        }
                    }

                    if !coordinator.exportStatusText.isEmpty {
                        Text(coordinator.exportStatusText)
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                    }
                }
                .padding(16)
                .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))

                HStack(spacing: 12) {
                    Button {
                        coordinator.returnToLibrary()
                    } label: {
                        Label("返回地图库", systemImage: "folder")
                            .frame(maxWidth: .infinity)
                            .padding(.vertical, 8)
                    }
                    .buttonStyle(.bordered)
                    .controlSize(.large)

                    Button(role: .destructive) {
                        Task { await dismissImmersiveSpace() }
                    } label: {
                        Label("关闭 3D 空间", systemImage: "xmark.circle")
                            .frame(maxWidth: .infinity)
                            .padding(.vertical, 8)
                    }
                    .buttonStyle(.bordered)
                    .controlSize(.large)
                }
            }
        }
    }

    // MARK: - POI management row

    private func poiManagementRow(_ poi: NamedPOI) -> some View {
        let isSelected = coordinator.highlightedPOIID == poi.id
        let inRealScale = coordinator.phase == .inspectingRealScale
        return HStack(spacing: 12) {
            Button {
                coordinator.setPOIFavorite(id: poi.id, !poi.isFavorite)
            } label: {
                Image(systemName: poi.isFavorite ? "star.fill" : "star")
                    .foregroundStyle(poi.isFavorite ? .yellow : .secondary)
            }
            .buttonStyle(.borderless)
            .help(poi.isFavorite ? "取消常用" : "设为常用")

            Image(systemName: poi.category.systemImage)
                .font(.title3)
                .foregroundStyle(color(for: poi.category))
                .frame(width: 28)

            VStack(alignment: .leading, spacing: 2) {
                HStack(spacing: 6) {
                    Text(poi.name).font(.headline)
                    if !coordinator.isPOIReachable(poi) {
                        Text("未连通").font(.caption.bold()).foregroundStyle(.orange)
                    }
                }
                Text(poi.category.displayTitle + " · " + entranceText(poi))
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
            Spacer()

            Button(isSelected ? "已高亮" : "定位") {
                coordinator.selectAndHighlightPOI(isSelected ? nil : poi.id)
            }
            .buttonStyle(.borderedProminent)
            .tint(isSelected ? .orange : .gray.opacity(0.4))
            .controlSize(.small)

            Button {
                editPOINameText = poi.name
                editPOICategory = poi.category
                editingPOI = poi
            } label: {
                Image(systemName: "pencil")
            }
            .buttonStyle(.bordered)
            .controlSize(.small)

            Menu {
                Button {
                    coordinator.setPOIEntranceToCurrentPosition(id: poi.id)
                } label: {
                    Label("设为导航终点（站在此处）", systemImage: "figure.stand")
                }
                .disabled(!inRealScale)
                Button {
                    coordinator.movePOIToCurrentPosition(id: poi.id)
                } label: {
                    Label("把地点标注移到这里", systemImage: "mappin.and.ellipse")
                }
                .disabled(!inRealScale)
                if poi.entrancePositionInMap != nil {
                    Button {
                        coordinator.clearPOIEntrance(id: poi.id)
                    } label: {
                        Label("清除导航终点", systemImage: "arrow.uturn.backward")
                    }
                }
                Divider()
                Button(role: .destructive) {
                    coordinator.deletePOI(id: poi.id)
                } label: {
                    Label("删除", systemImage: "trash")
                }
            } label: {
                Image(systemName: "ellipsis.circle")
            }
            .menuStyle(.button)
            .buttonStyle(.bordered)
            .controlSize(.small)
        }
        .padding(10)
        .background(
            RoundedRectangle(cornerRadius: 12)
                .fill(isSelected ? color(for: poi.category).opacity(0.18) : Color.clear)
        )
    }

    private func entranceText(_ poi: NamedPOI) -> String {
        if let entrance = poi.entrancePositionInMap {
            return String(format: "导航终点：已设置（距标注 %.1f 米）", entrance.horizontalDistance(to: poi.positionInMap))
        }
        return "导航终点：同地点标注"
    }

    // MARK: - Sheets & Helpers

    private func poiEditSheet(poi: NamedPOI) -> some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("编辑 POI 标注")
                .font(.title2.bold())
            TextField("地点名称", text: $editPOINameText)
                .textFieldStyle(.roundedBorder)
            Picker("分类", selection: $editPOICategory) {
                ForEach(POICategory.allCases) { cat in
                    Label(cat.displayTitle, systemImage: cat.systemImage).tag(cat)
                }
            }
            .pickerStyle(.menu)
            let nameTaken = coordinator.isPOINameTaken(editPOINameText, excluding: poi.id)
            if nameTaken {
                Text("已有同名地点，请换一个名字（例如加上房号）。")
                    .font(.footnote)
                    .foregroundStyle(.orange)
            }
            HStack {
                Button("取消") { editingPOI = nil }
                    .buttonStyle(.bordered)
                Spacer()
                Button("保存修改") {
                    coordinator.updatePOI(id: poi.id, newName: editPOINameText, newCategory: editPOICategory)
                    editingPOI = nil
                }
                .buttonStyle(.borderedProminent)
                .disabled(nameTaken || editPOINameText.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty)
            }
        }
        .padding(24)
        .frame(width: 400)
    }

    private var renameMapSheet: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("重命名地图")
                .font(.title2.bold())
            TextField("输入地图名称", text: $renameMapText)
                .textFieldStyle(.roundedBorder)
            HStack {
                Button("取消") { showRenameMapSheet = false }
                    .buttonStyle(.bordered)
                Spacer()
                Button("保存") {
                    coordinator.renameActiveMap(to: renameMapText)
                    showRenameMapSheet = false
                }
                .buttonStyle(.borderedProminent)
            }
        }
        .padding(24)
        .frame(width: 380)
    }

    private func layerChip(_ title: String, color: Color, isOn: Binding<Bool>) -> some View {
        Button {
            isOn.wrappedValue.toggle()
        } label: {
            HStack(spacing: 6) {
                Circle()
                    .fill(isOn.wrappedValue ? color : .gray.opacity(0.4))
                    .frame(width: 10, height: 10)
                Text(title)
                    .font(.subheadline.bold())
            }
            .frame(maxWidth: .infinity)
            .padding(.vertical, 8)
        }
        .buttonStyle(.borderedProminent)
        .tint(isOn.wrappedValue ? color.opacity(0.32) : .gray.opacity(0.18))
    }

    private func metricCard(title: String, value: String) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(title)
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(value)
                .font(.title3.bold().monospacedDigit())
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(12)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
    }

    private func layerColor(_ layer: MapVisualLayer) -> Color {
        let c = layer.rgbColor
        return Color(red: Double(c.x), green: Double(c.y), blue: Double(c.z))
    }

    private func color(for category: POICategory) -> Color {
        let c = category.rgbColor
        return Color(red: Double(c.x), green: Double(c.y), blue: Double(c.z))
    }

    private func healthDiagnosticsCard(manifest: BuildingMapManifest) -> some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack {
                Label("导航地基自动体检", systemImage: "checkmark.shield.fill")
                    .font(.headline)
                Spacer()
                if let report = coordinator.navMeshHealthReport {
                    Text(report.isHealthy ? "状态良好" : "建议补扫")
                        .font(.caption.bold())
                        .padding(.horizontal, 10)
                        .padding(.vertical, 4)
                        .background((report.isHealthy ? Color.green : Color.orange).opacity(0.24), in: Capsule())
                        .foregroundStyle(report.isHealthy ? .green : .orange)
                }
            }

            if !coordinator.activeMapCompressionSummary.isEmpty {
                HStack(spacing: 8) {
                    Image(systemName: "cube.fill")
                        .foregroundStyle(.teal)
                    Text("视觉瘦身：\(coordinator.activeMapCompressionSummary)")
                        .font(.subheadline.monospacedDigit())
                }
            }

            if let report = coordinator.navMeshHealthReport {
                HStack(alignment: .top, spacing: 8) {
                    Image(systemName: report.isHealthy ? "point.topleft.down.to.point.bottomright.curvepath.fill" : "exclamationmark.triangle.fill")
                        .foregroundStyle(report.isHealthy ? .green : .orange)
                    VStack(alignment: .leading, spacing: 3) {
                        Text(report.summaryText)
                            .font(.subheadline.bold())
                            .fixedSize(horizontal: false, vertical: true)
                        Text("NavMesh \(report.polygonCount) 区 · 连通片 \(report.islandCount) 块 · 烘焙 \(String(format: "%.0f", coordinator.navMeshBakeMs)) ms")
                            .font(.caption.monospacedDigit())
                            .foregroundStyle(.secondary)
                    }
                }
            }

            // Live 1:1 anchor-chain alignment status
            HStack(spacing: 8) {
                Image(systemName: coordinator.isRealScaleAligned ? "scope" : "antenna.radiowaves.left.and.right")
                    .foregroundStyle(coordinator.isRealScaleAligned ? .green : .cyan)
                let totalAnchors = manifest.anchorNodes.count
                let matched = coordinator.matchedWorldAnchorCount
                if let dist = coordinator.nearestRelocalizeAnchorDistance, coordinator.isRealScaleAligned {
                    Text("1:1 锚点链：已对齐 · 识别 \(matched)/\(totalAnchors) 锚点 · 最近 \(String(format: "%.1f", dist)) m")
                        .font(.caption.monospacedDigit())
                        .foregroundStyle(.secondary)
                } else {
                    Text("空间锚点链：共保存 \(totalAnchors) 个锚点（当前视野识别 \(matched) 个）")
                        .font(.caption.monospacedDigit())
                        .foregroundStyle(.secondary)
                }
            }
        }
        .padding(16)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
    }

    private var statusBadgeColor: Color {
        switch coordinator.phase {
        case .library: return .blue
        case .scanning: return .cyan
        case .processing: return .purple
        case .inspectingMiniature: return .teal
        case .relocalizingForRealScale, .relocalizingForResumeScan: return .orange
        case .inspectingRealScale: return .green
        case .error: return .red
        }
    }
}
