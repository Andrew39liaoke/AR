import Foundation
import NursingHomeNavCore
import Observation
import RealityKit
import simd

/// Top-level coordinator for the Mapping-First studio:
/// Multi-map library -> Live semantic scanning + on-the-fly POI tagging + WorldAnchor chain
/// -> Cleaning, smooth-normal 6-layer construction & persistence
/// -> Dual-view 3D inspection (offline 0.65m miniature turntable + 1:1 relocalized overlay) + USDZ/OBJ export.
@MainActor
@Observable
final class AppCoordinator {
    enum Phase: Equatable {
        case library
        case scanning
        case processing
        case inspectingMiniature
        case relocalizingForRealScale
        case relocalizingForResumeScan
        case inspectingRealScale
        case error(String)

        var title: String {
            switch self {
            case .library: return "地图库"
            case .scanning: return "正在扫描建图"
            case .processing: return "正在生成 3D 地图"
            case .inspectingMiniature: return "3D 沙盘检视"
            case .relocalizingForRealScale: return "1:1 锚点对齐中"
            case .relocalizingForResumeScan: return "补扫锚点对齐中"
            case .inspectingRealScale: return "1:1 实景叠加"
            case .error: return "运行异常"
            }
        }
    }

    /// The app has two separate functions: building/editing maps, and walking navigation on a saved map.
    /// Navigation never installs the 3D semantic model; only the floor guidance and destination beacon.
    enum Mode: Equatable {
        case mapping
        case navigation
    }

    private enum PendingSpaceAction {
        case startNewScan
        case openSavedMap(UUID)
        case navigateSavedMap(UUID)
    }

    let sensing = ARKitSensingService()
    let recorder = BuildingMapRecorder()
    let navEngine = NativeNavMeshEngine()
    let workspaceRenderer = MapWorkspaceRenderer()
    let guideRenderer = NavigationGuideRenderer()
    /// "小导" robot that walks the route ahead of the user and talks.
    let companion = NavigationCompanion()

    private let mapStore = BuildingMapStore()
    private let meshCleaner = MeshCleaner()
    private let relocalizer = AnchorChainRelocalizer()
    private let modelExporter = MapModelExporter()
    private let connectivityAnalyzer = NavMeshConnectivityAnalyzer()
    private let pathProcessor = PathPostProcessor()
    private let maneuverBuilder = RouteManeuverBuilder()
    private let voice = NavigationVoice()

    // Observable UI state
    private(set) var phase: Phase = .library {
        didSet {
            // During a walk: log when guidance goes away (relocalizing) and comes back.
            if phase != oldValue, runRecorder != nil {
                runRecorder?.recordPhase(t: ProcessInfo.processInfo.systemUptime - runStartUptime, phase: "\(phase)")
            }
        }
    }
    private(set) var mode: Mode = .mapping

    /// Phase title as shown to the user, worded for the current function.
    var displayPhaseTitle: String {
        guard mode == .navigation else { return phase.title }
        switch phase {
        case .processing: return "正在加载地图"
        case .relocalizingForRealScale: return "正在定位"
        case .inspectingRealScale:
            if navigationHasArrived { return "已到达" }
            return navigationTargetID == nil ? "选择目的地" : "导航中"
        default: return phase.title
        }
    }
    private(set) var isImmersiveSpaceOpen = false
    /// Kept by the main window itself (it can also be closed, or opened from the Home View, by the user).
    var isMainWindowOpen = false
    /// Navigating, with everything needed on the head-anchored panel: the main window would only be in the way.
    var hidesMainWindow: Bool {
        guard mode == .navigation else { return false }
        switch phase {
        case .processing, .relocalizingForRealScale, .inspectingRealScale: return true
        default: return false
        }
    }
    private(set) var statusMessage: String = "点击“新建扫描地图”沿本层房间与走廊走一遍，或打开已保存的地图进行 3D 检视。"
    private(set) var savedMaps: [SavedMapListItem] = []

    // Live scanning metrics
    private(set) var scannedChunkCount: Int = 0
    private(set) var scannedPlaneCount: Int = 0
    private(set) var scannedTriangleCount: Int = 0
    private(set) var scannedFloorArea: Float = 0
    private(set) var scannedAnchorCount: Int = 0
    private(set) var scannedPOICount: Int = 0
    private(set) var liveScannedPOIs: [NamedPOI] = []
    private(set) var scannedRoomCount: Int = 0
    private(set) var ignoredRemovalCount: Int = 0

    var currentPOIs: [NamedPOI] {
        phase == .scanning ? liveScannedPOIs : (activeManifest?.pois ?? [])
    }

    // Inspected map state
    private(set) var activeManifest: BuildingMapManifest?
    private(set) var activeCleanedGeometry: CleanedBuildingGeometry?
    private(set) var highlightedPOIID: UUID?
    private(set) var removedNoiseTriangles: Int = 0
    private(set) var navMeshPolygonCount: Int = 0
    private(set) var navMeshBakeMs: Double = 0
    private(set) var navMeshHealthReport: NavMeshHealthReport?
    private(set) var matchedRelocalizeAnchorID: UUID?
    private(set) var matchedWorldAnchorCount: Int = 0
    private(set) var nearestRelocalizeAnchorDistance: Float?
    private(set) var isRealScaleAligned: Bool = false

    // 1:1 walking navigation
    private(set) var navigationTargetID: UUID?
    private(set) var navigationTargetName: String?
    private(set) var navigationInstruction: String = ""
    private(set) var navigationRemainingMeters: Float = 0
    /// Straight-line distance / direction in the last ~2 m (nil otherwise).
    private(set) var navigationFinalApproach: FinalApproach?
    private(set) var navigationHasArrived = false
    private(set) var isComputingRoute = false
    var isNavigating: Bool { navigationTargetID != nil && !navigationHasArrived }
    /// The goal being walked to: a saved destination, or a spot picked on the floor miniature.
    private var navigationDestination: NamedPOI?

    // Stacked floor miniature (叠层小楼模型) while navigating; any walkable spot on it can be picked as the goal.
    let floorMiniature = FloorMiniatureRenderer()
    /// The scanned rooms for the miniature (沙盘) of the map last baked or navigated; read from the map's cache, or
    /// made from the scan in the background.
    private var sandboxWork: (mapID: UUID, task: Task<StoreySandbox?, Never>)?
    private let frames = FrameRecorder()
    /// How smooth the last navigation was, with and without the miniature.
    private(set) var frameSummary: FrameSummary?
    private(set) var isFloorMiniatureShown = false
    /// Hidden while the user is on the stairs (it would cover the steps).
    private(set) var isFloorMiniatureHiddenOnStairs = false
    private(set) var pickedDestination: MiniaturePick?
    /// Bumped when a route being computed must no longer be started (navigation ended, another goal chosen).
    private var routeRequest = 0
    /// Everything done on the miniature since it was opened, written to disk as it happens.
    private var miniatureLog: (writer: MiniatureLogWriter, openedAt: TimeInterval)?
    /// "选择目的地" pressed: the building is unfolded and locked, and a tap on a storey chooses the goal.
    private(set) var isMiniatureChoosing = false
    /// The marker being dragged while choosing: which storey, the map X, Z it started from, where the hand
    /// started, and how far it moves with the hand (a marker already set moves at half speed, to fine-tune it).
    private var miniatureDrag: (storey: Int, base: SIMD2<Float>, hand: SIMD2<Float>, gain: Float, inLoupe: Bool)?
    /// The storey laid out facing the user while choosing; nil for the whole building.
    private(set) var openStoreyLabel: String?
    /// Miniature taps made while no run log is open; handed to the next run's log.
    private var pendingMiniatureTaps: [(uptime: TimeInterval, tap: NavigationRunLog.MiniatureTap)] = []
    private var navigationOnStairs = false
    private var lastMiniatureUpdate: TimeInterval = 0
    var canStartNavigation: Bool { mode == .navigation && phase == .inspectingRealScale && isRealScaleAligned && navMeshRegion != nil }

    var isResumingExistingMap: Bool {
        recorder.isResumingExistingMap
    }

    var activeMapCompressionSummary: String {
        guard let cleaned = activeCleanedGeometry, cleaned.rawVisualTriangleCount > 0 else {
            return ""
        }
        let rawK = Double(cleaned.rawVisualTriangleCount) / 10000.0
        let optK = Double(cleaned.optimizedVisualTriangleCount) / 10000.0
        let vertK = Double(cleaned.optimizedVisualVertexCount) / 10000.0
        return String(
            format: "%.1f万 → %.1f万面（-%d%% · %.1f万共享顶点）",
            rawK,
            optK,
            cleaned.visualTriangleReductionPercent,
            vertK
        )
    }

    // Layer toggles bound to UI
    var layerFloorVisible: Bool = true { didSet { workspaceRenderer.setLayer(.floor, visible: layerFloorVisible) } }
    var layerWallVisible: Bool = true { didSet { workspaceRenderer.setLayer(.wall, visible: layerWallVisible) } }
    var layerDoorVisible: Bool = true { didSet { workspaceRenderer.setLayer(.door, visible: layerDoorVisible) } }
    var layerWindowVisible: Bool = true { didSet { workspaceRenderer.setLayer(.window, visible: layerWindowVisible) } }
    var layerFurnitureVisible: Bool = true { didSet { workspaceRenderer.setLayer(.furniture, visible: layerFurnitureVisible) } }
    var layerStairsVisible: Bool = true { didSet { workspaceRenderer.setLayer(.stairs, visible: layerStairsVisible) } }
    var layerCeilingVisible: Bool = false { didSet { workspaceRenderer.setLayer(.ceiling, visible: layerCeilingVisible) } }
    var showTrajectory: Bool = true { didSet { workspaceRenderer.showTrajectory = showTrajectory } }
    var showAnchors: Bool = true { didSet { workspaceRenderer.showAnchors = showAnchors } }
    var showPOIs: Bool = true { didSet { workspaceRenderer.showPOIs = showPOIs } }
    /// Shows the "小导" companion robot while navigating.
    var showCompanion: Bool = true {
        didSet {
            companion.isEnabled = showCompanion
            if showCompanion, let session = navigationSession, !navigationHasArrived, let targetID = navigationTargetID {
                companion.start(
                    route: session.route,
                    maneuvers: session.maneuvers,
                    targetName: session.targetName,
                    targetID: targetID,
                    pois: currentPOIs,
                    floorHeight: floorHeightSampler()
                )
            }
        }
    }
    var showNavMeshPreview: Bool = false { didSet { workspaceRenderer.showNavMeshPreview = showNavMeshPreview } }
    var showRealScaleModel: Bool = true { didSet { workspaceRenderer.showRealScaleModel = showRealScaleModel } }
    /// Resume scanning shows the saved map as a light unlit floor / wall overlay; this switches to the full model.
    var showFullModelDuringResume: Bool = false { didSet { workspaceRenderer.showFullModelDuringResume = showFullModelDuringResume } }

    // Model export URLs (ready for ShareLink AirDrop)
    private(set) var exportedUSDZURL: URL?
    private(set) var exportedOBJURL: URL?
    private(set) var isExportingModel: Bool = false
    private(set) var exportStatusText: String = ""

    private var pendingAction: PendingSpaceAction?
    private var currentWorldFromMap: simd_float4x4 = matrix_identity_float4x4
    /// Last 1:1 alignment per map within the current ARKit session (same world origin). Re-entering
    /// navigation / 1:1 view for that map reuses it instead of waiting for WorldAnchors again.
    private var sessionAlignments: [UUID: (generation: Int, worldFromMap: simd_float4x4, anchorID: UUID?)] = [:]
    private var relocalizeStartedAt: Date?
    private var relocalizeHintShown = false
    /// Progress shown while waiting for the saved anchors to line up (nil when not relocalizing).
    private(set) var relocalizationProgress: RelocalizationProgress?
    /// Floor error of the last alignment rejected by the height check (cleared when no anchor is tracked).
    private var lastRejectedFloorOffset: Float?
    private var lastRelocalizeVoiceKey: String?
    private var alignmentSnapshots: [NavMeshDebugExporter.AlignmentSnapshot] = []
    private var lastAlignmentSnapshotUptime: TimeInterval = 0
    /// Since when the live anchor alignment has failed the floor-height check while inspecting (nil = passing).
    private var implausibleAlignmentSince: TimeInterval?
    /// Baked NavMesh split into main floor / cut-off floor / furniture-top islands.
    private var navMeshRegion: NavMeshWalkableRegion?
    private var backgroundLoopTask: Task<Void, Never>?
    private var isDroppingAnchor = false
    private var isStartingResumeScan = false
    private var navigationSession: NavigationSession?
    /// Stairs guidance of the current route, and the irregular-step reminders on it (S1).
    private var activeStairPlan: StairGuidePlanner.Plan?
    private var stairCautions = StairCautionTracker(plan: nil)
    /// S2: one step counter per staircase of the route.
    private var stairCounters: [StairStepCounter] = []
    /// Distance along the route at the last navigation update (for the run log's prompt events).
    private var lastRouteAlong: Float?
    /// A stairs caution kept on the HUD for a few seconds after it was said.
    private var stairCautionHUD: (text: String, until: TimeInterval)?
    /// The staircase just announced, for the HUD once no turn is left before it.
    private var stairShapeHUD: String?
    private var lastUserFloorPosition: SIMD3<Float>?

    // Navigation test logs (Documents/NavLogs)
    private let navLogStore = NavigationLogStore.defaultStore()
    /// Run logs are written in the background, one after the other.
    private var navLogWriting: Task<Void, Never>?
    private var runRecorder: NavigationRunRecorder?
    private var runStartUptime: TimeInterval = 0
    /// Relocalization info for the first walk after entering navigation.
    private var pendingRelocalizeInfo: (seconds: Double?, reused: Bool)?
    private(set) var navigationRunLogs: [NavigationRunLog] = []
    private(set) var exportedNavLogURL: URL?
    /// Ground-truth error of the current walk once "标记实际到达点" was tapped.
    private(set) var currentGroundTruthError: Float?
    var hasActiveRunLog: Bool { runRecorder != nil }
    var navigationRunSummary: NavigationRunSummary { NavigationRunSummary(runs: navigationRunLogs) }

    init() {
        workspaceRenderer.realScaleRoot.addChild(guideRenderer.root)
        workspaceRenderer.realScaleRoot.addChild(companion.root)
        workspaceRenderer.workspaceRoot.addChild(floorMiniature.root)
        companion.speak = { [weak self] text, priority in self?.voice.speak(text, priority: priority) }
        voice.onSpeak = { [weak self] text, outcome in
            guard let self, self.runRecorder != nil else { return }
            var interrupted = false, muted = false, skipped = false
            switch outcome {
            case .spoken(let cutOff): interrupted = cutOff
            case .muted: muted = true
            case .skipped: skipped = true
            }
            self.runRecorder?.recordSpeech(t: ProcessInfo.processInfo.systemUptime - self.runStartUptime, text: text,
                                           along: self.lastRouteAlong, interruptedPrevious: interrupted, muted: muted, skipped: skipped)
        }
        wireSensingCallbacks()
        refreshSavedMaps()
        Task { frameSummary = await FrameRecorder.latestSummary() ?? frameSummary }
    }

    // MARK: - Map Library Operations

    func refreshSavedMaps() {
        savedMaps = mapStore.listSavedMaps()
    }

    func prepareNewScanAction() {
        pendingAction = .startNewScan
    }

    func prepareOpenSavedMapAction(mapID: UUID) {
        pendingAction = .openSavedMap(mapID)
    }

    func prepareNavigateSavedMapAction(mapID: UUID) {
        pendingAction = .navigateSavedMap(mapID)
    }

    func deleteSavedMap(mapID: UUID) {
        do {
            try mapStore.delete(mapID: mapID)
            if activeManifest?.mapID == mapID {
                returnToLibrary()
            }
            refreshSavedMaps()
            statusMessage = "已删除所选地图。"
        } catch {
            statusMessage = "删除失败：\(error.localizedDescription)"
        }
    }

    func renameActiveMap(to newName: String) {
        let trimmed = newName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty, let mapID = activeManifest?.mapID else { return }
        if let updated = try? mapStore.updateManifest(mapID: mapID, mutate: { $0.displayName = trimmed }) {
            activeManifest = updated
            refreshSavedMaps()
            statusMessage = "地图已重命名为“\(trimmed)”。"
        }
    }

    // MARK: - Immersive Space Lifecycle

    func onImmersiveSpaceOpened() async {
        isImmersiveSpaceOpen = true
        let action = pendingAction ?? .startNewScan
        pendingAction = nil

        switch action {
        case .startNewScan:
            await beginScanning()
        case .openSavedMap(let mapID):
            await loadAndInspectSavedMap(mapID: mapID)
        case .navigateSavedMap(let mapID):
            await enterNavigation(mapID: mapID)
        }
    }

    private func frameUpdated() {
        guard mode == .navigation, phase == .inspectingRealScale else {
            frames.pause()
            return
        }
        let shown = isFloorMiniatureShown && !isFloorMiniatureHiddenOnStairs
        if shown, floorMiniature.isGliding, let pose = sensing.sampleDevicePose().pose {
            _ = floorMiniature.follow(headPose: pose, now: ProcessInfo.processInfo.systemUptime)
        }
        frames.tick(miniature: !shown ? .hidden : (floorMiniature.hasSandbox ? .sandbox : .slabs)) { sensing.sampleDevicePose().pose?.translation }
    }

    private func finishFrameLog() {
        frames.finish { [weak self] summary in
            if let summary { self?.frameSummary = summary }
        }
    }

    func onImmersiveSpaceClosed() {
        finishFrameLog()
        isImmersiveSpaceOpen = false
        mode = .mapping
        stopNavigation(silently: true)
        stopBackgroundLoop()
        sensing.stop()
        workspaceRenderer.clearAllMapVisuals()
        phase = .library
        refreshSavedMaps()
        statusMessage = "已返回地图库。"
    }

    func returnToLibrary() {
        finishFrameLog()
        stopNavigation(silently: true)
        closeFloorMiniature()
        floorMiniature.clear()
        pendingMiniatureTaps = []
        stopBackgroundLoop()
        workspaceRenderer.clearAllMapVisuals()
        recorder.reset()
        activeManifest = nil
        activeCleanedGeometry = nil
        navMeshRegion = nil
        navMeshHealthReport = nil
        exportedUSDZURL = nil
        exportedOBJURL = nil
        exportStatusText = ""
        highlightedPOIID = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        matchedWorldAnchorCount = 0
        nearestRelocalizeAnchorDistance = nil
        isStartingResumeScan = false
        phase = .library
        mode = .mapping
        refreshSavedMaps()
        statusMessage = "已返回地图库，可选择地图开始导航，或新建/编辑地图。"
    }

    // MARK: - Scanning Workflow

    func beginScanning() async {
        mode = .mapping
        stopNavigation(silently: true)
        stopBackgroundLoop()
        workspaceRenderer.clearAllMapVisuals()
        navEngine.reset(from: workspaceRenderer.navigationRoot)
        recorder.reset()
        activeManifest = nil
        activeCleanedGeometry = nil
        navMeshRegion = nil
        navMeshHealthReport = nil
        exportedUSDZURL = nil
        exportedOBJURL = nil
        exportStatusText = ""
        highlightedPOIID = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        matchedWorldAnchorCount = 0
        nearestRelocalizeAnchorDistance = nil
        isStartingResumeScan = false
        syncScanStats()

        do {
            try await sensing.start(includeSceneReconstruction: true)
            phase = .scanning
            statusMessage = "请佩戴 Vision Pro 沿本层各房间与走廊慢步走一遍；可用右下角随身面板随时标 POI 或完成保存。"
            startScanningLoop()
        } catch {
            phase = .error(error.localizedDescription)
            statusMessage = error.localizedDescription
        }
    }

    /// Starts incremental resume-scanning / map expansion on top of the currently loaded map.
    /// Aligns to the saved WorldAnchor chain first if not already aligned at 1:1.
    func startResumeScanningCurrentMap() async {
        guard let manifest = activeManifest else { return }
        stopNavigation(silently: true)

        if isRealScaleAligned {
            await enterResumeScanning(mapID: manifest.mapID, worldFromMap: currentWorldFromMap)
            return
        }

        guard !manifest.anchorNodes.isEmpty else {
            statusMessage = "该地图未记录空间锚点，无法对齐原坐标系进行补扫。"
            return
        }

        if !sensing.isRunning {
            try? await sensing.start(includeSceneReconstruction: false)
        }
        workspaceRenderer.setInspectionMode(miniature: false, realScale: false)
        phase = .relocalizingForResumeScan
        statusMessage = "请原地缓慢环视四周 2～5 秒，对齐已有空间锚点后将自动开启补扫扩图..."
        await sensing.syncAllWorldAnchors()
        tryRelocalizeRealScale(using: sensing.liveTrackedWorldAnchors)
        startInspectionHUDLoop()
    }

    /// Aborts incremental resume-scanning without overwriting the saved map and returns to 3D miniature view.
    func cancelResumeScanning() async {
        guard recorder.isResumingExistingMap, activeManifest != nil else {
            returnToLibrary()
            return
        }
        stopBackgroundLoop()
        recorder.reset()
        isStartingResumeScan = false
        try? await sensing.start(includeSceneReconstruction: false)
        workspaceRenderer.cancelResumeScanningVisuals()
        switchToMiniatureInspection()
        statusMessage = "已取消本次补扫，保留原地图数据不变。"
    }

    private func enterResumeScanning(mapID: UUID, worldFromMap: simd_float4x4) async {
        guard !isStartingResumeScan else { return }
        isStartingResumeScan = true
        defer { isStartingResumeScan = false }

        stopBackgroundLoop()
        phase = .processing
        statusMessage = "正在载入原地图网格与锚点链，准备开启增量补扫..."

        do {
            let store = mapStore
            let loaded = try await Task.detached(priority: .userInitiated) {
                try store.load(mapID: mapID)
            }.value

            recorder.resumeFromSavedMap(loaded, worldFromMap: worldFromMap)
            currentWorldFromMap = worldFromMap
            isRealScaleAligned = true
            syncScanStats()

            try await sensing.start(includeSceneReconstruction: true)
            workspaceRenderer.beginResumeScanningVisuals(
                mapOriginTransform: worldFromMap,
                existingTrajectory: recorder.walkedTrajectory,
                existingAnchors: recorder.anchorNodes,
                existingPOIs: recorder.pois
            )
            phase = .scanning
            statusMessage = "已进入「补扫 / 扩图」模式（叠加至“\(loaded.manifest.displayName)”）：半透明为已扫区域，青色为新增网格。可直接走入漏扫角落或新房间！"
            startScanningLoop()
        } catch {
            phase = .error("启动补扫失败：\(error.localizedDescription)")
            statusMessage = "启动补扫失败：\(error.localizedDescription)"
        }
    }

    func addQuickPOIAtCurrentPosition(category: POICategory, customName: String? = nil) {
        let device = sensing.sampleDevicePose()
        guard device.isTracked, let pose = device.pose else {
            statusMessage = "暂未获取稳定头显位姿，请原地稍停后再标点。"
            return
        }

        if phase == .scanning {
            _ = recorder.establishOriginIfNeeded(from: pose)
            let poi = recorder.addPOI(
                name: customName,
                category: category,
                headPoseInWorld: pose,
                roomID: sensing.currentRoomID
            )
            workspaceRenderer.appendLivePOIPin(poi)
            syncScanStats()
            statusMessage = "已标记：\(poi.name)（共 \(recorder.poiCount) 个 POI）。"

            // Drop a nearby persisted WorldAnchor at this POI if none is within 2.5m.
            let posInMap = recorder.worldToMapPosition(pose.translation)
            let nearestDist = recorder.anchorNodes.map { simd_distance($0.positionInMap, posInMap) }.min() ?? .greatestFiniteMagnitude
            if nearestDist >= 2.5 && !isDroppingAnchor {
                Task { @MainActor [weak self] in
                    await self?.dropPersistentAnchor(at: pose, kind: .poi)
                }
            }
        } else if phase == .inspectingRealScale, let manifest = activeManifest, isRealScaleAligned {
            let mapFromWorld = simd_inverse(currentWorldFromMap)
            let headInMap4 = mapFromWorld * SIMD4(pose.translation, 1)
            let headInMap = SIMD3(headInMap4.x, headInMap4.y, headInMap4.z)
            let floors = activeCleanedGeometry?.floors ?? manifest.floors
            let floor = FloorTopology.nearestFloor(toY: headInMap.y - 1.55, floors: floors)
            let floorY = floor?.baseElevationY ?? (headInMap.y - 1.55)
            let trimmed = customName?.trimmingCharacters(in: .whitespacesAndNewlines) ?? ""
            var number = manifest.pois.filter { $0.category == category }.count + 1
            while isPOINameTaken("\(category.displayTitle) \(number)", excluding: nil) { number += 1 }
            let resolvedName = trimmed.isEmpty ? "\(category.displayTitle) \(number)" : trimmed
            if isPOINameTaken(resolvedName, excluding: nil) {
                statusMessage = "已有名为“\(resolvedName)”的地点，请换一个名字。"
                return
            }

            let newPOI = NamedPOI(
                name: resolvedName,
                category: category,
                floorID: floor?.id ?? 1,
                roomID: sensing.currentRoomID,
                positionInMap: SIMD3(headInMap.x, floorY, headInMap.z)
            )
            if let updated = try? mapStore.updateManifest(mapID: manifest.mapID, mutate: { $0.pois.append(newPOI) }) {
                activeManifest = updated
                highlightedPOIID = newPOI.id
                workspaceRenderer.updatePOIs(updated.pois, highlightedID: newPOI.id)
                refreshNavMeshHealthReport()
                refreshSavedMaps()
                statusMessage = "已在 1:1 实景中补标：\(newPOI.name) 并自动保存。"
            }
        }
    }

    func finishScanningAndSave() async {
        guard phase == .scanning else { return }
        stopBackgroundLoop()
        phase = .processing
        statusMessage = "正在补齐存量网格、清除浮空噪点、计算平滑法线并保存地图..."
        // Per-stage timings: printed to the console ("[Save] ...") and appended to
        // Documents/NavMeshDebug/<mapID>_save_timing.json, to see where a slow save spends its time.
        var stageStart = Date()
        let saveStart = stageStart
        var stages: [NavMeshDebugExporter.SaveTiming.Stage] = []
        func endStage(_ name: String, next status: String? = nil) {
            let ms = Date().timeIntervalSince(stageStart) * 1000
            print(String(format: "[Save] %@ %.0f ms", name, ms))
            stages.append(.init(name: name, milliseconds: ms.rounded()))
            stageStart = Date()
            if let status { statusMessage = status }
        }

        let snapshot = await sensing.captureAllExistingMeshChunks()
        recorder.mergeSnapshot(snapshot.chunks, alreadyInMapSpace: snapshot.inMapSpace)
        let rooms = sensing.snapshotRooms(mapFromWorld: recorder.mapFromWorld)
        syncScanStats()
        endStage("capture \(snapshot.chunks.count) live chunks", next: "正在合并补扫与原地图网格...")

        let (inheritedChunks, freshChunks) = recorder.partitionedChunks()
        let planesCopy = Array(recorder.floorPlanes.values)
        let trajectoryCopy = recorder.walkedTrajectory
        let cleaner = meshCleaner

        // Resume scans: faces re-observed this session replace the saved copy of the same surface,
        // so the bundle does not keep two overlapping meshes (bigger files, doubled-up surfaces).
        let dedup = await Task.detached(priority: .userInitiated) {
            ResumeScanDeduplicator().deduplicate(inherited: inheritedChunks, fresh: freshChunks)
        }.value
        let chunksCopy = dedup.chunks
        endStage("dedup", next: "正在清除噪点、生成分层模型...")

        let cleaned = await Task.detached(priority: .userInitiated) {
            cleaner.clean(
                chunks: chunksCopy,
                planes: planesCopy,
                walkedTrajectory: trajectoryCopy,
                rooms: rooms
            )
        }.value
        endStage("clean \(chunksCopy.count) chunks", next: "正在写入地图文件...")

        guard !cleaned.layeredMeshes.isEmpty else {
            phase = .error("未采集到足够的室内三维网格，请返回重新走动扫描。")
            statusMessage = "建图网格为空，请重试。"
            return
        }

        let formatter = DateFormatter()
        formatter.dateFormat = "MM-dd HH:mm"
        let defaultName = "室内地图 \(formatter.string(from: Date()))"
        let draftManifest = recorder.makeManifest(displayName: defaultName, cleaned: cleaned, rooms: rooms)

        do {
            let store = mapStore
            let savedManifest = try await Task.detached(priority: .userInitiated) {
                try store.save(manifest: draftManifest, chunks: chunksCopy, planes: planesCopy)
            }.value
            endStage("write", next: "正在生成可通行区域...")

            // Silently bake NavMesh connectivity preview (0.06m cells / 0.28m radius / 0.22m climb).
            let bakedRegion = await bakeNavMeshRegion(from: cleaned, trajectory: trajectoryCopy, manifest: savedManifest)
            endStage("navmesh", next: "正在生成 3D 模型...")

            let wasResuming = recorder.isResumingExistingMap
            activeManifest = savedManifest
            activeCleanedGeometry = cleaned
            navMeshRegion = bakedRegion
            removedNoiseTriangles = cleaned.removedNoiseTriangles
            currentWorldFromMap = recorder.mapOriginTransform
            isRealScaleAligned = true
            matchedRelocalizeAnchorID = savedManifest.anchorNodes.first?.worldAnchorID
            rememberAlignment()
            recorder.reset()
            refreshNavMeshHealthReport()

            workspaceRenderer.updateRealScaleTransform(currentWorldFromMap)
            // Map is saved; if the user left while the meshes were generating there is nothing to show.
            guard await workspaceRenderer.installInspectedMap(
                cleaned: cleaned,
                manifest: savedManifest,
                navMeshRegion: bakedRegion,
                headPoseInWorld: sensing.sampleDevicePose().pose
            ) else { return }
            applyAllLayerVisibilityToRenderer()
            workspaceRenderer.setInspectionMode(miniature: true, realScale: false)
            endStage("install visuals")
            let totalMs = Date().timeIntervalSince(saveStart) * 1000
            print(String(format: "[Save] total %.0f ms", totalMs))
            NavMeshDebugExporter.exportSaveTiming(
                mapID: savedManifest.mapID,
                timing: .init(
                    savedAt: Date(),
                    wasResuming: wasResuming,
                    chunkCount: chunksCopy.count,
                    rawTriangleCount: chunksCopy.reduce(0) { $0 + $1.faceCount },
                    trajectoryPointCount: trajectoryCopy.count,
                    stages: stages,
                    totalMilliseconds: totalMs.rounded()
                )
            )

            refreshSavedMaps()
            phase = .inspectingMiniature
            let verb = wasResuming ? "已补扫并更新" : "已保存"
            let replacedNote = dedup.removedInheritedFaces > 0
                ? " · 重扫替换旧网格 \(dedup.removedInheritedFaces / 1000)k 面"
                : ""
            statusMessage = "\(verb)“\(savedManifest.displayName)”（\(String(format: "%.1f", savedManifest.estimatedFloorArea)) m² · \(savedManifest.pois.count) 个 POI · 面数压缩 -\(cleaned.visualTriangleReductionPercent)%\(replacedNote)）。"
            startInspectionHUDLoop()
        } catch {
            phase = .error("保存地图失败：\(error.localizedDescription)")
            statusMessage = "保存失败：\(error.localizedDescription)"
        }
    }

    // MARK: - Load & Dual-View Inspection

    func loadAndInspectSavedMap(mapID: UUID) async {
        mode = .mapping
        stopNavigation(silently: true)
        stopBackgroundLoop()
        workspaceRenderer.clearAllMapVisuals()
        phase = .processing
        exportedUSDZURL = nil
        exportedOBJURL = nil
        exportStatusText = ""
        highlightedPOIID = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        matchedWorldAnchorCount = 0
        nearestRelocalizeAnchorDistance = nil
        navMeshRegion = nil
        navMeshHealthReport = nil
        statusMessage = "正在加载已保存的 3D 语义地图..."

        do {
            let (loaded, cleaned, bakedRegion) = try await loadCleanAndBake(mapID: mapID)

            guard await workspaceRenderer.installInspectedMap(
                cleaned: cleaned,
                manifest: loaded.manifest,
                navMeshRegion: bakedRegion,
                headPoseInWorld: sensing.sampleDevicePose().pose
            ) else { return }
            applyAllLayerVisibilityToRenderer()
            workspaceRenderer.setInspectionMode(miniature: true, realScale: false)

            phase = .inspectingMiniature
            statusMessage = "已加载“\(loaded.manifest.displayName)”——随时可在眼前 360° 检视 3D 沙盘，或点击“切 1:1 实景”贴合现场空间。"
            startInspectionHUDLoop()
        } catch {
            phase = .error("加载地图失败：\(error.localizedDescription)")
            statusMessage = "加载失败：\(error.localizedDescription)"
        }
    }

    /// Loads a saved map, cleans it and bakes + classifies the NavMesh; sets the active-map state.
    private func loadCleanAndBake(mapID: UUID) async throws -> (LoadedBuildingMap, CleanedBuildingGeometry, NavMeshWalkableRegion?) {
        let store = mapStore
        let cleaner = meshCleaner
        let (loaded, cleaned) = try await Task.detached(priority: .userInitiated) {
            let loaded = try store.load(mapID: mapID)
            let cleaned = cleaner.clean(
                chunks: loaded.chunks,
                planes: loaded.planes,
                walkedTrajectory: loaded.manifest.walkedTrajectory,
                rooms: loaded.manifest.rooms
            )
            return (loaded, cleaned)
        }.value

        // Start lightweight WorldTracking (no live mesh overhead) for HUD positioning & ready for 1:1 relocalization.
        if !sensing.isRunning {
            try? await sensing.start(includeSceneReconstruction: false)
        }

        let bakedRegion = await bakeNavMeshRegion(from: cleaned, trajectory: loaded.manifest.walkedTrajectory, manifest: loaded.manifest)

        activeManifest = loaded.manifest
        activeCleanedGeometry = cleaned
        navMeshRegion = bakedRegion
        removedNoiseTriangles = cleaned.removedNoiseTriangles
        refreshNavMeshHealthReport()
        return (loaded, cleaned, bakedRegion)
    }

    // MARK: - Navigation Function (separate from mapping)

    /// Fast path for navigation: manifest + cached NavMesh polygons only (no geometry decode, no cleaning,
    /// no RealityKit bake). `nil` when the map changed since the cache was written or no cache exists.
    private func loadCachedNavigation(mapID: UUID) async -> (BuildingMapManifest, NavMeshWalkableRegion, NavMeshPathfinder)? {
        let store = mapStore
        return await Task.detached(priority: .userInitiated) { () -> (BuildingMapManifest, NavMeshWalkableRegion, NavMeshPathfinder)? in
            guard let manifest = try? store.loadManifest(mapID: mapID),
                  let cache = store.loadNavMeshCache(mapID: mapID, sourceKey: store.navMeshSourceKey(mapID: mapID, manifest: manifest)),
                  !cache.polygons.isEmpty else { return nil }
            let region = NavMeshWalkableRegion(
                vertices: cache.vertexPositions,
                polygonIndices: cache.polygons,
                floorElevations: cache.floorElevations,
                trajectory: manifest.walkedTrajectory.map(\.positionInMap)
            )
            return (manifest, region, NavMeshPathfinder(region: region, connections: manifest.floorConnections ?? []))
        }.value
    }

    /// Opens a saved map for walking navigation only: no 3D model, no miniature. Loads + bakes, then
    /// relocalizes against the saved anchors; once aligned the user picks a destination.
    func enterNavigation(mapID: UUID) async {
        stopNavigation(silently: true)
        closeFloorMiniature()
        floorMiniature.clear()   // another map: rebuilt on first use
        pendingMiniatureTaps = []
        stopBackgroundLoop()
        workspaceRenderer.clearAllMapVisuals()
        mode = .navigation
        frames.start { [weak self] in self?.frameUpdated() }
        phase = .processing
        highlightedPOIID = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        matchedWorldAnchorCount = 0
        nearestRelocalizeAnchorDistance = nil
        navMeshRegion = nil
        navMeshHealthReport = nil
        statusMessage = "正在加载地图并生成可通行区域..."

        do {
            let loadStart = Date()
            let manifest: BuildingMapManifest
            let region: NavMeshWalkableRegion?
            if let (cachedManifest, cachedRegion, pathfinder) = await loadCachedNavigation(mapID: mapID) {
                navEngine.setWalkableRegion(cachedRegion, pathfinder: pathfinder)
                activeManifest = cachedManifest
                activeCleanedGeometry = nil
                navMeshRegion = cachedRegion
                navMeshPolygonCount = cachedRegion.polygons.count
                refreshNavMeshHealthReport()
                if !sensing.isRunning {
                    try? await sensing.start(includeSceneReconstruction: false)
                }
                manifest = cachedManifest
                region = cachedRegion
            } else {
                statusMessage = "首次导航此地图：正在生成可通行区域（之后会直接使用缓存）..."
                let (loaded, _, bakedRegion) = try await loadCleanAndBake(mapID: mapID)
                manifest = loaded.manifest
                region = bakedRegion
            }
            print(String(format: "[Nav] map ready in %.0f ms", Date().timeIntervalSince(loadStart) * 1000))
            if let region, sandboxWork?.mapID != manifest.mapID {
                prepareSandbox(manifest: manifest, region: region, cleaned: nil)
            }
            guard region != nil else {
                phase = .error("该地图没有生成可通行区域，无法导航。请先在建图中补扫地面。")
                statusMessage = "该地图没有可通行区域，无法导航。"
                return
            }
            guard !manifest.anchorNodes.isEmpty else {
                phase = .error("该地图没有保存空间锚点，无法在现场定位。")
                statusMessage = "该地图没有空间锚点，无法导航。"
                return
            }
            if manifest.pois.isEmpty {
                statusMessage = "这张地图还没有目的地（POI），请先到“建图”里标注房间。"
            }

            // Same map already aligned in this ARKit session: the world origin has not changed, reuse it.
            navigationRunLogs.removeAll { $0.mapID != manifest.mapID }
            Task { await refreshNavigationRunLogs() }
            NavigationCompanion.prepare()
            loadStairPlanes(mapID: manifest.mapID)
            if restoreSessionAlignment(mapID: manifest.mapID) {
                pendingRelocalizeInfo = (nil, true)
                statusMessage = manifest.pois.isEmpty ? statusMessage : "已沿用本次定位结果，请选择目的地。"
                startInspectionHUDLoop()
                return
            }

            phase = .relocalizingForRealScale
            beginRelocalizeTiming()
            if !manifest.pois.isEmpty {
                statusMessage = "正在定位：请站在已扫描过的区域，原地缓慢环视四周 2～5 秒。"
            }
            await sensing.syncAllWorldAnchors()
            tryRelocalizeRealScale(using: sensing.liveTrackedWorldAnchors)
            startInspectionHUDLoop()
        } catch {
            phase = .error("加载地图失败：\(error.localizedDescription)")
            statusMessage = "加载失败：\(error.localizedDescription)"
        }
    }

    func switchToMiniatureInspection() {
        guard activeManifest != nil else { return }
        stopNavigation(silently: true)
        workspaceRenderer.positionMiniatureInFrontOfUser(headPose: sensing.sampleDevicePose().pose, force: false)
        workspaceRenderer.setInspectionMode(miniature: true, realScale: false)
        phase = .inspectingMiniature
        statusMessage = "当前为 3D 迷你沙盘模式：可直接捏合拖拽旋转、缩放，或在主面板开关各语义图层。"
        startInspectionHUDLoop()
    }

    func switchToRealScaleInspection() async {
        guard let manifest = activeManifest else { return }
        if !sensing.isRunning {
            try? await sensing.start(includeSceneReconstruction: false)
        }

        if isRealScaleAligned {
            workspaceRenderer.updateRealScaleTransform(currentWorldFromMap)
            workspaceRenderer.setInspectionMode(miniature: false, realScale: true)
            phase = .inspectingRealScale
            statusMessage = "已切换为 1:1 实景语义叠加（已对齐真实空间）。"
            startInspectionHUDLoop()
            return
        }

        guard !manifest.anchorNodes.isEmpty else {
            statusMessage = "该地图未记录空间锚点，暂仅支持 3D 沙盘检视。"
            return
        }

        if restoreSessionAlignment(mapID: manifest.mapID) {
            statusMessage = "已沿用本次定位结果切换为 1:1 实景语义叠加。"
            startInspectionHUDLoop()
            return
        }

        workspaceRenderer.setInspectionMode(miniature: false, realScale: false)
        phase = .relocalizingForRealScale
        beginRelocalizeTiming()
        statusMessage = "请原地缓慢环视四周 2～5 秒，匹配已保存的 \(manifest.anchorNodes.count) 个空间锚点..."
        await sensing.syncAllWorldAnchors()
        tryRelocalizeRealScale(using: sensing.liveTrackedWorldAnchors)
        startInspectionHUDLoop()
    }

    func rotateMiniature(deltaYaw: Float, deltaPitch: Float) {
        workspaceRenderer.rotateMiniature(deltaYaw: deltaYaw, deltaPitch: deltaPitch)
    }

    func scaleMiniature(multiplier: Float) {
        workspaceRenderer.scaleMiniature(multiplier: multiplier)
    }

    func resetMiniatureView() {
        workspaceRenderer.resetMiniatureView(headPose: sensing.sampleDevicePose().pose)
    }

    // MARK: - POI Editing & Highlighting

    func selectAndHighlightPOI(_ poiID: UUID?) {
        highlightedPOIID = poiID
        workspaceRenderer.highlightPOI(poiID)
    }

    func updatePOI(id: UUID, newName: String, newCategory: POICategory) {
        let trimmed = newName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty, let mapID = activeManifest?.mapID else { return }
        guard !isPOINameTaken(trimmed, excluding: id) else {
            statusMessage = "已有名为“\(trimmed)”的地点，请换一个名字。"
            return
        }
        if let updated = try? mapStore.updateManifest(mapID: mapID, mutate: { manifest in
            if let idx = manifest.pois.firstIndex(where: { $0.id == id }) {
                manifest.pois[idx].name = trimmed
                manifest.pois[idx].category = newCategory
            }
        }) {
            activeManifest = updated
            workspaceRenderer.updatePOIs(updated.pois, highlightedID: highlightedPOIID)
            refreshNavMeshHealthReport()
            refreshSavedMaps()
            statusMessage = "已更新标注“\(trimmed)”。"
        }
    }

    func undoLastPOI() {
        if phase == .scanning {
            guard let removed = recorder.removeLastPOI() else { return }
            workspaceRenderer.removeLivePOIPin(id: removed.id)
            syncScanStats()
            statusMessage = "已撤销标注“\(removed.name)”。"
            return
        }
        guard let lastID = activeManifest?.pois.last?.id else { return }
        deletePOI(id: lastID)
    }

    func deletePOI(id: UUID) {
        if phase == .scanning {
            guard let removed = recorder.removePOI(id: id) else { return }
            workspaceRenderer.removeLivePOIPin(id: removed.id)
            syncScanStats()
            statusMessage = "已删除标注“\(removed.name)”。"
            return
        }

        guard let mapID = activeManifest?.mapID else { return }
        if let updated = try? mapStore.updateManifest(mapID: mapID, mutate: { manifest in
            manifest.pois.removeAll { $0.id == id }
        }) {
            activeManifest = updated
            if highlightedPOIID == id { highlightedPOIID = nil }
            if navigationTargetID == id { stopNavigation(silently: true) }
            workspaceRenderer.updatePOIs(updated.pois, highlightedID: highlightedPOIID)
            refreshNavMeshHealthReport()
            refreshSavedMaps()
            statusMessage = "已删除该 POI 标注。"
        }
    }

    // MARK: - 1:1 Walking Navigation

    /// POIs that the health report did not flag as cut off from the main walkway.
    func isPOIReachable(_ poi: NamedPOI) -> Bool {
        guard let report = navMeshHealthReport else { return true }
        return !report.unreachablePOINames.contains(poi.name) && !report.offMeshPOINames.contains(poi.name)
    }

    func startNavigation(to poiID: UUID) async {
        guard let poi = currentPOIs.first(where: { $0.id == poiID }) else { return }
        await startNavigation(to: poi)
    }

    /// Navigates to a saved destination or to a spot picked on the floor miniature (not in `currentPOIs`).
    private func startNavigation(to poi: NamedPOI) async {
        guard canStartNavigation else {
            statusMessage = "请先切换到 1:1 实景并完成锚点对齐，再开始导航。"
            return
        }
        guard !isComputingRoute else { return }
        guard let feet = currentUserFloorPosition() else {
            statusMessage = "暂时无法确定你脚下的可通行地面，请走到走廊或房间空地再试。"
            return
        }

        if NavigationSession.Configuration().isAlreadyAt(poi.navigationTarget, feet: feet) {
            discardPickedDestination()
            statusMessage = "你已经在“\(poi.name)”附近了。"
            voice.speak("您已经在\(poi.name)附近")
            return
        }

        // The new route first: a walk under way is only given up once there is something to replace it with.
        routeRequest += 1
        let request = routeRequest
        statusMessage = "正在规划去“\(poi.name)”的路线…"
        var clock = StartClock()
        isComputingRoute = true
        let raw = await navEngine.computePath(from: feet, to: poi.navigationTarget)
        isComputingRoute = false
        guard request == routeRequest else { return } // ended, or another goal chosen meanwhile
        guard canStartNavigation else {
            statusMessage = "定位刚刚中断，请重新定位后再去“\(poi.name)”。"
            return
        }

        let isSwitching = isNavigating
        guard let raw, let built = buildRoute(raw) else {
            let reason = navEngine.lastFailureReason ?? "未找到可通行路线"
            logMiniature(.failed) { $0.name = poi.name; $0.result = poi.navigationTarget; $0.note = reason }
            discardPickedDestination()
            if isSwitching, let current = navigationTargetName {
                statusMessage = "无法改去“\(poi.name)”：\(reason)。继续前往“\(current)”。"
                voice.speak("暂时无法到达\(poi.name)，我们继续去\(current)")
            } else {
                statusMessage = "无法导航到“\(poi.name)”：\(reason)。"
                voice.speak("暂时无法到达\(poi.name)")
            }
            return
        }
        let (route, maneuvers) = built
        clock.mark("path")

        finishRunLog(outcome: .cancelled)
        clock.mark("last log")
        guideRenderer.clear()
        companion.clear()
        voice.clearWaiting()
        holdNavigationButtons()
        navigationTargetID = poi.id
        navigationTargetName = poi.name
        navigationDestination = poi
        pickedDestination = nil
        floorMiniature.setPick(poi.navigationTarget)
        if isMiniatureChoosing {
            // Chosen: the building can be turned again and shows the way.
            isMiniatureChoosing = false
            openStoreyLabel = nil
            floorMiniature.setChoosing(false)
        }
        navigationHasArrived = false
        navigationFinalApproach = nil
        highlightedPOIID = poi.id
        logMiniature(.navigate) {
            $0.name = poi.name
            $0.result = poi.navigationTarget
            $0.note = String(format: "route %.1f m, ends (%.2f, %.2f, %.2f)", route.totalLength,
                             route.rawPoints.last?.x ?? 0, route.rawPoints.last?.y ?? 0, route.rawPoints.last?.z ?? 0)
        }

        clock.mark("clear")

        navigationSession = NavigationSession(
            targetID: poi.id,
            targetName: poi.name,
            route: route,
            maneuvers: maneuvers,
            now: ProcessInfo.processInfo.systemUptime
        )
        guideRenderer.show(route: route, maneuvers: maneuvers, targetName: poi.name, floorHeight: floorHeightSampler(),
                           stairPlan: prepareStairGuidance(for: route))
        clock.mark("arrows")
        floorMiniature.setRoute(route.rawPoints)
        clock.mark("miniature")
        companion.start(
            route: route,
            maneuvers: maneuvers,
            targetName: poi.name,
            targetID: poi.id,
            pois: currentPOIs,
            floorHeight: floorHeightSampler()
        )
        clock.mark("companion")
        if let mapID = activeManifest?.mapID {
            NavMeshDebugExporter.exportRoute(mapID: mapID, target: poi.name, start: feet, goal: poi.navigationTarget, path: route.rawPoints, worldFromMap: currentWorldFromMap)
        }
        if let manifest = activeManifest {
            let relocalize = pendingRelocalizeInfo ?? (nil, true)
            pendingRelocalizeInfo = nil
            runStartUptime = ProcessInfo.processInfo.systemUptime
            currentGroundTruthError = nil
            runRecorder = NavigationRunRecorder(
                mapID: manifest.mapID,
                mapName: manifest.displayName,
                targetID: poi.id,
                targetName: poi.name,
                targetPosition: poi.navigationTarget,
                startPosition: feet,
                route: route.rawPoints,
                routeLength: route.totalLength,
                relocalizeSeconds: relocalize.seconds,
                reusedAlignment: relocalize.reused
            )
            runRecorder?.recordPhase(t: 0, phase: "\(phase)")
            for pending in pendingMiniatureTaps {
                let tap = pending.tap
                runRecorder?.recordMiniatureTap(NavigationRunLog.MiniatureTap(
                    t: pending.uptime - runStartUptime, storey: tap.storey, tapped: tap.tapped, result: tap.result, poiName: tap.poiName))
            }
            pendingMiniatureTaps = []
            lastRouteAlong = 0
            saveRunLog()
        }
        clock.mark("log")
        navigationRemainingMeters = route.totalLength
        navigationInstruction = "直行"
        statusMessage = "开始导航：前往“\(poi.name)”，约 \(Int(route.totalLength.rounded())) 米。"
        let meters = max(1, Int(route.totalLength.rounded()))
        if isSwitching {
            // Changed the goal mid-walk (e.g. on the miniature): no fresh greeting.
            if companion.isActive {
                companion.say("好的，改去\(poi.name)，大约\(meters)米，跟我来")
            } else {
                voice.speak("好的，改去\(poi.name)，约\(meters)米")
            }
        } else if companion.isActive {
            companion.say(companion.greeting(remainingMeters: route.totalLength))
        } else {
            voice.speak("开始导航，前往\(poi.name)，约\(meters)米")
        }
        clock.mark("speech")
        runRecorder?.recordStart(clock.steps)
    }

    // MARK: - Stacked floor miniature (叠层小楼模型)

    /// Shows / hides the hand-held miniature of all storeys (built from the navigation mesh on first use).
    func toggleFloorMiniature() async {
        if isFloorMiniatureShown {
            closeFloorMiniature()
            return
        }
        guard mode == .navigation, let region = navMeshRegion, let manifest = activeManifest else {
            statusMessage = "完成定位后才能查看楼层小模型。"
            return
        }
        if floorMiniature.model == nil {
            guard let model = StackedFloorModel(region: region, floors: manifest.floors, size: 0.28) else {
                statusMessage = "这张地图没有可以显示的楼层地面。"
                return
            }
            floorMiniature.install(model: model, connections: manifest.floorConnections ?? [], pois: currentPOIs)
            floorMiniature.setRoute(navigationSession?.route.rawPoints)
            floorMiniature.setPick(navigationDestination?.navigationTarget)
            showSandboxOnMiniature(mapID: manifest.mapID)
        }
        if let pose = sensing.sampleDevicePose().pose {
            floorMiniature.place(headPose: pose)
            updateFloorMiniature(headPose: pose, force: true)
        }
        let x = currentWorldFromMap.columns.0
        floorMiniature.resetView(mapYaw: atan2(-x.z, x.x))
        isMiniatureChoosing = false
        openStoreyLabel = nil
        isFloorMiniatureShown = true
        openMiniatureLog()
        floorMiniature.setVisible(!isFloorMiniatureHiddenOnStairs)
        statusMessage = "小楼在左下方：拖动可以转动，双手捏合可以缩放。要选去处，请点右下角的“选择目的地”。"
    }

    /// Cuts the scan into storeys for the miniature, off the main actor and without holding anything up. Uses the
    /// map's cache when there is one; a map saved by an older version is cleaned once more and then cached.
    /// - Parameter cleaned: the cleaned scan when it was just made, which then replaces any cache.
    private func prepareSandbox(manifest: BuildingMapManifest, region: NavMeshWalkableRegion, cleaned: CleanedBuildingGeometry?) {
        let store = mapStore, cleaner = meshCleaner
        sandboxWork = (manifest.mapID, Task.detached(priority: .utility) {
            let start = Date()
            if cleaned == nil, let cached = store.loadSandbox(mapID: manifest.mapID, manifest: manifest) {
                print(String(format: "[Sandbox] %d triangles from the cache in %.0f ms", cached.triangleCount, Date().timeIntervalSince(start) * 1000))
                return cached
            }
            guard let model = StackedFloorModel(region: region, floors: manifest.floors) else { return nil }
            var layers = cleaned?.layeredMeshes
            if layers == nil, let loaded = try? store.load(mapID: manifest.mapID) {
                layers = cleaner.clean(chunks: loaded.chunks, planes: loaded.planes, walkedTrajectory: loaded.manifest.walkedTrajectory,
                                       rooms: loaded.manifest.rooms).layeredMeshes
            }
            guard let layers else { return nil }
            let sandbox = StoreySandbox(layers: layers, model: model, region: region, connections: manifest.floorConnections ?? [])
            store.saveSandbox(sandbox, mapID: manifest.mapID, manifest: manifest)
            print(String(format: "[Sandbox] %d triangles made in %.0f ms", sandbox.triangleCount, Date().timeIntervalSince(start) * 1000))
            return sandbox
        })
    }

    /// Puts the scanned rooms on the miniature once they are ready; until then it shows plain coloured slabs.
    private func showSandboxOnMiniature(mapID: UUID) {
        guard let work = sandboxWork, work.mapID == mapID, let region = navMeshRegion else { return }
        Task {
            let start = Date()
            guard let sandbox = await work.task.value, await floorMiniature.show(sandbox, region: region) else { return }
            let note = String(format: "%d triangles, shown after %.0f ms", sandbox.triangleCount, Date().timeIntervalSince(start) * 1000)
            print("[Sandbox] \(note)")
            logMiniature(.sandbox) { $0.note = note }
        }
    }

    /// "选择目的地" on the HUD: shows the building if need be, ready for choosing.
    /// For a moment after a walk starts the panel takes no taps: it has just changed under the finger, and a second
    /// touch on "开始导航" would land on one of the new buttons.
    private(set) var isNavigationJustStarted = false
    private var buttonHold: Task<Void, Never>?

    private func holdNavigationButtons() {
        isNavigationJustStarted = true
        buttonHold?.cancel()
        buttonHold = Task { [weak self] in
            try? await Task.sleep(for: .seconds(1.5))
            guard !Task.isCancelled else { return }
            self?.isNavigationJustStarted = false
        }
    }

    func chooseDestinationOnMiniature() async {
        guard !isNavigationJustStarted else { return }
        if !isFloorMiniatureShown { await toggleFloorMiniature() }
        setMiniatureChoosing(true)
    }

    /// Locks the building to choose a spot on any storey, or ("取消") lets it go again.
    func setMiniatureChoosing(_ choosing: Bool) {
        guard isFloorMiniatureShown, !isFloorMiniatureHiddenOnStairs || !choosing, choosing != isMiniatureChoosing else { return }
        isMiniatureChoosing = choosing
        openStoreyLabel = nil
        miniatureDrag = nil
        if !choosing {
            routeRequest += 1
            discardPickedDestination()
        }
        floorMiniature.setChoosing(choosing)
        logMiniature(.choose) { $0.note = choosing ? "on" : "off" }
        if choosing { statusMessage = "" }   // the panel says what to do
    }

    /// Lays a storey out facing the user, or (nil) goes back to the whole building. What was chosen is dropped: it
    /// must never be confirmed from a storey it is not on.
    func openMiniatureStorey(_ index: Int?) {
        guard isMiniatureChoosing, index != floorMiniature.openStorey, let model = floorMiniature.model else { return }
        miniatureDrag = nil
        routeRequest += 1
        discardPickedDestination()
        floorMiniature.open(index)
        openStoreyLabel = index.map { model.storeys[$0].label }
        logMiniature(.storey) { $0.storey = openStoreyLabel }
        statusMessage = ""
    }

    func zoomFloorMiniature(multiplier: Float) { floorMiniature.zoom(by: multiplier) }

    func floorMiniatureZoomEnded() { logMiniature(.zoom) { $0.note = "pinch" } }

    /// Map direction (X, Z) the user is facing.
    private func userHeadingInMap(_ pose: simd_float4x4) -> SIMD2<Float> {
        let f = simd_inverse(currentWorldFromMap) * SIMD4(-SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z), 0)
        let ahead = SIMD2(f.x, f.z)
        return simd_length(ahead) > 1e-3 ? simd_normalize(ahead) : SIMD2(0, -1)
    }

    func closeFloorMiniature() {
        if isFloorMiniatureShown { logMiniature(.close) }
        isMiniatureChoosing = false
        openStoreyLabel = nil
        miniatureDrag = nil
        floorMiniature.setChoosing(false)
        miniatureLog = nil
        isFloorMiniatureShown = false
        isFloorMiniatureHiddenOnStairs = false
        discardPickedDestination()
        floorMiniature.setVisible(false)
    }

    private func openMiniatureLog() {
        do {
            let documents = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            miniatureLog = (try MiniatureLogWriter(rootURL: documents), ProcessInfo.processInfo.systemUptime)
        } catch {
            miniatureLog = nil
            print("[Miniature] log not opened: \(error)")
        }
        logMiniature(.open) {
            $0.name = activeManifest?.displayName
            $0.note = "map \(activeManifest?.mapID.uuidString ?? "-")"
        }
    }

    /// Writes one miniature event to disk at once, with the model's turn, zoom and place and the user's head.
    private func logMiniature(_ kind: MiniatureEvent.Kind, _ fill: (inout MiniatureEvent) -> Void = { _ in }) {
        guard let log = miniatureLog else { return }
        var event = MiniatureEvent(t: ProcessInfo.processInfo.systemUptime - log.openedAt, kind: kind)
        event.yaw = floorMiniature.turnDegrees
        event.zoom = floorMiniature.zoom
        event.mmPerMeter = floorMiniature.mmPerMeter
        event.model = floorMiniature.root.position
        if let pose = sensing.sampleDevicePose().pose {
            event.head = pose.translation
            event.headYaw = atan2(pose.columns.2.x, pose.columns.2.z) * 180 / .pi
        }
        fill(&event)
        do { try log.writer.append(event) } catch { print("[Miniature] log not written: \(error)") }
    }

    /// Drops the goal waiting for confirmation (its marker too); a walk under way keeps its own goal and route.
    private func discardPickedDestination() {
        guard pickedDestination != nil else { return }
        pickedDestination = nil
        floorMiniature.setPick(navigationDestination?.navigationTarget)
    }

    /// User position, walking direction and placement, ~5 Hz; hidden on the stairs so it never covers the steps.
    private func updateFloorMiniature(headPose pose: simd_float4x4, force: Bool = false) {
        guard isFloorMiniatureShown || force else { return }
        let now = ProcessInfo.processInfo.systemUptime
        guard force || now - lastMiniatureUpdate >= 0.2 else { return }
        lastMiniatureUpdate = now
        if navigationOnStairs != isFloorMiniatureHiddenOnStairs {
            isFloorMiniatureHiddenOnStairs = navigationOnStairs
            floorMiniature.setVisible(isFloorMiniatureShown && !navigationOnStairs)
            // An unconfirmed goal would keep covering the stairs guidance on the HUD.
            if navigationOnStairs { setMiniatureChoosing(false) }
            if !navigationOnStairs {
                floorMiniature.place(headPose: pose)
            }
        }
        guard !navigationOnStairs else { return }
        let head4 = simd_inverse(currentWorldFromMap) * SIMD4(pose.translation, 1)
        let feet = userFeet(headInMap: SIMD3(head4.x, head4.y, head4.z)) ?? lastUserFloorPosition
        floorMiniature.setUser(feet, ahead: userHeadingInMap(pose))
        if let why = floorMiniature.follow(headPose: pose, now: now) { logMiniature(.moved) { $0.note = why } }
    }

    /// A tap on the building (`point` in the panel's frame): while looking, the same as "选择目的地"; while choosing,
    /// the goal. Whatever was chosen before is replaced, or dropped when this tap gives no goal.
    func handleFloorMiniatureTap(on entity: Entity, at point: SIMD3<Float>, source: String) {
        guard isFloorMiniatureShown, !isFloorMiniatureHiddenOnStairs else { return }
        guard isMiniatureChoosing else {
            setMiniatureChoosing(true)
            return
        }
        guard !floorMiniature.isMoving else { return }
        if entity === floorMiniature.loupe.disc { return tapLoupe(at: point, source: source) }
        guard let index = floorMiniature.storey(of: entity), let model = floorMiniature.model else { return }
        let opened = floorMiniature.openStorey
        // A storey's sign, or the small building beside an opened storey.
        if floorMiniature.isLabel(entity) || (opened != nil && opened != index) { return openMiniatureStorey(index) }
        let storey = model.storeys[index], at = SIMD2(point.x, point.y)
        guard let region = navMeshRegion, let tapped = miniatureMapPoint(storey: index, at: point) else { return }
        // On the whole building the storey opens as well, so that the spot can be seen and corrected.
        defer { if opened == nil { openWithPick(index) } }
        if let poi = floorMiniature.poi(storey: index, at: tapped) {
            logMiniatureTap(storey: storey.label, tapped: nil, result: poi.navigationTarget, poiName: poi.name)
            logMiniature(.tap) {
                $0.storey = storey.label; $0.result = poi.navigationTarget; $0.name = poi.name
                $0.board = at; $0.hitHeight = point.z; $0.note = source + ", pin"
            }
            choose(poi.navigationTarget, tapped: nil, storey: index, poi: poi)
            return
        }
        let goal = model.goal(storey: index, at: SIMD2(tapped.x, tapped.z), region: region, maxDistance: 1.2)
        logMiniatureTap(storey: storey.label, tapped: tapped, result: goal, poiName: nil)
        logMiniature(.tap) {
            $0.storey = storey.label; $0.tapped = tapped; $0.result = goal
            $0.board = at; $0.hitHeight = point.z; $0.note = source
        }
        guard let goal else {
            routeRequest += 1
            discardPickedDestination()
            statusMessage = "这里走不到，请点在亮色地面上。"
            return
        }
        choose(goal, tapped: tapped, storey: index, poi: nil)
    }

    /// Opens a storey on which a spot has just been chosen (or not: then only the storey).
    private func openWithPick(_ index: Int) {
        let picked = pickedDestination
        openMiniatureStorey(index)
        guard let picked else {
            statusMessage = "刚才点的地方走不到，请点在亮色地面上。"
            return
        }
        pickedDestination = picked
        floorMiniature.setPick(picked.point, magnified: .centered)
    }

    /// A tap in the magnifier: the goal is there; the picture stays, so that the next tap can correct it again.
    private func tapLoupe(at point: SIMD3<Float>, source: String) {
        guard let index = floorMiniature.openStorey, let model = floorMiniature.model, let region = navMeshRegion,
              let xz = loupePoint(at: point) else { return }
        let goal = model.goal(storey: index, at: xz, region: region, maxDistance: 0.5)
        let tapped = SIMD3(xz.x, model.storeys[index].baseY, xz.y)
        logMiniatureTap(storey: model.storeys[index].label, tapped: tapped, result: goal, poiName: nil)
        logMiniature(.tap) {
            $0.storey = model.storeys[index].label; $0.tapped = tapped; $0.result = goal; $0.note = source + ", loupe"
        }
        // The spot chosen before stays: it is still the one marked.
        guard let goal else {
            statusMessage = "这里走不到，请点在亮色地面上。"
            return
        }
        choose(goal, tapped: tapped, storey: index, poi: nil, magnified: .still)
    }

    private func loupePoint(at point: SIMD3<Float>, clamped: Bool = false) -> SIMD2<Float>? {
        guard let eye = sensing.sampleDevicePose().pose?.translation else { return nil }
        return floorMiniature.loupePoint(seenAt: point, eye: eye, clamped: clamped)
    }

    /// The spot of a storey the user sees at `point` (in the panel's frame).
    private func miniatureMapPoint(storey: Int, at point: SIMD3<Float>) -> SIMD3<Float>? {
        guard let eye = sensing.sampleDevicePose().pose?.translation else { return nil }
        return floorMiniature.mapPoint(storey: storey, seenAt: point, eye: eye)
    }

    private func choose(_ point: SIMD3<Float>, tapped: SIMD3<Float>?, storey index: Int, poi: NamedPOI?,
                        magnified: FloorMiniatureRenderer.Magnifying = .centered) {
        guard let model = floorMiniature.model, let mapID = activeManifest?.mapID else { return }
        let storey = model.storeys[index]
        let name = poi?.name ?? StackedFloorModel.destinationName(for: point, storeyLabel: storey.label, pois: currentPOIs)
        let picked = MiniaturePick(mapID: mapID, floorID: storey.floorID, storeyLabel: storey.label, name: name,
                                   tapped: tapped, point: point, poiID: poi?.id)
        guard picked != pickedDestination else { return }
        routeRequest += 1 // a route still being computed was for the previous choice
        pickedDestination = picked
        statusMessage = ""
        floorMiniature.setPick(point, magnified: magnified)
    }

    /// A drag on the building has begun (`hand` in the panel's frame). On an opened storey it moves the marker: the
    /// one already set if it was taken hold of, else one put where the finger went down. In the magnifier it always
    /// moves the marker, by as much as the hand moves on the enlarged picture. The whole building is turned.
    func beginFloorMiniatureDrag(on entity: Entity, at hand: SIMD3<Float>) {
        miniatureDrag = nil
        guard isMiniatureChoosing, !floorMiniature.isMoving, let index = floorMiniature.openStorey, let model = floorMiniature.model else { return }
        if entity === floorMiniature.loupe.disc {
            guard let picked = pickedDestination, let at = loupePoint(at: hand, clamped: true) else { return }
            miniatureDrag = (index, SIMD2(picked.point.x, picked.point.z), at, 1, true)
            return
        }
        guard floorMiniature.storey(of: entity) == index, !floorMiniature.isLabel(entity) else { return }
        guard let start = miniatureMapPoint(storey: index, at: hand) else { return }
        let at = SIMD2(start.x, start.z)
        if let picked = pickedDestination, picked.floorID == model.storeys[index].floorID,
           picked.point.horizontalDistance(to: start) * floorMiniature.mmPerMeter <= 30 {
            miniatureDrag = (index, SIMD2(picked.point.x, picked.point.z), at, 0.5, false)
        } else {
            miniatureDrag = (index, at, at, 1, false)
        }
    }

    func dragFloorMiniature(previous: SIMD3<Float>, to: SIMD3<Float>) {
        guard isFloorMiniatureShown, !isFloorMiniatureHiddenOnStairs else { return }
        guard floorMiniature.openStorey != nil else {
            floorMiniature.turn(by: SIMD2(to.x - previous.x, to.y - previous.y))
            return
        }
        guard let drag = miniatureDrag, let model = floorMiniature.model, let region = navMeshRegion else { return }
        let seen = drag.inLoupe ? loupePoint(at: to, clamped: true) : miniatureMapPoint(storey: drag.storey, at: to).map { SIMD2($0.x, $0.z) }
        guard let seen else { return }
        let xz = drag.base + (seen - drag.hand) * drag.gain
        // Off the floor the marker waits at the edge nearest the finger.
        guard let goal = model.goal(storey: drag.storey, at: xz, region: region, maxDistance: 1.5) else { return }
        choose(goal, tapped: nil, storey: drag.storey, poi: nil, magnified: drag.inLoupe ? .still : .following)
    }

    func floorMiniatureDragEnded() {
        if floorMiniature.openStorey != nil {
            if let drag = miniatureDrag {
                // The magnifier comes along once the marker is let go.
                if let picked = pickedDestination { floorMiniature.setPick(picked.point, magnified: .centered) }
                logMiniature(.adjust) {
                    $0.storey = pickedDestination?.storeyLabel
                    $0.tapped = SIMD3(drag.base.x, pickedDestination?.point.y ?? 0, drag.base.y)
                    $0.result = pickedDestination?.point
                    $0.note = drag.inLoupe ? "loupe" : drag.gain < 1 ? "marker moved" : "marker put"
                }
            }
        } else {
            floorMiniature.turnEnded()
            logMiniature(.rotate) { $0.note = "drag" }
        }
        miniatureDrag = nil
    }

    private func logMiniatureTap(storey: String, tapped: SIMD3<Float>?, result: SIMD3<Float>?, poiName: String?) {
        let now = ProcessInfo.processInfo.systemUptime
        if runRecorder != nil {
            runRecorder?.recordMiniatureTap(NavigationRunLog.MiniatureTap(
                t: now - runStartUptime, storey: storey, tapped: tapped, result: result, poiName: poiName))
            saveRunLog()
        } else {
            let tap = NavigationRunLog.MiniatureTap(t: 0, storey: storey, tapped: tapped, result: result, poiName: poiName)
            pendingMiniatureTaps = Array((pendingMiniatureTaps + [(now, tap)]).suffix(30))
        }
    }

    func confirmPickedDestination() async {
        guard let picked = pickedDestination else { return }
        let hidden = !isFloorMiniatureShown || isFloorMiniatureHiddenOnStairs || !isMiniatureChoosing
        if let problem = picked.problem(mapID: activeManifest?.mapID, isHidden: hidden) {
            logMiniature(.rejected) { $0.storey = picked.storeyLabel; $0.name = picked.name; $0.note = "\(problem)" }
            discardPickedDestination()
            statusMessage = "刚才选的位置已失效，请重新点选。"
            return
        }
        if let id = picked.poiID {
            guard let poi = currentPOIs.first(where: { $0.id == id }) else {
                discardPickedDestination()
                statusMessage = "这个目的地已被删除，请重新选择。"
                return
            }
            guard simd_distance(poi.navigationTarget, picked.point) < 0.05 else {
                discardPickedDestination()
                statusMessage = "“\(poi.name)”的位置已更新，请重新选择。"
                return
            }
            logMiniature(.confirm) { $0.storey = picked.storeyLabel; $0.name = poi.name; $0.result = picked.point }
            await startNavigation(to: poi)
        } else {
            logMiniature(.confirm) { $0.storey = picked.storeyLabel; $0.name = picked.name; $0.result = picked.point }
            await startNavigation(to: NamedPOI(name: picked.name, category: .custom, floorID: picked.floorID, positionInMap: picked.point))
        }
    }

    /// Ends navigation (user tapped "结束导航" / "完成", or the map/mode changed).
    func stopNavigation(silently: Bool = false) {
        finishRunLog(outcome: silently ? .interrupted : .cancelled)
        let wasActive = navigationTargetID != nil
        routeRequest += 1
        navigationSession = nil
        navigationTargetID = nil
        navigationTargetName = nil
        navigationDestination = nil
        navigationOnStairs = false
        floorMiniature.setRoute(nil)
        floorMiniature.setPick(pickedDestination?.point)
        navigationInstruction = ""
        navigationRemainingMeters = 0
        navigationFinalApproach = nil
        navigationHasArrived = false
        lastUserFloorPosition = nil
        guideRenderer.clear()
        companion.clear()
        voice.clearWaiting()
        if !silently {
            voice.stop()
            if wasActive { statusMessage = "已结束导航。" }
        }
    }

    /// Called from the 1:1 inspection loop (~10 Hz).
    private func updateNavigation(headPoseInWorld pose: simd_float4x4) {
        guard var session = navigationSession, !navigationHasArrived else { return }
        let mapFromWorld = simd_inverse(currentWorldFromMap)
        let head4 = mapFromWorld * SIMD4(pose.translation, 1)
        let headInMap = SIMD3(head4.x, head4.y, head4.z)
        let forwardWorld = -SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z)
        let forward4 = mapFromWorld * SIMD4(forwardWorld, 0)
        guard let feet = userFeet(headInMap: headInMap) ?? lastUserFloorPosition else { return }
        lastUserFloorPosition = feet

        let now = ProcessInfo.processInfo.systemUptime
        let update = session.update(userFloorPosition: feet, userForward: SIMD3(forward4.x, forward4.y, forward4.z), now: now)
        navigationSession = session
        runRecorder?.recordSample(t: now - runStartUptime, position: feet, lateral: update.lateralDistanceFromRoute,
                                  along: update.distanceAlongRoute, headY: headInMap.y)
        lastRouteAlong = update.distanceAlongRoute
        navigationOnStairs = activeStairPlan.map { plan in
            plan.stretches.contains { ($0.lowerBound - 1)...($0.upperBound + 0.5) ~= update.distanceAlongRoute }
        } ?? false
        // S2: which step of the staircase the user is on.
        var stairStatus: StairStepCounter.Status?
        var stairSpeech: String?
        if let i = stairCounters.firstIndex(where: {
            ($0.profile.stretch.lowerBound - 3)...($0.profile.stretch.upperBound + 0.5) ~= update.distanceAlongRoute
        }) {
            (stairStatus, stairSpeech) = stairCounters[i].update(headY: headInMap.y, distanceAlongRoute: update.distanceAlongRoute)
        }
        guideRenderer.updateStairProgress(passedTreadDistance: stairStatus?.passedTreadDistance)
        var instruction = update.instruction
        if let stairStatus {
            // On the stairs: the steps left, with the landing turn when it is near.
            instruction = update.instruction.contains("平台") ? "\(stairStatus.text)，\(update.instruction)" : stairStatus.text
        }
        if let hud = stairCautionHUD, now >= hud.until { stairCautionHUD = nil }
        navigationInstruction = stairCautionHUD?.text ?? instruction
        runRecorder?.recordHUD(t: now - runStartUptime, text: navigationInstruction, along: update.distanceAlongRoute)
        navigationRemainingMeters = update.remainingDistance
        navigationFinalApproach = update.finalApproach
        guideRenderer.updateProgress(distanceAlongRoute: update.distanceAlongRoute, userPosition: headInMap, isApproaching: update.isApproaching)
        guideRenderer.updateFinalApproach(update.finalApproach)
        companion.update(update, userFeet: feet, now: now)

        for announcement in update.announcements {
            var text = companion.isActive ? (companion.phrase(for: announcement) ?? session.spokenText(for: announcement))
                : session.spokenText(for: announcement)
            let profile = activeStairPlan?.profile(atOrAfter: update.distanceAlongRoute)
            // S4: the staircase ahead in one sentence, how many steps the next flight has; S1: irregular steps.
            if let profile, let stairsText = announcement.stairsText(profile: profile, along: update.distanceAlongRoute) {
                text = stairsText
                if case .landingTurn = announcement {} else { stairShapeHUD = profile.cautionText ?? profile.shapeText }
            }
            say(text, priority: announcement.speechPriority, now: now)
        }
        if let shape = stairShapeHUD, navigationOnStairs || update.nextManeuver?.kind.isStairs == true {
            // Said further ahead, shown once no turn is left before the stairs.
            stairCautionHUD = (shape, now + 6)
            stairShapeHUD = nil
        }
        if let stairSpeech { say(stairSpeech, priority: .urgent, now: now) }
        // S1: and again just before an irregular step further up / down.
        for caution in stairCautions.update(distanceAlongRoute: update.distanceAlongRoute) {
            say(caution, priority: .urgent, now: now)
            stairCautionHUD = (caution, now + 4)
        }
        if update.hasArrived {
            runRecorder?.recordArrival(t: now - runStartUptime, distanceToTarget: feet.horizontalDistance(to: session.route.destination ?? feet))
            saveRunLog()
            navigationHasArrived = true
            guideRenderer.playArrival()
            companion.arrive(userFeet: feet)
            statusMessage = "已到达“\(session.targetName)”。"
            return
        }
        if update.needsReroute, !isComputingRoute {
            Task { @MainActor [weak self] in
                await self?.reroute(from: feet)
            }
        }
    }

    private func say(_ text: String, priority: SpeechPriority, now: TimeInterval) {
        if companion.isActive { companion.say(text, priority: priority, now: now) } else { voice.speak(text, priority: priority) }
    }

    private func reroute(from feet: SIMD3<Float>) async {
        guard let targetID = navigationTargetID, let poi = navigationDestination, poi.id == targetID else { return }
        isComputingRoute = true
        let raw = await navEngine.computePath(from: feet, to: poi.navigationTarget)
        isComputingRoute = false
        let now = ProcessInfo.processInfo.systemUptime
        guard navigationTargetID == targetID, !navigationHasArrived else { return }
        guard let raw, let built = buildRoute(raw) else {
            navigationSession?.markRerouteAttempted(now: now)
            return
        }
        let (route, maneuvers) = built
        navigationSession?.replaceRoute(route, maneuvers: maneuvers, now: now)
        runRecorder?.recordReroute(t: now - runStartUptime, position: feet, newRouteLength: route.totalLength)
        floorMiniature.setRoute(route.rawPoints)
        guideRenderer.show(route: route, maneuvers: maneuvers, targetName: poi.name, floorHeight: floorHeightSampler(),
                           stairPlan: prepareStairGuidance(for: route))
        if companion.isActive {
            companion.replaceRoute(route, maneuvers: maneuvers)
            companion.say("我们换条路走，跟我来")
        } else {
            voice.speak("已为您重新规划路线")
        }
    }

    private func buildRoute(_ raw: [SIMD3<Float>]) -> (ProcessedRoute, [RouteManeuver])? {
        let route = pathProcessor.process(rawPoints: raw)
        guard route.rawPoints.count >= 2, route.totalLength > 0.1 else { return nil }
        return (route, maneuverBuilder.maneuvers(for: route, floorHeight: floorHeightSampler()))
    }

    /// Captured floor / stairs planes of the active map (tread heights for stairs guidance), read once per map.
    private var stairPlanesCache: (mapID: UUID, planes: [CapturedFloorPlane])?

    /// Stairs guidance for a new route: chevrons for the renderer, and the irregular-step reminders (S1).
    private func prepareStairGuidance(for route: ProcessedRoute) -> StairGuidePlanner.Plan? {
        let plan = stairGuidePlan(for: route)
        activeStairPlan = plan
        stairCautions = StairCautionTracker(plan: plan)
        stairCounters = plan?.profiles.map { StairStepCounter(profile: $0) } ?? []
        stairCautionHUD = nil
        stairShapeHUD = nil
        return plan
    }

    private func loadStairPlanes(mapID: UUID) {
        guard stairPlanesCache?.mapID != mapID else { return }
        stairPlanesCache = (mapID, mapStore.loadPlanes(mapID: mapID))
    }

    /// Stair chevrons for `route` (nil when the route has no staircase).
    private func stairGuidePlan(for route: ProcessedRoute) -> StairGuidePlanner.Plan? {
        guard let mapID = activeManifest?.mapID else { return nil }
        loadStairPlanes(mapID: mapID)
        let plan = StairGuidePlanner().plan(route: route, planes: stairPlanesCache?.planes ?? [])
        return plan.stretches.isEmpty ? nil : plan
    }

    private func floorHeightSampler() -> ((SIMD3<Float>) -> Float?)? {
        guard let region = navMeshRegion else { return nil }
        return { region.mainFloorHeight(at: $0) }
    }

    /// Floor point under the head: the NavMesh, or on stairs (no NavMesh there) the stairs' walking line.
    /// The stairs win when the NavMesh snap is at another height (it can grab the floor below a flight).
    private func userFeet(headInMap: SIMD3<Float>, region: NavMeshWalkableRegion? = nil) -> SIMD3<Float>? {
        let onMesh = (region ?? navMeshRegion)?.userFloorPosition(headInMap: headInMap)
        guard let onStairs = FloorTopology.footOnConnection(headInMap: headInMap, connections: activeManifest?.floorConnections ?? []) else {
            return onMesh
        }
        if let onMesh, abs(onMesh.y - onStairs.y) < 0.3 { return onMesh }
        return onStairs
    }

    private func currentUserFloorPosition() -> SIMD3<Float>? {
        let sample = sensing.sampleDevicePose()
        guard sample.isTracked, let pose = sample.pose, let region = navMeshRegion else { return lastUserFloorPosition }
        let head4 = simd_inverse(currentWorldFromMap) * SIMD4(pose.translation, 1)
        let headInMap = SIMD3(head4.x, head4.y, head4.z)
        // On stairs there is no NavMesh under the user: follow the head down to foot height so progress along
        // the stairs keeps updating (and the user is not taken to be off the route).
        let feet = userFeet(headInMap: headInMap, region: region)
        if let feet { lastUserFloorPosition = feet }
        return feet ?? lastUserFloorPosition
    }

    // MARK: - Navigation Test Logs

    /// Head position projected to the floor in map coordinates (not snapped onto the NavMesh).
    private func currentHeadFloorPositionInMap() -> SIMD3<Float>? {
        let sample = sensing.sampleDevicePose()
        guard sample.isTracked, let pose = sample.pose, isRealScaleAligned else { return nil }
        let head4 = simd_inverse(currentWorldFromMap) * SIMD4(pose.translation, 1)
        let head = SIMD3(head4.x, head4.y, head4.z)
        let floorY = navMeshRegion?.mainFloorHeight(at: head - SIMD3(0, 1.55, 0)) ?? (head.y - 1.55)
        return SIMD3(head.x, floorY, head.z)
    }

    /// Field-test ground truth: the user stands on the real destination spot and taps this; the gap to the
    /// destination in the aligned map is the alignment error there.
    func markActualArrivalPoint() {
        guard runRecorder != nil else {
            statusMessage = "请在导航中或刚到达时使用“标记实际到达点”。"
            return
        }
        guard let position = currentHeadFloorPositionInMap() else {
            statusMessage = "暂未获取稳定位姿，请原地稍停后再标记。"
            return
        }
        runRecorder?.recordGroundTruth(position: position)
        currentGroundTruthError = runRecorder?.log.groundTruthError
        saveRunLog()
        let error = currentGroundTruthError ?? 0
        statusMessage = String(format: "已记录实际到达点：与地图上的目的地相差 %.2f 米。", error)
        voice.speak(String(format: "已记录，偏差%.1f米", error))
    }

    private func saveRunLog() {
        guard let log = runRecorder?.log else { return }
        if let i = navigationRunLogs.firstIndex(where: { $0.id == log.id }) {
            navigationRunLogs[i] = log
        } else {
            navigationRunLogs.insert(log, at: 0)
        }
        let store = navLogStore, previous = navLogWriting
        navLogWriting = Task.detached(priority: .utility) {
            await previous?.value
            try? store.save(log)
        }
    }

    private func finishRunLog(outcome: NavigationRunLog.Outcome) {
        guard var recorder = runRecorder else { return }
        recorder.finish(outcome: outcome, t: ProcessInfo.processInfo.systemUptime - runStartUptime)
        runRecorder = recorder
        saveRunLog()
        runRecorder = nil
        currentGroundTruthError = nil
    }

    /// Reads the logs of the active map from disk (all of them: only when a map is opened or its logs cleared;
    /// `saveRunLog` keeps the list up to date itself).
    private func refreshNavigationRunLogs() async {
        let mapID = activeManifest?.mapID, store = navLogStore, writing = navLogWriting
        let logs = await Task.detached(priority: .userInitiated) {
            await writing?.value
            return store.loadAll(mapID: mapID)
        }.value
        guard activeManifest?.mapID == mapID else { return }
        guard navLogWriting == writing else { return await refreshNavigationRunLogs() } // saved meanwhile
        navigationRunLogs = logs
    }

    func exportNavigationRunLogs() async {
        await navLogWriting?.value
        let url = FileManager.default.temporaryDirectory
            .appendingPathComponent("NursingHomeNavLogs", isDirectory: true)
            .appendingPathComponent("导航测试记录_\(activeManifest?.displayName ?? "全部").json")
        exportedNavLogURL = try? navLogStore.exportBundle(mapID: activeManifest?.mapID, to: url)
        statusMessage = exportedNavLogURL == nil ? "导出导航记录失败。" : "已生成导航记录文件，可点“分享”发送。"
    }

    func clearNavigationRunLogs() async {
        await navLogWriting?.value
        navLogStore.deleteAll(mapID: activeManifest?.mapID)
        exportedNavLogURL = nil
        await refreshNavigationRunLogs()
        statusMessage = "已清空这张地图的导航测试记录。"
    }

    // MARK: - POI Management

    private func mutatePOI(_ id: UUID, message: String, _ change: @escaping (inout NamedPOI) -> Void) {
        guard let mapID = activeManifest?.mapID else { return }
        if let updated = try? mapStore.updateManifest(mapID: mapID, mutate: { manifest in
            if let idx = manifest.pois.firstIndex(where: { $0.id == id }) { change(&manifest.pois[idx]) }
        }) {
            activeManifest = updated
            workspaceRenderer.updatePOIs(updated.pois, highlightedID: highlightedPOIID)
            refreshNavMeshHealthReport()
            refreshSavedMaps()
            statusMessage = message
        }
    }

    /// Name already used by another POI of this map (reports and voice prompts refer to POIs by name).
    func isPOINameTaken(_ name: String, excluding id: UUID?) -> Bool {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        return currentPOIs.contains { $0.id != id && $0.name == trimmed }
    }

    func setPOIFavorite(id: UUID, _ favorite: Bool) {
        guard let poi = currentPOIs.first(where: { $0.id == id }) else { return }
        mutatePOI(id, message: favorite ? "已将“\(poi.name)”设为常用目的地。" : "已取消“\(poi.name)”的常用标记。") { $0.isFavorite = favorite }
    }

    /// 1:1 mapping view: makes the spot the user stands on the POI's navigation end point.
    func setPOIEntranceToCurrentPosition(id: UUID) {
        guard phase == .inspectingRealScale, isRealScaleAligned else {
            statusMessage = "请先切到 1:1 实景并完成对齐，再站到导航终点上设置。"
            return
        }
        guard let poi = currentPOIs.first(where: { $0.id == id }) else { return }
        guard let head = currentHeadFloorPositionInMap() else {
            statusMessage = "暂未获取稳定位姿，请原地稍停后再设置。"
            return
        }
        guard let feet = navMeshRegion?.userFloorPosition(headInMap: SIMD3(head.x, head.y + 1.55, head.z)) else {
            statusMessage = "你站的位置不在主通道可通行区域内，请换到门内空地再设置。"
            return
        }
        mutatePOI(id, message: String(format: "已把“%@”的导航终点设为当前位置（距地点标注 %.1f 米）。", poi.name, feet.horizontalDistance(to: poi.positionInMap))) {
            $0.entrancePositionInMap = feet
        }
    }

    func clearPOIEntrance(id: UUID) {
        guard let poi = currentPOIs.first(where: { $0.id == id }) else { return }
        mutatePOI(id, message: "“\(poi.name)”的导航终点已恢复为地点标注位置。") { $0.entrancePositionInMap = nil }
    }

    /// 1:1 mapping view: moves the POI label to where the user stands.
    func movePOIToCurrentPosition(id: UUID) {
        guard phase == .inspectingRealScale, isRealScaleAligned,
              let poi = currentPOIs.first(where: { $0.id == id }),
              let head = currentHeadFloorPositionInMap() else {
            statusMessage = "请先切到 1:1 实景并完成对齐，再站到地点上移动标注。"
            return
        }
        let floorID = FloorTopology.nearestFloor(toY: head.y, floors: activeManifest?.floors ?? [])?.id ?? poi.floorID
        mutatePOI(id, message: "已把“\(poi.name)”移动到当前位置。") {
            $0.positionInMap = head
            $0.floorID = floorID
        }
    }

    // MARK: - Model Export (.usdz / .obj)

    func exportCurrentMapModels() async {
        guard let manifest = activeManifest, let cleaned = activeCleanedGeometry, !isExportingModel else { return }
        isExportingModel = true
        exportStatusText = "正在导出 .usdz 与 .obj..."
        defer { isExportingModel = false }

        let exportDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("NursingHomeNavExports/\(manifest.mapID.uuidString)", isDirectory: true)
        let safeName = manifest.displayName
            .replacingOccurrences(of: "/", with: "_")
            .replacingOccurrences(of: ":", with: "-")
            .replacingOccurrences(of: " ", with: "_")
        let usdzURL = exportDir.appendingPathComponent("\(safeName).usdz")
        let includeCeiling = layerCeilingVisible
        let exporter = modelExporter

        do {
            let (outUSDZ, outOBJ) = try await Task.detached(priority: .userInitiated) {
                let u = try exporter.exportUSDZ(
                    mapName: manifest.displayName,
                    cleaned: cleaned,
                    pois: manifest.pois,
                    includeCeiling: includeCeiling,
                    to: usdzURL
                )
                let o = try exporter.exportOBJ(
                    mapName: safeName,
                    cleaned: cleaned,
                    pois: manifest.pois,
                    includeCeiling: includeCeiling,
                    toDirectory: exportDir
                )
                return (u, o.objURL)
            }.value

            exportedUSDZURL = outUSDZ
            exportedOBJURL = outOBJ
            exportStatusText = "导出完成！点击下方分享按钮可直接 AirDrop 到 Mac 预览或在 Reality Composer Pro 中打开。"
        } catch {
            exportStatusText = "导出失败：\(error.localizedDescription)"
        }
    }

    // MARK: - Internal Loops & Callbacks

    private func wireSensingCallbacks() {
        recorder.onMapFromWorldChanged = { [weak self] mapFromWorld in
            self?.sensing.meshMapFromWorld = mapFromWorld
        }

        // Scan stats are refreshed by the 5 Hz scanning loop, not on every mesh / plane update.
        sensing.onMeshUpdate = { [weak self] id, chunk, isRemoval, inMapSpace in
            guard let self, self.phase == .scanning else { return }
            if let mapChunk = self.recorder.ingestMesh(id: id, chunk: chunk, isRemoval: isRemoval, alreadyInMapSpace: inMapSpace) {
                self.workspaceRenderer.upsertLiveScanChunk(mapChunk)
            }
        }

        sensing.onPlaneUpdate = { [weak self] id, worldPlane, isRemoval in
            guard let self, self.phase == .scanning else { return }
            self.recorder.ingestPlane(id: id, worldPlane: worldPlane, isRemoval: isRemoval)
        }

        sensing.onRoomChanged = { [weak self] _, count in
            guard let self else { return }
            self.scannedRoomCount = max(1, count)
        }

        sensing.onWorldAnchorsChanged = { [weak self] liveAnchors in
            guard let self else { return }
            if self.phase == .relocalizingForRealScale || self.phase == .relocalizingForResumeScan {
                self.tryRelocalizeRealScale(using: liveAnchors)
            }
        }
    }

    private func startScanningLoop() {
        stopBackgroundLoop()
        backgroundLoopTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                guard let self, self.phase == .scanning else { return }
                let sample = self.sensing.sampleDevicePose()
                if sample.isTracked, let pose = sample.pose {
                    if self.recorder.establishOriginIfNeeded(from: pose) {
                        self.workspaceRenderer.beginLiveScanningVisuals(mapOriginTransform: self.recorder.mapOriginTransform)
                    }

                    // Keep resumed map smoothly registered to the saved WorldAnchor chain as user walks.
                    if self.recorder.isResumingExistingMap {
                        let liveAnchors = self.sensing.liveTrackedWorldAnchors
                        let savedNodes = self.recorder.anchorNodes
                        self.matchedWorldAnchorCount = savedNodes.filter { liveAnchors[$0.worldAnchorID] != nil }.count
                        if let match = self.relocalizer.selectBestAlignment(
                            headPositionInWorld: pose.translation,
                            liveTrackedAnchors: liveAnchors,
                            savedNodes: savedNodes,
                            currentAnchorID: self.matchedRelocalizeAnchorID
                        ) {
                            // Same multi-anchor fit + floor check as 1:1 inspection, so newly scanned geometry
                            // far from the nearest anchor is not registered with that one anchor's rotation error.
                            let target = self.fittedWorldFromMap(match: match, headInWorld: pose.translation, nodes: savedNodes)
                            if self.verticalCheck(target, headInWorld: pose.translation).isFloorAligned {
                                self.matchedRelocalizeAnchorID = match.anchorID
                                self.nearestRelocalizeAnchorDistance = match.distanceToHead
                                let blended = self.relocalizer.blendTransform(
                                    current: self.currentWorldFromMap,
                                    target: target,
                                    alpha: 0.12
                                )
                                self.currentWorldFromMap = blended.transform
                                self.recorder.updateAlignmentDuringResume(worldFromMap: blended.transform)
                                self.workspaceRenderer.updateRealScaleTransform(blended.transform)
                            }
                        }
                    }

                    if let pt = self.recorder.recordTrajectoryIfMoved(
                        headPoseInWorld: pose,
                        roomID: self.sensing.currentRoomID
                    ) {
                        self.workspaceRenderer.appendLiveTrajectoryPoint(pt)
                    }

                    if !self.isDroppingAnchor,
                       let kind = self.recorder.suggestedAnchorKind(for: pose, roomID: self.sensing.currentRoomID) {
                        await self.dropPersistentAnchor(at: pose, kind: kind)
                    }
                    self.syncScanStats()
                }
                try? await Task.sleep(for: .milliseconds(200)) // 5 Hz
            }
        }
    }

    private func startInspectionHUDLoop() {
        stopBackgroundLoop()
        backgroundLoopTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                guard let self else { return }
                let sample = self.sensing.sampleDevicePose()
                if sample.isTracked, let pose = sample.pose {
                    if let manifest = self.activeManifest {
                        let liveAnchors = self.sensing.liveTrackedWorldAnchors
                        self.matchedWorldAnchorCount = manifest.anchorNodes.filter { liveAnchors[$0.worldAnchorID] != nil }.count
                    }
                    if self.phase == .inspectingRealScale,
                       let manifest = self.activeManifest,
                       self.isRealScaleAligned {
                        if let match = self.relocalizer.selectBestAlignment(
                            headPositionInWorld: pose.translation,
                            liveTrackedAnchors: self.sensing.liveTrackedWorldAnchors,
                            savedNodes: manifest.anchorNodes,
                            currentAnchorID: self.matchedRelocalizeAnchorID
                        ) {
                            let target = self.fittedWorldFromMap(match: match, headInWorld: pose.translation, nodes: manifest.anchorNodes)
                            let check = self.verticalCheck(target, headInWorld: pose.translation)
                            if !check.isHeadPlausible && check.isFloorAligned {
                                // The alignment is right (floor in place); only the user is at a height the map
                                // does not know (stairs without a connection, sitting down…): keep guiding.
                                self.recordAlignmentSnapshot(reason: "headHeightUnknown")
                            }
                            if !check.isFloorAligned {
                                let now = ProcessInfo.processInfo.systemUptime
                                let since = self.implausibleAlignmentSince ?? now
                                self.implausibleAlignmentSince = since
                                if now - since > 1.0 {
                                    self.dropImplausibleAlignment(check)
                                }
                                try? await Task.sleep(for: .milliseconds(100))
                                continue
                            }
                            self.implausibleAlignmentSince = nil
                            self.runRecorder?.recordAlignment(
                                t: ProcessInfo.processInfo.systemUptime - self.runStartUptime,
                                anchorSwitched: match.anchorID != self.matchedRelocalizeAnchorID,
                                current: self.currentWorldFromMap,
                                target: target
                            )
                            self.matchedRelocalizeAnchorID = match.anchorID
                            self.nearestRelocalizeAnchorDistance = match.distanceToHead
                            let blended = self.relocalizer.blendTransform(
                                current: self.currentWorldFromMap,
                                target: target,
                                alpha: 0.15
                            )
                            self.currentWorldFromMap = blended.transform
                            self.workspaceRenderer.updateRealScaleTransform(blended.transform)
                        }
                        self.rememberAlignment()
                        self.recordAlignmentSnapshot(reason: "tick")
                        self.updateNavigation(headPoseInWorld: pose)
                        self.updateFloorMiniature(headPose: pose)
                    } else if self.phase == .relocalizingForRealScale || self.phase == .relocalizingForResumeScan {
                        self.tryRelocalizeRealScale(using: self.sensing.liveTrackedWorldAnchors)
                        self.updateRelocalizeHint()
                    }
                } else if self.runRecorder != nil, !self.navigationHasArrived {
                    self.runRecorder?.recordTrackingLost(t: ProcessInfo.processInfo.systemUptime - self.runStartUptime)
                }
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
    }

    private func stopBackgroundLoop() {
        backgroundLoopTask?.cancel()
        backgroundLoopTask = nil
    }

    private func dropPersistentAnchor(at headPoseInWorld: simd_float4x4, kind: AnchorKind) async {
        guard !isDroppingAnchor else { return }
        isDroppingAnchor = true
        defer { isDroppingAnchor = false }

        let anchorTransform = AnchorChainRelocalizer.horizontalOriginTransform(from: headPoseInWorld)
        if let anchorID = try? await sensing.addPersistentWorldAnchor(at: anchorTransform) {
            let node = recorder.recordAnchorNode(
                id: anchorID,
                worldTransform: anchorTransform,
                kind: kind,
                roomID: sensing.currentRoomID
            )
            workspaceRenderer.appendLiveAnchorMarker(node)
            syncScanStats()
        }
    }

    /// Multi-anchor best fit around the user when enough tracked anchors are spread out, otherwise the
    /// nearest anchor's own alignment.
    private func fittedWorldFromMap(match: AnchorChainRelocalizer.AlignmentMatch, headInWorld: SIMD3<Float>, nodes: [AnchorNode]) -> simd_float4x4 {
        relocalizer.fitWorldFromMap(
            headPositionInWorld: headInWorld,
            liveTrackedAnchors: sensing.liveTrackedWorldAnchors,
            savedNodes: nodes
        ) ?? match.worldFromMap
    }

    /// Records the anchors / alignment for offline diagnosis (every 3 s while aligned, and on events).
    private func recordAlignmentSnapshot(reason: String, force: Bool = false) {
        let now = ProcessInfo.processInfo.systemUptime
        guard force || now - lastAlignmentSnapshotUptime >= 3, let manifest = activeManifest else { return }
        lastAlignmentSnapshotUptime = now
        let live = sensing.liveTrackedWorldAnchors
        let devicePose = sensing.sampleDevicePose().pose
        let head = devicePose?.translation ?? .zero
        let fitted = relocalizer.fitWorldFromMap(headPositionInWorld: head, liveTrackedAnchors: live, savedNodes: manifest.anchorNodes)
        // The check of the alignment being tried when there is one (relocalizing), else of the one in use.
        let checked = devicePose == nil ? nil : verticalCheck(fitted ?? currentWorldFromMap, headInWorld: head)
        let snapshot = NavMeshDebugExporter.AlignmentSnapshot(
            exportedAt: Date(),
            reason: reason,
            phase: "\(phase)",
            mode: "\(mode)",
            headInWorld: [head.x, head.y, head.z],
            worldFromDevice: devicePose?.flatColumnMajorArray,
            floorHeightInWorld: devicePose == nil ? nil : verticalCheck(currentWorldFromMap, headInWorld: head).floorHeightInWorld,
            headAboveFloor: checked?.headAboveFloor,
            failedCheck: checked?.failedCheck,
            onStairs: checked?.isOnStairs,
            worldFromMapInUse: currentWorldFromMap.flatColumnMajorArray,
            fittedWorldFromMap: fitted?.flatColumnMajorArray,
            nearestAnchorID: matchedRelocalizeAnchorID?.uuidString,
            trackedAnchorCount: manifest.anchorNodes.filter { live[$0.worldAnchorID] != nil }.count,
            anchors: manifest.anchorNodes.map { node in
                .init(
                    id: node.worldAnchorID.uuidString,
                    kind: node.kind.rawValue,
                    mapFromAnchor: node.mapFromAnchor,
                    worldFromAnchor: live[node.worldAnchorID]?.flatColumnMajorArray
                )
            }
        )
        alignmentSnapshots.append(snapshot)
        if alignmentSnapshots.count > 120 { alignmentSnapshots.removeFirst(alignmentSnapshots.count - 120) }
        NavMeshDebugExporter.exportAlignment(mapID: manifest.mapID, snapshots: alignmentSnapshots)
    }

    /// Drops the current / remembered alignment for this map and re-localizes from the WorldAnchors.
    func relocalizeAgain() async {
        guard let manifest = activeManifest, !manifest.anchorNodes.isEmpty else { return }
        recordAlignmentSnapshot(reason: "relocalizeAgain(before)", force: true)
        sessionAlignments[manifest.mapID] = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        workspaceRenderer.setInspectionMode(miniature: false, realScale: false)
        phase = .relocalizingForRealScale
        beginRelocalizeTiming()
        statusMessage = "正在重新定位：请原地缓慢环视四周..."
        await sensing.syncAllWorldAnchors()
        tryRelocalizeRealScale(using: sensing.liveTrackedWorldAnchors)
        startInspectionHUDLoop()
    }

    /// The live anchors stopped matching the floor (ARKit re-shuffled its world frame): hide the overlay and
    /// re-localize instead of keeping a misplaced model in view.
    private func dropImplausibleAlignment(_ check: AnchorChainRelocalizer.VerticalPlausibility) {
        guard let manifest = activeManifest else { return }
        recordAlignmentSnapshot(reason: "droppedImplausible", force: true)
        implausibleAlignmentSince = nil
        sessionAlignments[manifest.mapID] = nil
        isRealScaleAligned = false
        matchedRelocalizeAnchorID = nil
        workspaceRenderer.setInspectionMode(miniature: false, realScale: false)
        phase = .relocalizingForRealScale
        beginRelocalizeTiming()
        lastRejectedFloorOffset = check.floorHeightInWorld
        updateRelocalizeHint()
        statusMessage = implausibleAlignmentMessage(check)
    }

    /// Mapped floor height check (see `AnchorChainRelocalizer.verticalPlausibility`).
    private func verticalCheck(_ worldFromMap: simd_float4x4, headInWorld: SIMD3<Float>) -> AnchorChainRelocalizer.VerticalPlausibility {
        // All mapped floors: the session may have started on, or the user may now stand on, any of them.
        let mapped = activeManifest?.floors.map(\.baseElevationY) ?? []
        let mapFloorYs = mapped.isEmpty ? [-1.55] : mapped
        return AnchorChainRelocalizer.verticalPlausibility(
            worldFromMap: worldFromMap, headInWorld: headInWorld, mapFloorYs: mapFloorYs,
            connections: activeManifest?.floorConnections ?? []
        )
    }

    private func implausibleAlignmentMessage(_ check: AnchorChainRelocalizer.VerticalPlausibility) -> String {
        let offset = String(format: "%.1f", abs(check.floorHeightInWorld))
        if check.isFloorAligned {
            return "地面已对上，但当前位置的高度和地图里的楼层对不上，先不显示模型：请走到平地上，系统校准后会自动对齐。"
        }
        return "空间锚点还没校准好（地面偏差 \(offset) m），先不显示模型：请在附近慢慢走几步，环视墙面和家具，系统校准后会自动对齐。"
    }

    private func rememberAlignment() {
        guard isRealScaleAligned, sensing.isRunning, let mapID = activeManifest?.mapID else { return }
        sessionAlignments[mapID] = (sensing.generation, currentWorldFromMap, matchedRelocalizeAnchorID)
    }

    /// Reuses this session's alignment for `mapID` (valid while ARKit has not been restarted).
    private func restoreSessionAlignment(mapID: UUID) -> Bool {
        guard sensing.isRunning, let saved = sessionAlignments[mapID], saved.generation == sensing.generation else { return false }
        // ARKit may have shifted its world frame since (same session): only reuse it if the floor still lines up.
        guard let head = sensing.sampleDevicePose().pose?.translation,
              verticalCheck(saved.worldFromMap, headInWorld: head).isPlausible else {
            sessionAlignments[mapID] = nil
            return false
        }
        defer { recordAlignmentSnapshot(reason: "restoredSessionAlignment", force: true) }
        currentWorldFromMap = saved.worldFromMap
        matchedRelocalizeAnchorID = saved.anchorID
        isRealScaleAligned = true
        relocalizationProgress = nil
        workspaceRenderer.updateRealScaleTransform(saved.worldFromMap)
        workspaceRenderer.setInspectionMode(miniature: false, realScale: true)
        phase = .inspectingRealScale
        return true
    }

    private func beginRelocalizeTiming() {
        relocalizeStartedAt = Date()
        relocalizeHintShown = false
        lastRejectedFloorOffset = nil
        lastRelocalizeVoiceKey = nil
        updateRelocalizeHint()
    }

    /// Refreshes the relocalization progress (stage, bar, hint) and, in navigation mode, speaks each new hint once.
    private func updateRelocalizeHint() {
        guard phase == .relocalizingForRealScale || phase == .relocalizingForResumeScan,
              let manifest = activeManifest else {
            relocalizationProgress = nil
            return
        }
        let elapsed = relocalizeStartedAt.map { Date().timeIntervalSince($0) } ?? 0
        if matchedWorldAnchorCount == 0 { lastRejectedFloorOffset = nil }
        let progress = RelocalizationProgress.evaluate(
            elapsed: elapsed,
            trackedAnchors: matchedWorldAnchorCount,
            totalAnchors: manifest.anchorNodes.count,
            floorOffset: lastRejectedFloorOffset,
            isAligned: false
        )
        relocalizationProgress = progress
        if let key = progress.voiceKey, key != lastRelocalizeVoiceKey {
            lastRelocalizeVoiceKey = key
            statusMessage = progress.hint
            if mode == .navigation, let text = RelocalizationProgress.spokenText(for: key) {
                voice.speak(text)
            }
        }
    }

    private func tryRelocalizeRealScale(using liveAnchors: [UUID: simd_float4x4]) {
        guard (phase == .relocalizingForRealScale || phase == .relocalizingForResumeScan),
              let manifest = activeManifest else {
            return
        }
        matchedWorldAnchorCount = manifest.anchorNodes.filter { liveAnchors[$0.worldAnchorID] != nil }.count
        let headPos = sensing.sampleDevicePose().pose?.translation ?? .zero
        guard let match = relocalizer.selectBestAlignment(
            headPositionInWorld: headPos,
            liveTrackedAnchors: liveAnchors,
            savedNodes: manifest.anchorNodes,
            currentAnchorID: matchedRelocalizeAnchorID
        ) else {
            return
        }

        let fitted = fittedWorldFromMap(match: match, headInWorld: headPos, nodes: manifest.anchorNodes)
        let check = verticalCheck(fitted, headInWorld: headPos)
        guard check.isPlausible else {
            // Anchors are back but ARKit has not converged yet: keep waiting instead of showing a misplaced model.
            lastRejectedFloorOffset = check.floorHeightInWorld
            statusMessage = implausibleAlignmentMessage(check)
            recordAlignmentSnapshot(reason: "rejectedImplausible")
            updateRelocalizeHint()
            return
        }
        matchedRelocalizeAnchorID = match.anchorID
        nearestRelocalizeAnchorDistance = match.distanceToHead
        currentWorldFromMap = fitted
        implausibleAlignmentSince = nil
        relocalizationProgress = nil
        isRealScaleAligned = true
        rememberAlignment()
        recordAlignmentSnapshot(reason: "relocalized", force: true)
        let relocalizeSeconds = relocalizeStartedAt.map { Date().timeIntervalSince($0) }
        relocalizeStartedAt = nil
        if let relocalizeSeconds { print(String(format: "[Nav] relocalized in %.1f s", relocalizeSeconds)) }

        if phase == .relocalizingForResumeScan {
            Task { @MainActor [weak self] in
                await self?.enterResumeScanning(mapID: manifest.mapID, worldFromMap: fitted)
            }
            return
        }

        workspaceRenderer.updateRealScaleTransform(currentWorldFromMap)
        workspaceRenderer.setInspectionMode(miniature: false, realScale: true)
        phase = .inspectingRealScale
        if mode == .navigation {
            pendingRelocalizeInfo = (relocalizeSeconds, false)
            let took = relocalizeSeconds.map { String(format: "（用时 %.0f 秒）", $0) } ?? ""
            statusMessage = "定位完成\(took)，请选择目的地。"
            voice.speak("定位完成，请选择目的地")
        } else {
            statusMessage = "已通过空间锚点完成 1:1 实景对齐！可环视核对墙体、门洞和 POI 贴合精度。"
        }
    }

    private func refreshNavMeshHealthReport() {
        guard let manifest = activeManifest else {
            navMeshHealthReport = nil
            return
        }
        guard let navMeshRegion else {
            navMeshHealthReport = connectivityAnalyzer.analyze(vertices: [], polygonIndices: [], pois: manifest.pois)
            return
        }
        navMeshHealthReport = connectivityAnalyzer.analyze(region: navMeshRegion, pois: manifest.pois, connections: manifest.floorConnections ?? [])
    }

    /// Bakes the NavMesh for `cleaned` and classifies its islands (main floor / cut-off floor /
    /// furniture tops). The engine keeps the region so every path snaps onto the main floor.
    private func bakeNavMeshRegion(
        from cleaned: CleanedBuildingGeometry,
        trajectory: [WalkedTrajectoryPoint],
        manifest: BuildingMapManifest
    ) async -> NavMeshWalkableRegion? {
        let mapID = manifest.mapID
        // Attached to the identity-transform navigation root so pathfinding runs in map coordinates.
        guard let resource = try? await navEngine.bake(from: cleaned, attachTo: workspaceRenderer.navigationRoot) else {
            navMeshPolygonCount = 0
            navMeshBakeMs = 0
            navEngine.setWalkableRegion(nil)
            return nil
        }
        navMeshPolygonCount = resource.polygonIndices.count
        navMeshBakeMs = navEngine.lastBakeDurationMs

        let vertices = resource.vertices
        let polygonIndices = resource.polygonIndices
        let floorElevations = cleaned.floors.map(\.baseElevationY)
        let walked = trajectory.map(\.positionInMap)
        let connections = manifest.floorConnections ?? []
        let store = mapStore
        let (region, pathfinder) = await Task.detached(priority: .userInitiated) {
            let region = NavMeshWalkableRegion(
                vertices: vertices,
                polygonIndices: polygonIndices,
                floorElevations: floorElevations,
                trajectory: walked
            )
            // Cache the baked polygons so the navigation function can start without cleaning + baking.
            let cache = NavMeshCache(
                sourceKey: store.navMeshSourceKey(mapID: mapID, manifest: manifest),
                vertices: vertices,
                polygons: polygonIndices,
                floorElevations: floorElevations
            )
            store.saveNavMeshCache(cache, mapID: mapID)
            return (region, NavMeshPathfinder(region: region, connections: connections))
        }.value
        navEngine.setWalkableRegion(region, pathfinder: pathfinder)
        prepareSandbox(manifest: manifest, region: region, cleaned: cleaned)
        NavMeshDebugExporter.export(
            region: region,
            mapID: mapID,
            floorElevations: floorElevations,
            bakeMilliseconds: navMeshBakeMs
        )
        return region
    }

    /// Copies recorder stats into the observed properties, writing only values that changed so the HUD is
    /// not invalidated on every tick.
    private func syncScanStats() {
        func assign<T: Equatable>(_ keyPath: ReferenceWritableKeyPath<AppCoordinator, T>, _ value: T) {
            if self[keyPath: keyPath] != value { self[keyPath: keyPath] = value }
        }
        assign(\.scannedChunkCount, recorder.chunkCount)
        assign(\.scannedPlaneCount, recorder.planeCount)
        assign(\.scannedTriangleCount, recorder.totalTriangleCount)
        assign(\.scannedFloorArea, recorder.estimatedFloorArea)
        assign(\.scannedAnchorCount, recorder.anchorCount)
        assign(\.scannedPOICount, recorder.poiCount)
        assign(\.liveScannedPOIs, recorder.pois)
        assign(\.ignoredRemovalCount, recorder.ignoredRemovalCount)
    }

    private func applyAllLayerVisibilityToRenderer() {
        workspaceRenderer.setLayer(.floor, visible: layerFloorVisible)
        workspaceRenderer.setLayer(.wall, visible: layerWallVisible)
        workspaceRenderer.setLayer(.door, visible: layerDoorVisible)
        workspaceRenderer.setLayer(.window, visible: layerWindowVisible)
        workspaceRenderer.setLayer(.furniture, visible: layerFurnitureVisible)
        workspaceRenderer.setLayer(.stairs, visible: layerStairsVisible)
        workspaceRenderer.setLayer(.ceiling, visible: layerCeilingVisible)
        workspaceRenderer.showTrajectory = showTrajectory
        workspaceRenderer.showAnchors = showAnchors
        workspaceRenderer.showPOIs = showPOIs
        workspaceRenderer.showNavMeshPreview = showNavMeshPreview
    }
}
