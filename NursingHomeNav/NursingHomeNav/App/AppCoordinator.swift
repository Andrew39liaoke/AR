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

    private enum PendingSpaceAction {
        case startNewScan
        case openSavedMap(UUID)
    }

    let sensing = ARKitSensingService()
    let recorder = BuildingMapRecorder()
    let navEngine = NativeNavMeshEngine()
    let workspaceRenderer = MapWorkspaceRenderer()

    private let mapStore = BuildingMapStore()
    private let meshCleaner = MeshCleaner()
    private let relocalizer = AnchorChainRelocalizer()
    private let modelExporter = MapModelExporter()
    private let connectivityAnalyzer = NavMeshConnectivityAnalyzer()

    // Observable UI state
    private(set) var phase: Phase = .library
    private(set) var isImmersiveSpaceOpen = false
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
    var showNavMeshPreview: Bool = false { didSet { workspaceRenderer.showNavMeshPreview = showNavMeshPreview } }

    // Model export URLs (ready for ShareLink AirDrop)
    private(set) var exportedUSDZURL: URL?
    private(set) var exportedOBJURL: URL?
    private(set) var isExportingModel: Bool = false
    private(set) var exportStatusText: String = ""

    private var pendingAction: PendingSpaceAction?
    private var currentWorldFromMap: simd_float4x4 = matrix_identity_float4x4
    /// Baked NavMesh split into main floor / cut-off floor / furniture-top islands.
    private var navMeshRegion: NavMeshWalkableRegion?
    private var backgroundLoopTask: Task<Void, Never>?
    private var isDroppingAnchor = false
    private var isStartingResumeScan = false

    init() {
        wireSensingCallbacks()
        refreshSavedMaps()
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
        }
    }

    func onImmersiveSpaceClosed() {
        isImmersiveSpaceOpen = false
        stopBackgroundLoop()
        sensing.stop()
        workspaceRenderer.clearAllMapVisuals()
        phase = .library
        refreshSavedMaps()
        statusMessage = "已返回地图库。"
    }

    func returnToLibrary() {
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
        refreshSavedMaps()
        statusMessage = "已返回地图库，可选择已存地图检视或新建扫描。"
    }

    // MARK: - Scanning Workflow

    func beginScanning() async {
        stopBackgroundLoop()
        workspaceRenderer.clearAllMapVisuals()
        navEngine.reset(from: workspaceRenderer.realScaleRoot)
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
            let floorY = activeCleanedGeometry?.floors.first?.baseElevationY ?? (headInMap.y - 1.55)
            let existingCount = manifest.pois.filter { $0.category == category }.count
            let trimmed = customName?.trimmingCharacters(in: .whitespacesAndNewlines) ?? ""
            let resolvedName = trimmed.isEmpty ? "\(category.displayTitle) \(existingCount + 1)" : trimmed

            let newPOI = NamedPOI(
                name: resolvedName,
                category: category,
                floorID: 1,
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

        let snapshotChunks = await sensing.captureAllExistingMeshChunks()
        recorder.mergeWorldSnapshot(snapshotChunks)
        let rooms = sensing.snapshotRooms(mapFromWorld: recorder.mapFromWorld)
        syncScanStats()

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

        let cleaned = await Task.detached(priority: .userInitiated) {
            cleaner.clean(
                chunks: chunksCopy,
                planes: planesCopy,
                walkedTrajectory: trajectoryCopy,
                rooms: rooms
            )
        }.value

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

            // Silently bake NavMesh connectivity preview (0.06m cells / 0.28m radius / 0.22m climb).
            let bakedRegion = await bakeNavMeshRegion(from: cleaned, trajectory: trajectoryCopy, mapID: savedManifest.mapID)

            let wasResuming = recorder.isResumingExistingMap
            activeManifest = savedManifest
            activeCleanedGeometry = cleaned
            navMeshRegion = bakedRegion
            removedNoiseTriangles = cleaned.removedNoiseTriangles
            currentWorldFromMap = recorder.mapOriginTransform
            isRealScaleAligned = true
            matchedRelocalizeAnchorID = savedManifest.anchorNodes.first?.worldAnchorID
            recorder.reset()
            refreshNavMeshHealthReport()

            workspaceRenderer.updateRealScaleTransform(currentWorldFromMap)
            workspaceRenderer.installInspectedMap(
                cleaned: cleaned,
                manifest: savedManifest,
                navMeshRegion: bakedRegion,
                headPoseInWorld: sensing.sampleDevicePose().pose
            )
            applyAllLayerVisibilityToRenderer()
            workspaceRenderer.setInspectionMode(miniature: true, realScale: false)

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

            let bakedRegion = await bakeNavMeshRegion(from: cleaned, trajectory: loaded.manifest.walkedTrajectory, mapID: loaded.manifest.mapID)

            activeManifest = loaded.manifest
            activeCleanedGeometry = cleaned
            navMeshRegion = bakedRegion
            removedNoiseTriangles = cleaned.removedNoiseTriangles
            refreshNavMeshHealthReport()

            workspaceRenderer.installInspectedMap(
                cleaned: cleaned,
                manifest: loaded.manifest,
                navMeshRegion: bakedRegion,
                headPoseInWorld: sensing.sampleDevicePose().pose
            )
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

    func switchToMiniatureInspection() {
        guard activeManifest != nil else { return }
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

        workspaceRenderer.setInspectionMode(miniature: false, realScale: false)
        phase = .relocalizingForRealScale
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
            workspaceRenderer.updatePOIs(updated.pois, highlightedID: highlightedPOIID)
            refreshNavMeshHealthReport()
            refreshSavedMaps()
            statusMessage = "已删除该 POI 标注。"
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
        sensing.onMeshUpdate = { [weak self] id, worldChunk, isRemoval in
            guard let self, self.phase == .scanning else { return }
            if let mapChunk = self.recorder.ingestMesh(id: id, worldChunk: worldChunk, isRemoval: isRemoval) {
                self.workspaceRenderer.upsertLiveScanChunk(mapChunk)
            }
            self.syncScanStats()
        }

        sensing.onPlaneUpdate = { [weak self] id, worldPlane, isRemoval in
            guard let self, self.phase == .scanning else { return }
            self.recorder.ingestPlane(id: id, worldPlane: worldPlane, isRemoval: isRemoval)
            self.syncScanStats()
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
                            self.matchedRelocalizeAnchorID = match.anchorID
                            self.nearestRelocalizeAnchorDistance = match.distanceToHead
                            let blended = self.relocalizer.blendTransform(
                                current: self.currentWorldFromMap,
                                target: match.worldFromMap,
                                alpha: 0.12
                            )
                            self.currentWorldFromMap = blended.transform
                            self.recorder.updateAlignmentDuringResume(worldFromMap: blended.transform)
                            self.workspaceRenderer.updateRealScaleTransform(blended.transform)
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
                            self.matchedRelocalizeAnchorID = match.anchorID
                            self.nearestRelocalizeAnchorDistance = match.distanceToHead
                            let blended = self.relocalizer.blendTransform(
                                current: self.currentWorldFromMap,
                                target: match.worldFromMap,
                                alpha: 0.15
                            )
                            self.currentWorldFromMap = blended.transform
                            self.workspaceRenderer.updateRealScaleTransform(blended.transform)
                        }
                    } else if self.phase == .relocalizingForRealScale || self.phase == .relocalizingForResumeScan {
                        self.tryRelocalizeRealScale(using: self.sensing.liveTrackedWorldAnchors)
                    }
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

        matchedRelocalizeAnchorID = match.anchorID
        nearestRelocalizeAnchorDistance = match.distanceToHead
        currentWorldFromMap = match.worldFromMap
        isRealScaleAligned = true

        if phase == .relocalizingForResumeScan {
            Task { @MainActor [weak self] in
                await self?.enterResumeScanning(mapID: manifest.mapID, worldFromMap: match.worldFromMap)
            }
            return
        }

        workspaceRenderer.updateRealScaleTransform(match.worldFromMap)
        workspaceRenderer.setInspectionMode(miniature: false, realScale: true)
        phase = .inspectingRealScale
        statusMessage = "已通过空间锚点完成 1:1 实景对齐！可环视核对墙体、门洞和 POI 贴合精度。"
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
        navMeshHealthReport = connectivityAnalyzer.analyze(region: navMeshRegion, pois: manifest.pois)
    }

    /// Bakes the NavMesh for `cleaned` and classifies its islands (main floor / cut-off floor /
    /// furniture tops). The engine keeps the region so every path snaps onto the main floor.
    private func bakeNavMeshRegion(
        from cleaned: CleanedBuildingGeometry,
        trajectory: [WalkedTrajectoryPoint],
        mapID: UUID
    ) async -> NavMeshWalkableRegion? {
        guard let resource = try? await navEngine.bake(from: cleaned, attachTo: nil) else {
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
        let region = await Task.detached(priority: .userInitiated) {
            NavMeshWalkableRegion(
                vertices: vertices,
                polygonIndices: polygonIndices,
                floorElevations: floorElevations,
                trajectory: walked
            )
        }.value
        navEngine.setWalkableRegion(region)
        NavMeshDebugExporter.export(
            region: region,
            mapID: mapID,
            floorElevations: floorElevations,
            bakeMilliseconds: navMeshBakeMs
        )
        return region
    }

    private func syncScanStats() {
        scannedChunkCount = recorder.chunkCount
        scannedPlaneCount = recorder.planeCount
        scannedTriangleCount = recorder.totalTriangleCount
        scannedFloorArea = recorder.estimatedFloorArea
        scannedAnchorCount = recorder.anchorCount
        scannedPOICount = recorder.poiCount
        liveScannedPOIs = recorder.pois
        ignoredRemovalCount = recorder.ignoredRemovalCount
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
