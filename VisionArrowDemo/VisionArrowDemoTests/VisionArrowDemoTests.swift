import XCTest
import RealityKit
import simd
@testable import VisionArrowDemo

private extension TrackingInput {
    static func floor(_ id: UUID, _ surface: FloorSurface?) -> TrackingInput {
        .floor(.init(id: id, event: surface == nil ? .removed : .updated, timestamp: 0,
                     alignment: "horizontal", classification: "floor", extent: surface), accepted: surface)
    }
}

private func pose(_ x: Float, _ z: Float = 0, y: Float = 1.6) -> simd_float4x4 {
    var value = matrix_identity_float4x4
    value.columns.3 = [x, y, z, 1]
    return value
}
private func floor(_ x: Float = 8, width: Float = 50, height: Float = 0, id: UUID = UUID()) -> FloorSurface {
    FloorSurface(id: id, transform: pose(x, y: height), width: width, depth: 20)
}

private func meshStrip(from start: Float, to end: Float, low: Float, high: Float) -> [WalkableTriangle] {
    let a = SIMD3<Float>(start, low, -0.50), b = SIMD3<Float>(start, low, 0.50)
    let c = SIMD3<Float>(end, high, 0.50), d = SIMD3<Float>(end, high, -0.50)
    return [WalkableTriangle(a, b, c), WalkableTriangle(a, c, d)].compactMap { $0 }
}

@MainActor private final class FakeTracking: TrackingSource {
    var onInput: ((TrackingInput) -> Void)?
    var isRunning = false
    var device: simd_float4x4? = pose(0)
    var anchors: [UUID: simd_float4x4] = [:]
    var prepared: [UUID: simd_float4x4] = [:]
    var added: [UUID] = []
    var removed: [UUID] = []
    var removalFailures: Set<UUID> = []
    var addFails = false
    var restoreOnStart = false
    var starts = 0
    var stops = 0
    var meshSnapshotSyncs = 0
    func start() async throws {
        starts += 1; isRunning = true
        onInput?(.provider(world: true, running: true, description: "running"))
        if restoreOnStart { for (id, value) in anchors { emit(id, value) } }
    }
    func stop() { stops += 1; isRunning = false }
    func sample() -> DeviceTrackingSample { .init(pose: isRunning ? device : nil, queryTime: 0, reason: device == nil ? "deviceAnchorNil" : "tracked") }
    func prepareAnchor(at pose: simd_float4x4) -> UUID { let id = UUID(); prepared[id] = pose; return id }
    func addAnchor(id: UUID) async throws {
        if addFails { throw CocoaError(.fileWriteUnknown) }
        added.append(id); anchors[id] = prepared[id]
        emit(id, prepared[id]) // exercises .added arriving before addAnchor returns
    }
    func removeAnchor(id: UUID) async throws {
        if removalFailures.contains(id) { throw CocoaError(.fileWriteUnknown) }
        removed.append(id); anchors.removeValue(forKey: id)
        emit(id, nil, event: .removed)
    }
    func emit(_ id: UUID, _ value: simd_float4x4?, tracked: Bool = true, event: ObservationEvent = .updated) {
        onInput?(.waypoint(.init(id: id, event: event, pose: value, isTracked: tracked)))
    }
    func syncMeshSnapshots() { meshSnapshotSyncs += 1 }
}
@MainActor private final class Clock { var time: Double = 0 }
@MainActor private final class Fixture {
    let root: URL
    let source = FakeTracking()
    let clock = Clock()
    let model: RouteModel
    let store: RouteStore
    let recorder: NavigationTestRecorder
    init(root: URL? = nil, configuration: NavigationConfiguration = .init()) {
        self.root = root ?? FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        store = RouteStore(root: self.root.appendingPathComponent("SavedRoutes"))
        recorder = NavigationTestRecorder(root: self.root.appendingPathComponent("NavigationTests"))
        let clock = clock
        var config = configuration; config.calibrationWindow = 0
        model = RouteModel(tracking: source, store: store, recorder: recorder, now: { clock.time }, automaticSampling: false, configuration: config)
    }
    func start() async { await model.startTracking(); model.samplePosition() }
    func move(_ x: Float, _ z: Float = 0, y: Float = 1.6) {
        source.device = pose(x, z, y: y)
        clock.time += 0.1
        model.samplePosition()
    }
    func record(count: Int = 3, spacing: Float = 3) async {
        await start(); await model.chooseMode(.custom); await model.beginMarking(); await model.recordStart()
        for i in 1..<(count - 1) { move(Float(i) * spacing); await model.addTurn() }
        move(Float(count - 1) * spacing); await model.recordEnd()
        move(0)
    }
    func navigateLastSegment() async {
        await record(count: 6)
        model.apply(.floor(UUID(), floor()))
        await model.startNavigation()
        for i in 1...4 { move(Float(i) * 3) }
    }
    func save() async -> UUID {
        let saved = await model.saveRoute(name: "测试走廊", startDescription: "门口")
        XCTAssertTrue(saved, model.message ?? "")
        return model.routeID!
    }
    func calibrate() async {
        let value = floor()
        model.apply(.floor(value.id, value))
        await model.calibrateFallback(scopes: [(1, 0, 3)], confirmedFlat: true)
    }
}

@MainActor
final class VisionArrowDemoTests: XCTestCase {
    func testPanelRequestSurvivesClosedWindowAndRejectsDuplicateOrStaleCallbacks() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let runID = f.model.currentRun?.id
        XCTAssertTrue(f.model.requestPanelAction(.saveRoute))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        let token = try XCTUnwrap(f.model.panelActionWindowRequestID)
        XCTAssertEqual(f.model.panelAction?.stage, .waitingForWindow)
        f.model.checkPanelActionPresentation(token)
        XCTAssertTrue(f.model.panelActionFeedback?.contains("尚未显示") == true)
        XCTAssertFalse(f.model.isBusy)
        XCTAssertFalse(f.model.requestPanelAction(.returnHome))
        XCTAssertEqual(f.model.panelAction?.id, id)
        XCTAssertEqual(f.model.panelAction?.kind, .saveRoute)
        XCTAssertNotEqual(f.model.panelActionWindowRequestID, token)
        f.model.panelActionPresented(id)
        XCTAssertEqual(f.model.panelAction?.stage, .awaitingUser)
        f.model.checkPanelActionPresentation(token) // stale timeout cannot overwrite presentation feedback
        XCTAssertFalse(f.model.panelActionFeedback?.contains("尚未显示") == true)
        f.model.panelActionWindowClosed(id)
        XCTAssertEqual(f.model.panelAction?.id, id)
        XCTAssertEqual(f.model.panelAction?.stage, .waitingForWindow)
        f.model.reopenPanelAction(); f.model.panelActionPresented(id)
        f.model.cancelPanelAction(id)
        XCTAssertNil(f.model.panelAction)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        let nextID = try XCTUnwrap(f.model.panelAction?.id)
        f.model.cancelPanelAction(id); f.model.panelActionPresented(id); f.model.finishPanelReturn(id)
        XCTAssertEqual(f.model.panelAction?.id, nextID)
        f.model.cancelPanelAction(nextID)
        await f.model.stopTracking()
    }
    func testPanelSaveKeepsNavigationAndWritesOrderedInteractionEvents() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let routeID = try XCTUnwrap(f.model.routeID)
        let runID = f.model.currentRun?.id, target = f.model.targetIndex
        let before = f.model.layout.statistics
        XCTAssertTrue(f.model.requestPanelAction(.saveRoute))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        f.model.panelActionWindowRequested(try XCTUnwrap(f.model.panelActionWindowRequestID))
        f.model.panelActionPresented(id)
        async let first = f.model.savePanelRoute(id, name: "面板保存", startDescription: "门口")
        async let second = f.model.savePanelRoute(id, name: "重复提交", startDescription: "")
        let results = await [first, second]
        XCTAssertEqual(results.filter { $0 }.count, 1)
        XCTAssertNil(f.model.panelAction)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertEqual(f.model.targetIndex, target)
        XCTAssertEqual(f.model.layout.statistics, before)
        XCTAssertFalse(f.model.canSave)
        await f.model.flushLogs()
        let directory = f.root.appendingPathComponent("NavigationTests/\(routeID)")
        let file = try XCTUnwrap(FileManager.default.contentsOfDirectory(at: directory, includingPropertiesForKeys: nil).first { $0.pathExtension == "jsonl" })
        let events = try Data(contentsOf: file).split(separator: 0x0A).map { try JSONDecoder().decode(NavigationLogEvent.self, from: Data($0)) }
        let operation = events.filter { $0.fields["operationID"] == id.uuidString }
        XCTAssertEqual(operation.filter { $0.event == "ui.saveStarted" }.count, 1)
        let names = operation.map(\.event)
        let expected = ["ui.buttonTapped", "ui.requested", "ui.windowOpenRequested", "ui.presented", "ui.saveStarted", "ui.saveSucceeded", "ui.completed"]
        XCTAssertEqual(names, expected)
        let definition = try await f.store.load(routeID)
        XCTAssertEqual(definition.trialNumber, 1)
        await f.model.stopTracking()
    }
    func testPanelHomeDecisionCancelLeavesUnsavedNavigationIntact() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let idBefore = f.model.routeID, runID = f.model.currentRun?.id
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        f.model.panelActionPresented(id)
        let returned = await f.model.returnPanelHome(id)
        XCTAssertFalse(returned)
        XCTAssertEqual(f.model.panelAction?.stage, .awaitingUser)
        XCTAssertFalse(f.model.isBusy)
        f.model.cancelPanelAction(id)
        XCTAssertNil(f.model.panelAction)
        XCTAssertEqual(f.model.routeID, idBefore)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertTrue(f.model.isSessionActive)
        XCTAssertTrue(f.source.removed.isEmpty)
        await f.model.stopTracking()
    }
    func testPanelSavedHomeWaitsForSpaceDismissalAndFinishesOnce() async throws {
        let f = Fixture(); await f.record(); let savedID = await f.save(); await f.model.startNavigation()
        f.model.isImmersivePresented = true
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        f.model.panelActionPresented(id)
        f.model.finishPanelReturn(id) // cannot finish before model cleanup
        XCTAssertNotNil(f.model.panelAction)
        let returned = await f.model.returnPanelHome(id)
        XCTAssertTrue(returned)
        XCTAssertEqual(f.model.panelAction?.stage, .closingSpace)
        XCTAssertTrue(f.model.isImmersivePresented)
        XCTAssertNil(f.model.entryMode)
        XCTAssertFalse(f.model.isSessionActive)
        XCTAssertTrue(f.source.removed.isEmpty)
        let definition = try await f.store.load(savedID)
        XCTAssertEqual(definition.waypoints.count, 3)
        f.model.finishPanelReturn(id); f.model.finishPanelReturn(id)
        XCTAssertNil(f.model.panelAction)
        XCTAssertFalse(f.model.isImmersivePresented)
        XCTAssertFalse(f.model.isPanelActionCommitting)
        await f.model.refreshHistory()
        XCTAssertEqual(f.model.history.count, 1)
        XCTAssertEqual(f.source.stops, 1)
    }
    func testPanelSaveFailureStaysOpenAndRetryCanSaveThenReturn() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let routeID = try XCTUnwrap(f.model.routeID)
        let runID = f.model.currentRun?.id
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        f.model.panelActionPresented(id)
        let root = f.root.appendingPathComponent("SavedRoutes"), backup = f.root.appendingPathComponent("saved-backup")
        try FileManager.default.moveItem(at: root, to: backup)
        try Data("blocked".utf8).write(to: root)
        let failed = await f.model.savePanelRoute(id, name: "失败后重试", startDescription: "", returnAfterSaving: true)
        XCTAssertFalse(failed)
        XCTAssertEqual(f.model.panelAction?.id, id)
        XCTAssertEqual(f.model.panelAction?.stage, .awaitingUser)
        XCTAssertFalse(f.model.isBusy)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertTrue(f.model.panelActionFeedback?.contains("失败") == true)
        try FileManager.default.removeItem(at: root)
        try FileManager.default.moveItem(at: backup, to: root)
        let saved = await f.model.savePanelRoute(id, name: "失败后重试", startDescription: "", returnAfterSaving: true)
        XCTAssertTrue(saved)
        XCTAssertEqual(f.model.panelAction?.stage, .closingSpace)
        XCTAssertTrue(f.source.removed.isEmpty)
        let definition = try await f.store.load(routeID)
        XCTAssertEqual(definition.name, "失败后重试")
        f.model.finishPanelReturn(id)
        XCTAssertNil(f.model.panelAction)
    }
    func testPanelDiscardReturnsWithoutDeletingOtherSavedRoute() async throws {
        let f = Fixture(); await f.record(); let savedID = await f.save()
        let protected = Set(f.model.waypoints.map(\.id))
        await f.record(); await f.model.startNavigation()
        let draft = Set(f.model.waypoints.map(\.id))
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        f.model.panelActionPresented(id)
        let returned = await f.model.returnPanelHome(id, discardDraft: true)
        XCTAssertTrue(returned)
        f.model.finishPanelReturn(id)
        XCTAssertEqual(Set(f.source.removed), draft)
        XCTAssertTrue(protected.isSubset(of: Set(f.source.anchors.keys)))
        let library = try await f.store.list()
        XCTAssertEqual(library.map(\.id), [savedID])
        XCTAssertNil(f.model.entryMode)
    }
    func testPanelStaleRouteRequestCannotSaveAnotherRoute() async throws {
        let f = Fixture(); await f.record()
        XCTAssertTrue(f.model.requestPanelAction(.saveRoute))
        let id = try XCTUnwrap(f.model.panelAction?.id)
        await f.model.chooseMode(.custom, discardDraft: true)
        await f.model.beginMarking(); await f.model.recordStart()
        let saved = await f.model.savePanelRoute(id, name: "stale", startDescription: "")
        XCTAssertFalse(saved)
        f.model.panelActionPresented(id)
        XCTAssertNil(f.model.panelAction)
        XCTAssertEqual(f.model.waypoints.count, 1)
        await f.model.stopTracking()
    }
    func testPanelSaveDisabledForIncompleteAndAlreadySavedRoutes() async {
        let f = Fixture(); await f.start(); await f.model.chooseMode(.custom); await f.model.beginMarking(); await f.model.recordStart()
        XCTAssertFalse(f.model.requestPanelAction(.saveRoute))
        XCTAssertNil(f.model.panelAction)
        XCTAssertTrue(f.model.panelActionFeedback?.contains("完成路线") == true)
        await f.model.chooseMode(.custom, discardDraft: true)
        await f.record(); _ = await f.save()
        XCTAssertFalse(f.model.requestPanelAction(.saveRoute))
        XCTAssertNil(f.model.panelAction)
        XCTAssertTrue(f.model.panelActionFeedback?.contains("已保存") == true)
        XCTAssertTrue(f.model.requestPanelAction(.returnHome))
        f.model.cancelPanelAction(f.model.panelAction!.id)
        await f.model.stopTracking()
    }
    func testSaveDuringNavigationThenReturnHomeKeepsSavedAnchorsAndCounts() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation(); f.move(1)
        let routeID = try XCTUnwrap(f.model.routeID)
        let runID = try XCTUnwrap(f.model.currentRun?.id)
        let pointIDs = f.model.waypoints.map(\.id)
        let target = f.model.targetIndex
        let saved = await f.model.saveRoute(name: "导航中保存", startDescription: "原起点")
        XCTAssertTrue(saved)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertEqual(f.model.targetIndex, target)
        XCTAssertFalse(f.model.canSave)
        let returned = await f.model.returnToRouteSelection()
        XCTAssertTrue(returned)
        XCTAssertNil(f.model.entryMode)
        XCTAssertEqual(f.model.phase, .idle)
        XCTAssertTrue(f.model.waypoints.isEmpty)
        XCTAssertFalse(f.model.isSessionActive)
        XCTAssertTrue(f.source.removed.isEmpty)
        let definition = try await f.store.load(routeID)
        XCTAssertEqual(definition.waypoints.map(\.id), pointIDs)
        XCTAssertEqual(definition.trialNumber, 1)
        await f.model.stopTracking(); await f.model.refreshHistory()
        XCTAssertEqual(f.model.history.count, 1)
        XCTAssertEqual(f.model.history.first?.id, runID)
        XCTAssertEqual(f.model.history.first?.result, "aborted")
        XCTAssertEqual(f.source.stops, 1)
    }
    func testReturnHomeWithoutDraftDecisionLeavesNavigationActive() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let runID = try XCTUnwrap(f.model.currentRun?.id)
        let returned = await f.model.returnToRouteSelection()
        XCTAssertFalse(returned)
        XCTAssertEqual(f.model.entryMode, .custom)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertEqual(f.model.currentRun?.id, runID)
        XCTAssertTrue(f.model.isSessionActive)
        XCTAssertEqual(f.model.waypoints.count, 3)
        XCTAssertTrue(f.source.removed.isEmpty)
        await f.model.stopTracking()
    }
    func testDiscardDraftOnReturnHomePreservesOtherSavedRoute() async throws {
        let f = Fixture(); await f.record(); let savedID = await f.save()
        let savedAnchors = Set(f.model.waypoints.map(\.id))
        await f.record(); await f.model.startNavigation()
        let draftAnchors = Set(f.model.waypoints.map(\.id))
        let returned = await f.model.returnToRouteSelection(discardDraft: true)
        XCTAssertTrue(returned)
        XCTAssertNil(f.model.entryMode)
        XCTAssertFalse(f.model.isSessionActive)
        XCTAssertEqual(Set(f.source.removed), draftAnchors)
        XCTAssertTrue(savedAnchors.isSubset(of: Set(f.source.anchors.keys)))
        let library = try await f.store.list()
        XCTAssertEqual(library.map(\.id), [savedID])
        await f.model.refreshHistory()
        XCTAssertEqual(f.model.history.first?.result, "aborted")
    }
    func testFailedSaveCannotBypassUnsavedRouteReturnGuard() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        let root = f.root.appendingPathComponent("SavedRoutes")
        try FileManager.default.removeItem(at: root)
        try Data("unwritable store".utf8).write(to: root)
        let saved = await f.model.saveRoute(name: "保存失败", startDescription: "")
        XCTAssertFalse(saved)
        XCTAssertNil(f.model.savedDefinition)
        let returned = await f.model.returnToRouteSelection()
        XCTAssertFalse(returned)
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertEqual(f.model.waypoints.count, 3)
        XCTAssertTrue(f.source.removed.isEmpty)
        await f.model.stopTracking()
    }
    func testDeviceLossInvalidatesMarkingReturningAndArrivedPhases() async {
        for stage in ["marking", "returning", "arrived"] {
            let f = Fixture(); await f.record()
            if stage == "marking" { await f.model.undoLastWaypoint() }
            if stage == "arrived" { await f.model.startNavigation(); f.move(3); f.move(6) }
            let epoch = f.model.coordinateEpoch
            f.source.device = nil; f.model.samplePosition()
            XCTAssertGreaterThan(f.model.coordinateEpoch, epoch, stage)
            f.move(0)
            XCTAssertEqual(f.model.coordinateValidity, .needsRevalidation, stage)
            XCTAssertEqual(f.model.layout.statistics.visible, 0, stage)
            await f.model.stopTracking()
        }
    }
    func testBoundedLogOverflowIsReportedWithoutBlockingNavigation() async {
        let f = Fixture(); await f.record(); await f.model.startNavigation(); await f.model.flushLogs()
        for _ in 0..<1100 { f.model.apply(.floor(UUID(), nil)) }
        XCTAssertGreaterThan(f.model.droppedEventCount, 0)
        XCTAssertEqual(f.model.navigationBlockReason, .none)
        await f.model.stopTracking(); await f.model.refreshHistory()
        XCTAssertGreaterThan(f.model.history.first?.droppedEventCount ?? 0, 0)
    }
    func testCalibrationRejectsUnstableSourceAndClearRemovesReference() async {
        let f = Fixture(); await f.record()
        let source = floor(); f.model.apply(.floor(source.id, source))
        let calibration = Task { await f.model.calibrateFallback(scopes: [(1, 0, 3)], confirmedFlat: true) }
        while !f.model.isBusy { await Task.yield() }
        f.model.apply(.floor(source.id, floor(height: 0.1, id: source.id)))
        await calibration.value
        XCTAssertNil(f.model.fallbackReference)
        XCTAssertTrue(f.model.message?.contains("不稳定") == true)
        await f.calibrate(); XCTAssertNotNil(f.model.fallbackReference)
        await f.model.clearRoute()
        XCTAssertNil(f.model.fallbackReference)
        XCTAssertTrue(f.model.waypoints.isEmpty)
        await f.model.stopTracking()
    }
    func testRelocalizingFromLaterSegmentResetsTargetToStart() async {
        let f = Fixture(); await f.navigateLastSegment(); _ = await f.save()
        XCTAssertEqual(f.model.targetIndex, 5)
        f.source.restoreOnStart = false
        await f.model.relocalize()
        f.source.emit(f.model.waypoints[0].id, pose(0))
        f.source.emit(f.model.waypoints[1].id, pose(3))
        f.move(0)
        XCTAssertEqual(f.model.targetIndex, 1)
        XCTAssertEqual(f.model.navigationBlockReason, .none)
        XCTAssertTrue(f.model.canStartNavigation)
        await f.model.stopTracking()
    }
    func testExportUsesFixedSequenceCutoffAndRunFilename() async throws {
        let f = Fixture(); await f.record(); let routeID = await f.save()
        await f.model.startNavigation()
        let runID = try XCTUnwrap(f.model.currentRun?.id)
        await f.model.flushLogs()
        let late = NavigationLogEvent(schemaVersion: 1, sequence: 999999, date: Date(), monotonicTime: 0,
            appRunID: f.model.appRunID, routeID: routeID, testRunID: runID, sessionGeneration: 1, coordinateEpoch: 1,
            event: "afterExportCutoff", fields: [:])
        try await f.recorder.append(late)
        let url = try await f.recorder.export(routeID: routeID, currentAppRun: f.model.appRunID, testRunID: runID, sequenceCutoff: 999998)
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        let events = try XCTUnwrap(json["events"] as? [[String: Any]])
        XCTAssertFalse(events.contains { $0["event"] as? String == "afterExportCutoff" })
        XCTAssertTrue(url.lastPathComponent.contains(runID.uuidString))
        let summaries = try XCTUnwrap(json["summaries"] as? [[String: Any]])
        XCTAssertEqual(summaries.first?["isSavedRoute"] as? Bool, true)
        XCTAssertNotNil(summaries.first?["systemVersion"])
        await f.model.stopTracking()
    }
    func testAnchorAddFailureCannotSaveIncompleteRoute() async {
        let f = Fixture(); await f.start(); await f.model.chooseMode(.custom); await f.model.beginMarking()
        f.source.addFails = true; await f.model.recordStart()
        XCTAssertTrue(f.model.waypoints.isEmpty)
        XCTAssertFalse(f.model.canSave)
        XCTAssertNotNil(f.model.message)
        await f.model.stopTracking()
    }
    func testNonFiniteCurrentPoseCannotRenderOrAdvance() async {
        let f = Fixture(); await f.navigateLastSegment()
        f.source.emit(f.model.waypoints[5].id, pose(.nan))
        f.move(15)
        XCTAssertEqual(f.model.navigationBlockReason, .localSegmentUnavailable)
        XCTAssertEqual(f.model.layout.statistics.visible, 0)
        XCTAssertEqual(f.model.phase, .navigating)
        await f.model.stopTracking()
    }
    func testMixedDetectedFallbackAndMissingFloorStatistics() async {
        let s = scope(b: [8, 1.6, 0])
        let reference = FallbackFloorReference(id: UUID(), source: floor(), routeID: UUID(), generation: 1, epoch: 1,
            calibratedAt: Date(), scopes: [SegmentScope(index: 1, startID: s.startID, endID: s.endID, a: s.a, b: s.b, from: 2, to: 4)], halfWidth: 0.75)
        let layout = RouteLayout.make(current: s, next: nil, device: s.a, floors: [floor(1, width: 2)],
            fallback: reference, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(layout.statistics.candidate, 12)
        XCTAssertEqual(layout.statistics.placed, 6)
        XCTAssertEqual(layout.statistics.fallback, 3)
        XCTAssertEqual(layout.statistics.missing, 6)
        XCTAssertEqual(layout.statistics.coverage, "partial")
    }
    // T01/T11/T12: each scenario starts with the same independent, valid P5→P6.
    func testRemoteAnchorSilenceUntrackedAndRemovedDoNotGateLocalSegment() async {
        for event in ["silent", "untracked", "removed"] {
            let f = Fixture(); await f.navigateLastSegment()
            XCTAssertEqual(f.model.targetIndex, 5)
            let remote = f.model.waypoints[0].id
            if event == "untracked" { f.source.emit(remote, pose(0), tracked: false) }
            if event == "removed" { f.source.emit(remote, nil, event: .removed) }
            f.clock.time += 60; f.model.samplePosition()
            XCTAssertEqual(f.model.navigationBlockReason, .none, event)
            XCTAssertGreaterThan(f.model.layout.statistics.visible, 0, event)
            if event != "silent" { XCTAssertFalse(f.model.hasTrackedRoute) }
            await f.model.stopTracking()
        }
    }
    func testEitherCurrentEndpointRemovalStopsArrowsAndProgress() async {
        for index in [4, 5] {
            let f = Fixture(); await f.navigateLastSegment()
            f.source.emit(f.model.waypoints[index].id, nil, event: .removed)
            f.move(15)
            XCTAssertEqual(f.model.navigationBlockReason, .localSegmentUnavailable)
            XCTAssertEqual(f.model.layout.statistics.visible, 0)
            XCTAssertEqual(f.model.targetIndex, 5)
            XCTAssertEqual(f.model.phase, .navigating)
            await f.model.stopTracking()
        }
    }
    func testLocalUntrackedRecoveryUsesNewValidObservation() async {
        let f = Fixture(); await f.navigateLastSegment()
        let id = f.model.waypoints[4].id
        f.source.emit(id, pose(100), tracked: false)
        XCTAssertEqual(f.model.layout.statistics.visible, 0)
        f.source.emit(id, pose(12))
        XCTAssertEqual(f.model.navigationBlockReason, .none)
        XCTAssertEqual(f.model.usablePosition(for: 4)?.x, 12)
        await f.model.stopTracking()
    }
    func testDeviceLossLatchesUntilExplicitRelocalization() async {
        let f = Fixture(); await f.record(); _ = await f.save()
        await f.model.startNavigation()
        f.source.device = nil; f.model.samplePosition()
        XCTAssertEqual(f.model.coordinateValidity, .needsRevalidation)
        XCTAssertNil(f.model.currentRun)
        f.source.device = pose(0); f.model.samplePosition()
        XCTAssertFalse(f.model.canStartNavigation)
        XCTAssertEqual(f.model.layout.statistics.visible, 0)
        f.source.restoreOnStart = true
        await f.model.relocalize(); f.model.samplePosition()
        XCTAssertTrue(f.model.canStartNavigation)
        await f.model.stopTracking()
    }
    func testStartupNilDoesNotRepeatedlyInvalidateEpoch() async {
        let f = Fixture(); f.source.device = nil; await f.start()
        let epoch = f.model.coordinateEpoch
        for _ in 0..<10 { f.model.samplePosition() }
        XCTAssertEqual(f.model.coordinateEpoch, epoch)
        await f.model.stopTracking()
    }
    func testNoFloorAllowsStartAndRecoveryKeepsRunID() async {
        let f = Fixture(); await f.record()
        XCTAssertTrue(f.model.canStartNavigation)
        await f.model.startNavigation()
        let run = f.model.currentRun?.id
        XCTAssertEqual(f.model.layout.statistics.coverage, "unavailable")
        let value = floor(); f.model.apply(.floor(value.id, value))
        XCTAssertGreaterThan(f.model.layout.statistics.visible, 0)
        XCTAssertEqual(f.model.currentRun?.id, run)
        await f.model.stopTracking()
    }
    func testOffRouteHysteresisAndRecovery() async {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        f.move(1, 1.2)
        XCTAssertFalse(f.model.isOffRoute)
        f.clock.time += 0.6; f.model.samplePosition()
        XCTAssertTrue(f.model.isOffRoute)
        f.move(1, 0.8); XCTAssertTrue(f.model.isOffRoute)
        f.move(1, 0.5); XCTAssertFalse(f.model.isOffRoute)
        await f.model.stopTracking()
    }
    func testRejoinUsesClampedPointAndScopedFloorForRingAndArrows() async throws {
        let f = Fixture()
        await f.record(spacing: 8)
        let ground = floor(0, width: 1)
        f.model.apply(.floor(ground.id, ground))
        await f.model.calibrateFallback(scopes: [(1, 0, 5)], confirmedFlat: true)
        await f.model.startNavigation()
        f.move(4.1, 1.2)
        f.clock.time += 0.6
        f.model.samplePosition()
        let target = try XCTUnwrap(f.model.directionTarget)
        XCTAssertEqual(target.key.kind, .rejoin)
        XCTAssertEqual(target.point, [4.1, 1.6, 0])
        XCTAssertEqual(target.distance, 1.2, accuracy: 0.001)
        let renderer = RouteRenderer()
        renderer.sync(with: f.model)
        let ring = try XCTUnwrap(renderer.root.findEntity(named: "rejoinRing"))
        XCTAssertTrue(ring.isEnabled)
        XCTAssertEqual(ring.position, [4.1, 0.01, 0])
        XCTAssertEqual(f.model.activeSegmentIndices(), [1])
        XCTAssertEqual(f.model.layout.statistics, LayoutStatistics(candidate: 4, placed: 3, visible: 3, fallback: 3, coverage: "partial"))
        let broadFloor = floor()
        f.model.apply(.floor(broadFloor.id, broadFloor))
        XCTAssertEqual(f.model.layout.statistics, LayoutStatistics(candidate: 4, placed: 4, visible: 4, fallback: 0, coverage: "complete"))
        f.model.apply(.floor(broadFloor.id, nil))
        f.move(9, 1.2)
        renderer.sync(with: f.model)
        XCTAssertFalse(ring.isEnabled)
        XCTAssertEqual(f.model.directionTarget?.point, [8, 1.6, 0])
        XCTAssertEqual(f.model.targetIndex, 1)
        f.move(-2)
        renderer.sync(with: f.model)
        XCTAssertEqual(f.model.directionTarget?.point, [0, 1.6, 0])
        XCTAssertTrue(ring.isEnabled)
        f.move(1, 0.7)
        renderer.sync(with: f.model)
        XCTAssertNil(f.model.directionTarget)
        XCTAssertFalse(ring.isEnabled)
        await f.model.stopTracking()
    }

    func testWaitingClearsOnDepartureAndEndpointLossRestartsDwell() async {
        let f = Fixture()
        await f.record()
        await f.model.startNavigation()
        let turn = f.model.waypoints[1].id, end = f.model.waypoints[2].id
        f.source.emit(end, nil, event: .removed)
        f.move(3, 0.72)
        XCTAssertEqual(f.model.waitingForNextIndex, 2)
        f.move(2, 0.8)
        XCTAssertNil(f.model.waitingForNextIndex)
        XCTAssertEqual(f.model.navigationBlockReason, .none)
        f.move(2, 1.3)
        f.clock.time += 0.6
        f.model.samplePosition()
        XCTAssertTrue(f.model.isOffRoute)
        f.source.emit(turn, nil, event: .removed)
        XCTAssertFalse(f.model.isOffRoute)
        XCTAssertNil(f.model.directionTarget)
        XCTAssertEqual(f.model.layout.statistics.visible, 0)
        f.clock.time += 2
        f.source.emit(turn, pose(3))
        f.model.samplePosition()
        XCTAssertFalse(f.model.isOffRoute)
        f.clock.time += 0.6
        f.model.samplePosition()
        XCTAssertTrue(f.model.isOffRoute)
        f.move(3, 0.72)
        XCTAssertEqual(f.model.waitingForNextIndex, 2)
        f.source.emit(end, pose(6))
        f.model.samplePosition()
        XCTAssertEqual(f.model.targetIndex, 2)
        await f.model.stopTracking()
    }

    func testFinalDirectionUsesFixedCandidatesAndHysteresisWithoutGround() async {
        let f = Fixture()
        await f.record(spacing: 8)
        await f.model.startNavigation()
        f.move(8)
        f.move(15.45, 0.73)
        XCTAssertNil(f.model.directionTarget)
        f.move(15.55, 0.73)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .destination)
        XCTAssertEqual(f.model.directionTarget?.distance ?? 0, hypot(0.45, 0.73), accuracy: 0.001)
        f.move(15.30, 0.73)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .destination)
        f.move(15.25, 0.73)
        XCTAssertNil(f.model.directionTarget)
        f.move(16, 1.2)
        f.clock.time += 0.6
        f.model.samplePosition()
        XCTAssertEqual(f.model.directionTarget?.key.kind, .rejoin)
        f.move(16, 0.65)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .destination)
        f.move(16, 0.54)
        XCTAssertEqual(f.model.phase, .arrived)
        XCTAssertNil(f.model.directionTarget)
        await f.model.stopTracking()
    }

    func testRawPlaneFilteringAndCornerDiagnostics() async throws {
        let f = Fixture()
        await f.record()
        await f.model.startNavigation()
        let surface = floor()
        let raw = PlaneObservation(id: surface.id, event: .updated, timestamp: 23.5, alignment: "horizontal",
                                   classification: "table", extent: surface)
        let tick = f.model.renderTick
        f.model.apply(.floor(raw, accepted: nil))
        XCTAssertEqual(f.model.renderTick, tick)
        f.model.apply(.floor(surface.id, surface))
        XCTAssertGreaterThan(f.model.layout.statistics.visible, 0)
        f.model.apply(.floor(raw, accepted: nil))
        XCTAssertEqual(f.model.floorPlaneCount, 0)
        XCTAssertEqual(f.model.layout.statistics.visible, 0)
        f.move(1, 1.2)
        f.clock.time += 0.6
        for _ in 0..<3 { f.model.samplePosition() }
        let routeID = try XCTUnwrap(f.model.routeID)
        await f.model.stopTracking()
        await f.model.exportLogs(routeID: routeID)
        let url = try XCTUnwrap(f.model.exportURL)
        struct Export: Decodable { let events: [NavigationLogEvent] }
        let rows = try JSONDecoder().decode(Export.self, from: Data(contentsOf: url)).events
        let rejected = rows.filter { $0.event == "floorUpdated" && $0.fields["classification"] == "table" }
        XCTAssertEqual(rejected.count, 2)
        let plane = try XCTUnwrap(rejected.first)
        XCTAssertEqual(plane.pose, surface.transform.values)
        XCTAssertEqual(plane.fields["event"], "updated")
        XCTAssertEqual(plane.fields["sourceTimestamp"], "23.5")
        XCTAssertEqual(plane.fields["available"], "false")
        XCTAssertEqual(plane.fields["width"], String(surface.width))
        let entered = rows.filter { $0.event == "offRouteEntered" }
        XCTAssertEqual(entered.count, 1)
        let entry = try XCTUnwrap(entered.first)
        XCTAssertEqual(entry.fields["target"], "1")
        XCTAssertEqual(entry.fields["nextState"], "available")
        XCTAssertEqual(entry.fields["nextLength"], "3.0")
        XCTAssertEqual(entry.fields["nextProj"], "-2.0")
        XCTAssertEqual(entry.fields["segmentDist"], "1.2")
        XCTAssertTrue(rows.contains { $0.event == "deviceSample" && $0.testRunID == entry.testRunID &&
            $0.fields["nextDist"] == entry.fields["nextDist"] })
    }

    func testPanelBearingSidePitchRearHysteresisAndPoseLoss() throws {
        let direction = PanelDirection()
        func update(_ degrees: Float, horizontal: Float = 1) {
            var device = pose(0)
            device.columns.2 = [0, sqrt(max(0, 1 - horizontal * horizontal)), horizontal, 0]
            let radians = degrees * .pi / 180
            let target = DirectionTarget(key: .init(kind: .rejoin, segment: 1, epoch: 1),
                point: [sin(radians), 1.6, -cos(radians)], distance: 1)
            direction.update(pose: device, target: target)
        }
        for angle: Float in [-90, 0, 90] {
            update(angle)
            XCTAssertEqual(try XCTUnwrap(direction.angle), Double(angle), accuracy: 0.001)
        }
        update(-140)
        XCTAssertTrue(direction.needsTurn)
        update(125)
        XCTAssertTrue(direction.needsTurn)
        update(115)
        XCTAssertFalse(direction.needsTurn)
        update(150, horizontal: 0.20)
        XCTAssertTrue(direction.needsTurn)
        update(150, horizontal: 0.17)
        XCTAssertNil(direction.angle)
        XCTAssertFalse(direction.needsTurn)
        update(150, horizontal: 0.22)
        XCTAssertNil(direction.angle)
        update(150, horizontal: 0.25)
        XCTAssertTrue(direction.needsTurn)
        direction.update(pose: nil, target: .init(key: .init(kind: .rejoin, segment: 1, epoch: 1),
                                                    point: [0, 1.6, 1], distance: 1))
        XCTAssertNil(direction.angle)
        XCTAssertFalse(direction.needsTurn)
    }
    func testProviderAndAuthorizationFailuresPause() async {
        for input in [TrackingInput.provider(world: true, running: false, description: "error"), .authorization(allowed: false, description: "denied")] {
            let f = Fixture(); await f.record(); await f.model.startNavigation()
            f.model.apply(input)
            XCTAssertEqual(f.model.coordinateValidity, .needsRevalidation)
            XCTAssertEqual(f.model.layout.statistics.visible, 0)
            XCTAssertNil(f.model.currentRun)
            await f.model.stopTracking()
        }
    }
    func testPendingAnchorCannotStart() async {
        let f = Fixture(); await f.record(); let id = await f.save()
        await f.model.clearRoute()
        await f.model.stopTracking(); await f.start(); await f.model.loadRoute(id)
        XCTAssertFalse(f.model.canStartNavigation)
        XCTAssertEqual(f.model.loadState, .localizing)
        await f.model.stopTracking()
    }
    func testSavedAnchorsSurviveStopUnloadAndNewDraft() async throws {
        let f = Fixture(); await f.record(); let id = await f.save()
        let savedIDs = Set(f.model.waypoints.map(\.id))
        await f.model.stopTracking(); await f.model.stopTracking()
        XCTAssertTrue(f.source.removed.isEmpty)
        await f.start(); await f.model.clearRoute(); await f.model.chooseMode(.custom); await f.model.beginMarking()
        XCTAssertTrue(Set(f.source.removed).isDisjoint(with: savedIDs))
        let stored = try await f.store.load(id)
        XCTAssertEqual(Set(stored.waypoints.map(\.id)), savedIDs)
        await f.model.stopTracking()
    }
    func testNewSessionRestoresIDsUsingChangedWorldOrigin() async throws {
        let first = Fixture(); await first.record(); let id = await first.save()
        let original = first.source.anchors
        await first.model.stopTracking()
        let next = Fixture(root: first.root)
        var transform = simd_float4x4(simd_quatf(angle: .pi / 2, axis: [0, 1, 0]))
        transform.columns.3 = [50, 0, 20, 1]
        next.source.anchors = original.mapValues { transform * $0 }
        next.source.device = transform * pose(0)
        next.source.restoreOnStart = true
        await next.model.loadRoute(id)
        XCTAssertFalse(next.model.canStartNavigation)
        await next.start()
        XCTAssertTrue(next.model.canStartNavigation)
        XCTAssertEqual(next.model.usablePosition(for: 0)!.x, 50, accuracy: 0.001)
        XCTAssertEqual(next.model.usablePosition(for: 0)!.z, 20, accuracy: 0.001)
        XCTAssertTrue(next.source.added.isEmpty)
        await next.model.startNavigation()
        XCTAssertEqual(next.model.phase, .navigating)
        await next.model.stopTracking()
    }
    func testOnlyFirstSegmentNeededForRestorationAndLateSelectionWorks() async {
        let first = Fixture(); await first.record(count: 6); let id = await first.save()
        let points = first.model.waypoints
        await first.model.stopTracking()
        let next = Fixture(root: first.root)
        await next.start()
        next.source.emit(points[0].id, pose(0))
        next.source.emit(points[1].id, pose(3))
        await next.model.loadRoute(id)
        XCTAssertTrue(next.model.canStartNavigation)
        XCTAssertFalse(next.model.hasTrackedRoute)
        await next.model.stopTracking()
    }
    func testOneAnchorTimeoutAndWrongEnvironmentDoNotRecreateRoute() async {
        let first = Fixture(); await first.record(); let id = await first.save(); let origin = first.model.waypoints[0].id
        await first.model.stopTracking()
        let f = Fixture(root: first.root); await f.start(); await f.model.loadRoute(id)
        f.source.emit(UUID(), pose(0)) // unrelated scene
        f.source.emit(origin, pose(0))
        f.clock.time = 31; f.model.samplePosition()
        XCTAssertEqual(f.model.loadState, .unresolved)
        XCTAssertFalse(f.model.canStartNavigation)
        XCTAssertTrue(f.source.added.isEmpty)
        XCTAssertTrue(f.source.removed.isEmpty)
        await f.model.stopTracking()
    }
    func testLengthMismatchRejectsRestoredGeometry() async {
        let first = Fixture(); await first.record(); let id = await first.save(); let points = first.model.waypoints
        await first.model.stopTracking()
        let f = Fixture(root: first.root); await f.start(); await f.model.loadRoute(id)
        f.source.emit(points[0].id, pose(0)); f.source.emit(points[1].id, pose(30))
        XCTAssertFalse(f.model.canStartNavigation)
        XCTAssertTrue(f.model.localizationStatus?.contains("偏差过大") == true)
        f.source.emit(points[1].id, pose(3.25))
        XCTAssertTrue(f.model.canStartNavigation)
        await f.model.stopTracking()
    }
    func testReloadAfterCoordinateLossUsesNewSessionAndGuidesToStartWithoutFloor() async throws {
        let f = Fixture()
        await f.record()
        let id = await f.save()
        let points = f.model.waypoints
        f.model.markAnomaly()
        f.source.emit(points[0].id, pose(100))
        f.source.emit(points[1].id, pose(103))
        f.source.restoreOnStart = true
        f.source.device = pose(1.6)
        await f.model.loadRoute(id)
        f.model.samplePosition()
        XCTAssertEqual(f.source.starts, 2)
        XCTAssertEqual(f.model.candidatePosition(0), [0, 1.6, 0])
        XCTAssertTrue(f.source.removed.isEmpty)
        XCTAssertFalse(f.model.canStartNavigation)
        let direction = try XCTUnwrap(f.model.directionTarget)
        XCTAssertEqual(direction.key.kind, .start)
        XCTAssertEqual(direction.distance, 1.6, accuracy: 0.001)
        XCTAssertEqual(f.model.floorPlaneCount, 0)
        f.move(0.7)
        XCTAssertNil(f.model.directionTarget)
        XCTAssertTrue(f.model.canStartNavigation)
        await f.model.stopTracking()
    }
    func testNoMatchingAnchorsReconnectsOnlyOnceAfterThreeSeconds() async throws {
        let f = Fixture()
        await f.record()
        let id = await f.save()
        await f.model.stopTracking()
        await f.start()
        await f.model.loadRoute(id)
        XCTAssertTrue(f.model.statusText.contains("P1、P2"))
        XCTAssertTrue(f.model.statusText.contains("0/3"))
        f.clock.time += 2.9
        f.model.samplePosition()
        XCTAssertEqual(f.source.starts, 2)
        f.clock.time += 0.2
        f.model.samplePosition()
        for _ in 0..<100 {
            if f.source.starts >= 3 && !f.model.isBusy { break }
            try await Task.sleep(for: .milliseconds(5))
        }
        XCTAssertEqual(f.source.starts, 3)
        f.clock.time += 5
        f.model.samplePosition()
        await f.model.flushLogs()
        XCTAssertEqual(f.source.starts, 3)
        XCTAssertFalse(f.model.canStartNavigation)
        await f.model.stopTracking()
    }
    func testOldTaskCallbackCannotPolluteNewSession() async {
        let f = Fixture(); await f.record(); _ = await f.save()
        let callback = f.source.onInput
        let point = f.model.waypoints[0].id
        await f.model.stopTracking(); await f.start()
        callback?(.waypoint(.init(id: point, event: .updated, pose: pose(999), isTracked: true)))
        XCTAssertNil(f.model.candidatePosition(0))
        await f.model.stopTracking()
    }
    func testRepeatAndCrossSessionTrialNumbers() async throws {
        let f = Fixture(); await f.record(); let id = await f.save()
        for number in 1...5 {
            f.move(0); await f.model.startNavigation()
            XCTAssertEqual(f.model.trialNumber, number)
            f.move(3); f.move(6)
            XCTAssertEqual(f.model.phase, .arrived)
            f.model.repeatNavigation()
        }
        let anchors = f.source.anchors
        await f.model.stopTracking()
        let next = Fixture(root: f.root); next.source.anchors = anchors; next.source.restoreOnStart = true
        await next.model.loadRoute(id); await next.start(); await next.model.startNavigation()
        XCTAssertEqual(next.model.trialNumber, 6)
        await next.model.stopTracking(); await next.model.refreshHistory()
        XCTAssertEqual(next.model.history.count, 6)
        XCTAssertEqual(next.model.history.filter { $0.result == "completed" }.count, 5)
    }
    func testDuplicateStopHasOneAbortedSummary() async {
        let f = Fixture(); await f.record(); await f.model.startNavigation()
        await f.model.stopTracking(); await f.model.stopTracking(); await f.model.refreshHistory()
        XCTAssertEqual(f.model.history.count, 1)
        XCTAssertEqual(f.model.history.first?.result, "aborted")
        XCTAssertEqual(f.source.stops, 1)
    }
    func testDeletionRetrySurvivesRestartAndProtectsOtherRoute() async throws {
        let f = Fixture(); await f.record(); let id = await f.save()
        let failure = f.model.waypoints[0].id
        f.source.removalFailures = [failure]
        await f.model.deleteSavedRoute(id)
        let pending = try await f.store.cleanupIDs()
        XCTAssertEqual(pending, [failure])
        let list = try await f.store.list(); XCTAssertTrue(list.isEmpty)
        await f.model.stopTracking()
        let next = Fixture(root: f.root); await next.start()
        XCTAssertTrue(next.source.removed.contains(failure))
        let remaining = try await next.store.cleanupIDs(); XCTAssertTrue(remaining.isEmpty)
        do { _ = try await next.store.load(id); XCTFail("Deleted route must stay tombstoned") } catch {}
        await next.model.stopTracking()
    }
    func testModeSwitchRequiresDraftDecisionAndDoesNotOverwriteSavedRoute() async throws {
        let f = Fixture(); XCTAssertNil(f.model.entryMode)
        await f.model.chooseMode(.saved); XCTAssertTrue(f.model.savedRoutes.isEmpty)
        await f.record(); let first = await f.save()
        await f.model.chooseMode(.custom); await f.model.beginMarking(); await f.model.recordStart()
        await f.model.chooseMode(.saved) // cancellation / no consent to discard
        XCTAssertEqual(f.model.entryMode, .custom)
        XCTAssertEqual(f.model.waypoints.count, 1)
        await f.model.chooseMode(.saved, discardDraft: true)
        XCTAssertEqual(f.model.entryMode, .saved)
        XCTAssertTrue(f.model.waypoints.isEmpty)
        let existing = try await f.store.load(first); XCTAssertEqual(existing.id, first)
        await f.model.stopTracking()
    }
    func testTemporaryRouteIsNotInSavedLibrary() async throws {
        let f = Fixture(); await f.record(); XCTAssertTrue(f.model.canStartNavigation)
        await f.model.startNavigation(); await f.model.clearRoute()
        let list = try await f.store.list(); XCTAssertTrue(list.isEmpty)
        XCTAssertEqual(f.source.removed.count, 3)
        await f.model.stopTracking()
    }
    func testSaveFileContainsNoWorldPoseAndLogsContainNoRouteCopy() async throws {
        let f = Fixture(); await f.record(); let id = await f.save(); await f.model.startNavigation()
        await f.model.stopTracking(); await f.model.refreshHistory(); await f.model.exportLogs(routeID: id)
        let routeURL = f.root.appendingPathComponent("SavedRoutes/\(id)/route.json")
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: routeURL)) as? [String: Any])
        XCTAssertNil(json["pose"]); XCTAssertNil(json["recordedPose"])
        let points = try XCTUnwrap(json["waypoints"] as? [[String: Any]])
        XCTAssertEqual(Set(points[0].keys), ["id", "kind"])
        let diagnostics = f.root.appendingPathComponent("NavigationTests/\(id)")
        let files = try FileManager.default.contentsOfDirectory(at: diagnostics, includingPropertiesForKeys: nil)
        XCTAssertFalse(files.contains { $0.lastPathComponent == "route.json" })
        let exported = try XCTUnwrap(f.model.exportURL)
        let export = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: exported)) as? [String: Any])
        XCTAssertNotNil(export["summaries"]); XCTAssertNotNil(export["events"])
    }
    func testCorruptAndUnwritableStoreReportErrors() async throws {
        let f = Fixture(); await f.record(); let id = await f.save()
        try Data("broken".utf8).write(to: f.root.appendingPathComponent("SavedRoutes/\(id)/route.json"))
        await f.model.refreshLibrary(); XCTAssertNotNil(f.model.libraryError)
        await f.model.clearRoute(); await f.model.loadRoute(id)
        XCTAssertEqual(f.model.loadState, .failed)
        await f.model.stopTracking()
        let root = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        try Data().write(to: root)
        let store = RouteStore(root: root)
        do { try await store.registerDraftAnchor(routeID: UUID(), anchorID: UUID()); XCTFail("File cannot be directory") } catch {}
    }
    func testInterruptedHistoryAndLogWriteFailure() async throws {
        let f = Fixture(); await f.record(); await f.model.startNavigation(); await f.model.flushLogs()
        let history = try await f.recorder.history(currentAppRun: UUID())
        XCTAssertEqual(history.first?.result, "interrupted")
        let bad = f.root.appendingPathComponent("bad-log-root"); try Data().write(to: bad)
        let recorder = NavigationTestRecorder(root: bad)
        let model = RouteModel(tracking: FakeTracking(), store: f.store, recorder: recorder, automaticSampling: false)
        await model.startTracking(); model.samplePosition(); await model.flushLogs()
        XCTAssertNotNil(model.logError)
        XCTAssertTrue(model.isTrackingDevice)
        await model.stopTracking(); await f.model.stopTracking()
    }
    func testFallbackCalibrationAndSourceRemoval() async {
        let f = Fixture(); await f.record(); await f.calibrate()
        XCTAssertTrue(f.model.fallbackReference?.enabled == true, f.model.message ?? "")
        let source = f.model.fallbackReference!.source.id
        f.model.apply(.floor(source, nil))
        XCTAssertFalse(f.model.fallbackReference!.enabled)
        XCTAssertNotNil(f.model.fallbackReference!.invalidReason)
        await f.model.stopTracking()
    }
    func testCalibrationRequiresFloorAndExplicitConfirmation() async {
        let f = Fixture(); await f.record()
        await f.model.calibrateFallback(scopes: [(1,0,3)], confirmedFlat: true)
        XCTAssertNil(f.model.fallbackReference)
        let value = floor(); f.model.apply(.floor(value.id, value))
        await f.model.calibrateFallback(scopes: [(1,0,3)], confirmedFlat: false)
        XCTAssertNil(f.model.fallbackReference)
        await f.model.stopTracking()
    }
    func testFallbackHeightConflictLeavesDetectedArrowsVisible() async {
        let f = Fixture(); await f.record(); await f.calibrate()
        let source = f.model.fallbackReference!.source.id
        f.model.apply(.floor(source, floor(height: 0.2, id: source)))
        XCTAssertNotNil(f.model.fallbackReference!.invalidReason)
        XCTAssertEqual(f.model.navigationBlockReason, .none)
        XCTAssertGreaterThan(f.model.layout.statistics.visible, 0)
        XCTAssertEqual(f.model.layout.statistics.fallback, 0)
        await f.model.stopTracking()
    }
    func testFallbackGeometryAndCoordinateInvalidation() async {
        let f = Fixture(); await f.record(); await f.calibrate()
        let id = f.model.waypoints[1].id
        f.source.emit(id, pose(3.2))
        XCTAssertNotNil(f.model.fallbackReference?.invalidReason)
        f.model.markAnomaly()
        XCTAssertNil(f.model.fallbackReference)
        XCTAssertEqual(f.model.floorPlaneCount, 0)
        await f.model.stopTracking()
    }
    func testNextSegmentUnavailableDoesNotHideCurrentOrSkipTarget() async {
        let f = Fixture(); await f.record(); let value = floor(); f.model.apply(.floor(value.id, value)); await f.model.startNavigation()
        f.source.emit(f.model.waypoints[2].id, nil, event: .removed)
        XCTAssertGreaterThan(f.model.layout.statistics.visible, 0)
        XCTAssertTrue(f.model.layout.previewUnavailable)
        f.move(3)
        XCTAssertEqual(f.model.targetIndex, 1)
        XCTAssertEqual(f.model.navigationBlockReason, .localSegmentUnavailable)
        f.source.emit(f.model.waypoints[2].id, pose(6)); f.model.samplePosition()
        XCTAssertEqual(f.model.targetIndex, 2)
        await f.model.stopTracking()
    }

    private func scope(_ index: Int = 1, a: SIMD3<Float> = [0,1.6,0], b: SIMD3<Float> = [8,1.6,0]) -> SegmentScope {
        SegmentScope(index: index, startID: UUID(), endID: UUID(), a: a, b: b, from: 0, to: horizontalDistance(a,b))
    }
    func testPartialFloorShowsTenOfTwelveCandidates() async {
        let s = scope()
        let layout = RouteLayout.make(current: s, next: nil, device: s.a, floors: [floor(3.25, width: 6.5)], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(layout.statistics.candidate, 12)
        XCTAssertEqual(layout.statistics.visible, 10)
        XCTAssertEqual(layout.statistics.missing, 2)
        XCTAssertEqual(layout.statistics.coverage, "partial")
    }
    func testBridgesTwoNearLevelSamplesEvenWhenFirstNeighborIsBehindDisplayWindow() throws {
        let segment = scope()
        let layout = RouteLayout.make(current: segment, next: nil, device: [1.5, 1.6, 0],
            floors: [floor(0.5, width: 1.5), floor(5.5, width: 5.4, height: 0.06)],
            fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        let bridged = layout.placements.filter { $0.ground.source == .bridged }
        XCTAssertEqual(layout.statistics.bridged, 2)
        XCTAssertEqual(layout.statistics.coverage, "complete")
        XCTAssertEqual(try XCTUnwrap(bridged.first).position.y, 0.03, accuracy: 0.001)
        XCTAssertEqual(try XCTUnwrap(bridged.last).position.y, 0.05, accuracy: 0.001)
    }
    func testEdgeToleranceIsUsedOnlyWhenStrictFloorIsMissing() throws {
        let segment = scope(b: [1, 1.6, 0])
        let nearEdge = floor(0, width: 0.5)
        let strict = floor(0.5, width: 1, height: 0.03)
        let one = RouteLayout.make(current: segment, next: nil, device: segment.a, floors: [nearEdge],
            fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(one.statistics.edge, 1)
        XCTAssertEqual(one.statistics.placed, 1)
        let both = RouteLayout.make(current: segment, next: nil, device: segment.a, floors: [nearEdge, strict],
            fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(both.statistics.edge, 0)
        XCTAssertEqual(try XCTUnwrap(both.placements.first).ground.planeID, strict.id)
    }
    func testFlatRouteRejectsHigherOverlappingPlaneButStepKeepsItsHeight() throws {
        let flat = scope()
        let low = floor(3.25, width: 8.6)
        let upper = floor(7.5, width: 3, height: 0.30)
        let layout = RouteLayout.make(current: flat, next: nil, device: flat.a, floors: [low, upper],
            fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        let last = try XCTUnwrap(layout.placements.last)
        XCTAssertEqual(last.ground.planeID, low.id)
        XCTAssertEqual(last.position.y, 0.01, accuracy: 0.001)
        let ground = try XCTUnwrap(layout.groundBySegment[flat.index])
        let terminal = try XCTUnwrap(ground.match(at: flat.b, strict: ground.strictFloor(at: flat.b)))
        XCTAssertEqual(terminal.source, .extended)
        XCTAssertEqual(terminal.height, 0, accuracy: 0.001)
        XCTAssertNil(ground.match(at: [10, 1.6, 0], strict: nil))

        let step = scope(b: [8, 1.9, 0])
        let split = RouteLayout.make(current: step, next: nil, device: step.a,
            floors: [floor(0.5, width: 1.5), floor(5.5, width: 5.4, height: 0.30)],
            fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(split.statistics.bridged, 0)
        XCTAssertEqual(split.statistics.extended, 0)
        XCTAssertEqual(split.statistics.coverage, "partial")
        let stepGround = try XCTUnwrap(split.groundBySegment[step.index])
        let high = try XCTUnwrap(stepGround.match(at: step.b, strict: stepGround.strictFloor(at: step.b)))
        XCTAssertEqual(high.source, .detected)
        XCTAssertEqual(high.height, 0.30, accuracy: 0.001)
    }
    func testFallbackOnlyCoversSelectedSegmentRange() async {
        let s = scope()
        let allowed = SegmentScope(index: 1, startID: s.startID, endID: s.endID, a: s.a, b: s.b, from: 0, to: 4)
        let fallback = FallbackFloorReference(id: UUID(), source: floor(), routeID: UUID(), generation: 1, epoch: 1, calibratedAt: Date(), scopes: [allowed], halfWidth: 0.75)
        let layout = RouteLayout.make(current: s, next: nil, device: s.a, floors: [], fallback: fallback, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(layout.statistics.fallback, 6)
        XCTAssertEqual(layout.statistics.coverage, "partial")
        XCTAssertFalse(fallback.covers([2,1.6,1], segment: 1))
        XCTAssertFalse(fallback.covers([2,1.6,0], segment: 2))
    }
    func testCornerPreviewAndFixedSampling() async {
        let current = scope(b: [10,1.6,0]), next = scope(2, a: [10,1.6,0], b: [10,1.6,20])
        let one = RouteLayout.make(current: current, next: next, device: [9.8,1.6,0], floors: [floor()], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertFalse(one.placements.isEmpty)
        XCTAssertTrue(one.placements.allSatisfy { $0.segment == 2 && !$0.isActive })
        XCTAssertTrue(one.placements.allSatisfy { $0.position.z <= 9.8 })
        let two = RouteLayout.make(current: current, next: next, device: [9.9,1.6,0], floors: [floor()], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        let lookup = Dictionary(uniqueKeysWithValues: one.placements.map { ($0.id, $0.position) })
        for item in two.placements { if let previous = lookup[item.id] { XCTAssertEqual(item.position, previous) } }
    }
    func testLongSegmentWindowFollowsMovementWithoutAnchorChanges() async {
        let current = scope(b: [100,1.6,0])
        let ground = floor(50, width: 110)
        let first = RouteLayout.make(current: current, next: nil, device: [0,1.6,0], floors: [ground], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        let last = RouteLayout.make(current: current, next: nil, device: [60,1.6,0], floors: [ground], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertLessThanOrEqual(first.statistics.candidate, 16)
        XCTAssertTrue(last.placements.allSatisfy { $0.position.x >= 60 && $0.position.x <= 70 })
        XCTAssertTrue(Set(first.placements.map(\.id)).isDisjoint(with: last.placements.map(\.id)))
    }
    func testNoCandidatesDistinctFromMissingFloorAndNotEvaluated() async {
        let s = scope(b: [1,1.6,0])
        let empty = RouteLayout.make(current: s, next: nil, device: s.b, floors: [], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(empty.statistics.coverage, "noCandidates")
        XCTAssertEqual(NavigationLayout().statistics.coverage, "notEvaluated")
        let missing = RouteLayout.make(current: s, next: nil, device: s.a, floors: [], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertEqual(missing.statistics.coverage, "unavailable")
    }
    func testRendererEnabledCountMatchesLayoutAndClearsOnLoss() async {
        let f = Fixture(); await f.record(); let value = floor(); f.model.apply(.floor(value.id, value))
        let renderer = RouteRenderer(); renderer.sync(with: f.model)
        XCTAssertEqual(renderer.enabledArrowCount, f.model.layout.statistics.visible)
        XCTAssertGreaterThan(renderer.enabledArrowCount, 0)
        f.source.device = nil; f.model.samplePosition(); renderer.sync(with: f.model)
        XCTAssertEqual(renderer.enabledArrowCount, 0)
        await f.model.stopTracking()
    }

    func testMeshPlacesOneCenteredArrowOnEachUnevenTreadInBothDirections() throws {
        var index = WalkableMeshIndex()
        var x: Float = 0
        var centers: [Float] = []
        var triangles: [WalkableTriangle] = []
        for step in 0..<10 {
            let depth: Float = step.isMultiple(of: 2) ? 0.26 : 0.32
            let height = Float(step + 1) * 0.16
            centers.append(x + depth / 2)
            triangles += meshStrip(from: x, to: x + depth, low: height, high: height)
            x += depth
        }
        triangles += meshStrip(from: 0, to: x, low: -0.60, high: -0.60)
        let id = UUID()
        index.update(id, with: MeshPatchChunk(id: id, center: [x / 2, 0, 0], triangles: triangles))
        let a = SIMD3<Float>(0, 1.60, 0), b = SIMD3<Float>(x, 3.20, 0)
        for (segment, expected) in [(scope(a: a, b: b), centers), (scope(a: b, b: a), centers.reversed().map { $0 })] {
            let layout = RouteLayout.make(current: segment, next: nil, device: segment.a, floors: [], fallback: nil,
                clearance: 0.01, navigating: true, configuration: .device, mesh: index)
            XCTAssertEqual(layout.placements.count, 10)
            XCTAssertEqual(layout.statistics.coverage, "complete")
            for (arrow, center) in zip(layout.placements, expected) {
                XCTAssertEqual(arrow.position.x, center, accuracy: 0.05)
                XCTAssertEqual(arrow.scale, 0.72, accuracy: 0.001)
                XCTAssertEqual(arrow.ground.source, .mesh)
                XCTAssertGreaterThan(arrow.position.y, 0)
            }
        }
        index.update(id, with: nil)
        XCTAssertEqual(index.triangleCount, 0)
        XCTAssertNil(index.surface(at: [1, 2.1, 0], eyeHeight: 1.6))
    }

    func testStairEyeHeightComesFromLandingsAndFlatLayoutRejectsStairExtent() throws {
        let segment = scope(b: [3, 3.2, 0])
        let low = floor(0, width: 0.6)
        let high = floor(3, width: 0.6, height: 1.60)
        let mid = floor(1.5, width: 0.8, height: 1.45)
        let ground = SegmentGround(scope: segment, device: [1.5, 2.35, 0], floors: [low, high, mid],
                                   fallback: nil, configuration: .device)
        XCTAssertEqual(try XCTUnwrap(ground.expectedEyeHeight), 1.60, accuracy: 0.001)
        var stairExtent = floor(2, width: 10, height: 0.35)
        stairExtent.isStairs = true
        let flat = scope(b: [4, 1.6, 0])
        let layout = RouteLayout.make(current: flat, next: nil, device: flat.a, floors: [stairExtent], fallback: nil,
                                      clearance: 0.01, navigating: true, configuration: .device)
        XCTAssertTrue(layout.placements.isEmpty)
    }

    func testMissingStairPreviewDoesNotMarkCurrentPlatformIncomplete() {
        let platform = scope(b: [1.2, 1.6, 0])
        let stairs = scope(2, a: platform.b, b: [4.2, 3.2, 0])
        let layout = RouteLayout.make(current: platform, next: stairs, device: platform.a,
            floors: [floor(0.6, width: 1.2)], fallback: nil, clearance: 0.01, navigating: true, configuration: .device)
        XCTAssertEqual(layout.currentCoverage, "complete")
        XCTAssertEqual(layout.statistics.coverage, "partial")
        XCTAssertEqual(layout.placements.map(\.segment), [1, 1])
    }

    func testRampInterpolatesLargeTrianglesAndHasNoRollOnStraightRamp() throws {
        let segment = scope(b: [4, 2.0, 0])
        XCTAssertEqual(segment.kind, .ramp)
        var index = WalkableMeshIndex()
        let id = UUID()
        index.update(id, with: .init(id: id, center: [2, 0, 0], triangles: meshStrip(from: 0, to: 4, low: 0, high: 0.40)))
        let layout = RouteLayout.make(current: segment, next: nil, device: segment.a, floors: [], fallback: nil,
                                      clearance: 0.01, navigating: true, configuration: .device, mesh: index)
        XCTAssertGreaterThan(layout.placements.count, 4)
        for arrow in layout.placements {
            let normal = try XCTUnwrap(arrow.surfaceNormal)
            XCTAssertEqual(arrow.position.y, 0.10 * arrow.position.x + 0.01, accuracy: 0.001)
            XCTAssertGreaterThan(arrow.direction.y, 0)
            XCTAssertEqual(arrow.direction.z, 0, accuracy: 0.001)
            XCTAssertEqual(simd_dot(arrow.direction, normal), 0, accuracy: 0.001)
        }
    }

    func testDeviceStairRouteSupportsTightLandingAndRejectsArrivalFromBelow() async throws {
        let f = Fixture(configuration: .device)
        await f.start()
        await f.model.chooseMode(.custom)
        await f.model.beginMarking()
        await f.model.recordStart()
        f.move(3); await f.model.addTurn()
        f.move(6, y: 3.2); await f.model.addTurn()
        f.move(6, 0.70, y: 3.2); await f.model.addTurn()
        f.move(3, 0.70, y: 4.8); await f.model.addTurn()
        f.move(0, 0.70, y: 4.8); await f.model.recordEnd()
        XCTAssertEqual(f.model.waypoints.count, 6)
        XCTAssertFalse(f.model.canStartNavigation)
        let id = await f.save()
        let saved = try await f.store.load(id)
        XCTAssertEqual(saved.segmentKinds, [.flat, .stairsUp, .flat, .stairsUp, .flat])
        XCTAssertGreaterThan(try XCTUnwrap(saved.segmentThreeDLengths?[1]), 3)

        f.move(0)
        await f.model.startNavigation()
        f.move(3)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .stairPlatform)
        let meshID = UUID()
        let treads = (0..<10).flatMap { index in
            let start = 3 + Float(index) * 0.30, height = Float(index + 1) * 0.16
            return meshStrip(from: start, to: start + 0.30, low: height, high: height)
        }
        f.model.apply(.mesh(meshID, .init(id: meshID, center: [4.5, 0, 0], triangles: treads)))
        XCTAssertNil(f.model.directionTarget)
        XCTAssertGreaterThan(f.model.layout.placements.filter { $0.ground.source == .mesh }.count, 0)
        f.model.apply(.meshProvider(running: false, description: "test"))
        XCTAssertEqual(f.model.directionTarget?.key.kind, .stairPlatform)
        f.move(4.5, y: 2.4)
        XCTAssertEqual(f.model.verticalGuidance?.hint, "到平台后折返继续上楼。")
        f.move(6, y: 3.2)
        f.move(6, 0.70, y: 3.2)
        f.move(3, 0.70, y: 4.8)
        XCTAssertEqual(f.model.targetIndex, 5)
        f.move(0, 0.70)
        f.clock.time += 0.6
        f.model.samplePosition()
        XCTAssertEqual(f.model.phase, .navigating)
        XCTAssertTrue(f.model.isVerticalOffRoute)
        XCTAssertTrue(f.model.layout.placements.isEmpty)
        f.move(0, 0.70, y: 4.8)
        XCTAssertEqual(f.model.phase, .arrived)
    }

    func testLegacyRouteWithoutStairMetadataCanStillLoad() throws {
        let old = SavedRoute(id: UUID(), name: "旧路线", startDescription: "", createdAt: Date(),
            waypoints: [.init(id: UUID(), kind: .start), .init(id: UUID(), kind: .turn), .init(id: UUID(), kind: .end)],
            segmentLengths: [2, 3])
        let data = try JSONEncoder().encode(old)
        let route = try JSONDecoder().decode(SavedRoute.self, from: data)
        try route.validate()
        XCTAssertNil(route.segmentKinds)
        XCTAssertNil(route.segmentThreeDLengths)
    }

    func testSlopedTSDFStairMeshFallsBackToSlopeArrowsAndClearsPlatformTarget() async throws {
        // Steep ~38 deg smoothed TSDF stair flight (normal.y ~= 0.79, previously dropped at < 0.85 and < 0.97).
        let f = Fixture(configuration: .device)
        await f.start()
        await f.model.chooseMode(.custom)
        await f.model.beginMarking()
        await f.model.recordStart()
        f.move(2.0); await f.model.addTurn()
        f.move(4.05, y: 3.20); await f.model.recordEnd() // 2.05m horizontal, 1.60m rise (~38 deg slope)
        f.move(0)
        await f.model.startNavigation()
        f.move(2.0)
        XCTAssertEqual(f.model.targetIndex, 2)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .stairPlatform)

        let slopedTriangles = meshStrip(from: 2.0, to: 4.05, low: 0.0, high: 1.60)
        XCTAssertEqual(slopedTriangles.count, 2)
        f.model.apply(.mesh(UUID(), MeshPatchChunk(id: UUID(), triangles: slopedTriangles)))

        XCTAssertEqual(f.model.layout.stairDiagnostics.stepArrows, 0)
        XCTAssertGreaterThanOrEqual(f.model.layout.stairDiagnostics.slopeArrows, 3)
        XCTAssertNil(f.model.directionTarget)
        for arrow in f.model.layout.placements {
            let normal = try XCTUnwrap(arrow.surfaceNormal)
            XCTAssertEqual(arrow.scale, 0.85, accuracy: 0.001)
            XCTAssertEqual(arrow.ground.source, .mesh)
            XCTAssertGreaterThan(arrow.direction.y, 0.5)
            XCTAssertEqual(simd_dot(arrow.direction, normal), 0, accuracy: 0.001)
        }

        // Verify beveled center triangle does not short-circuit flat left/right tread sides.
        var mixedIndex = WalkableMeshIndex()
        let bevelCenter = [
            WalkableTriangle([0, 0.10, -0.04], [0, 0.10, 0.04], [0.28, 0.28, 0.04]),
            WalkableTriangle([0, 0.10, -0.04], [0.28, 0.28, 0.04], [0.28, 0.28, -0.04])
        ].compactMap { $0 }
        let leftFlat = [
            WalkableTriangle([0, 0.16, -0.30], [0, 0.16, -0.05], [0.28, 0.16, -0.05]),
            WalkableTriangle([0, 0.16, -0.30], [0.28, 0.16, -0.05], [0.28, 0.16, -0.30])
        ].compactMap { $0 }
        let rightFlat = [
            WalkableTriangle([0, 0.16, 0.05], [0, 0.16, 0.30], [0.28, 0.16, 0.30]),
            WalkableTriangle([0, 0.16, 0.05], [0.28, 0.16, 0.30], [0.28, 0.16, 0.05])
        ].compactMap { $0 }
        mixedIndex.update(UUID(), with: MeshPatchChunk(id: UUID(), triangles: bevelCenter + leftFlat + rightFlat))
        let singleStepScope = scope(a: [0, 1.60, 0], b: [1.0, 2.20, 0])
        let mixedLayout = RouteLayout.make(current: singleStepScope, next: nil, device: singleStepScope.a,
            floors: [], fallback: nil, clearance: 0.01, navigating: true, configuration: .device, mesh: mixedIndex)
        XCTAssertEqual(mixedLayout.stairDiagnostics.stepArrows, 1)
        await f.model.stopTracking()
    }

    func testMixedCorridorAndStairSegmentPlacesApproachAndLowerStepArrows() throws {
        // Mirrors real "Louth" Flight 1: 4.63m horizontal with ~2.30m flat corridor before 7 distinct treads
        // (0.16..1.12m) rising to top landing at 1.28m (step 1 linear expected ~= 0.67m, error 0.51m > 0.45m).
        let segment = scope(a: [0, 1.60, 0], b: [4.63, 2.88, 0])
        XCTAssertEqual(segment.kind, .stairsUp)
        let corridorFloor = floor(0.90, width: 2.80, height: 0.0)   // covers x in [-0.50, 2.30]
        let landingFloor = floor(4.73, width: 0.94, height: 1.28)   // covers x in [4.26, 5.20]
        var index = WalkableMeshIndex()
        var stairTriangles: [WalkableTriangle] = []
        for step in 0..<7 {
            let start: Float = 2.30 + Float(step) * 0.28
            let height = Float(step + 1) * 0.16
            stairTriangles += meshStrip(from: start, to: start + 0.28, low: height, high: height)
        }
        index.update(UUID(), with: MeshPatchChunk(id: UUID(), triangles: stairTriangles))

        let layout = RouteLayout.make(current: segment, next: nil, device: [1.20, 1.60, 0],
            floors: [corridorFloor, landingFloor], fallback: nil, clearance: 0.01, navigating: true,
            configuration: .device, mesh: index)
        let approachArrows = layout.placements.filter { $0.position.x < 2.25 }
        let meshStepArrows = layout.placements.filter { $0.ground.source == .mesh && $0.scale < 1 }
        XCTAssertGreaterThanOrEqual(approachArrows.count, 2)
        XCTAssertTrue(approachArrows.allSatisfy { $0.ground.source == .detected && $0.scale == 1 })
        XCTAssertEqual(meshStepArrows.count, 7)
        XCTAssertEqual(layout.stairDiagnostics.stepArrows, 7)
        XCTAssertEqual(try XCTUnwrap(meshStepArrows.first).position.x, 2.44, accuracy: 0.06)
        XCTAssertEqual(try XCTUnwrap(meshStepArrows.first).position.y, 0.17, accuracy: 0.02)
    }

    func testStairPlanesSupplementMissingMeshWhileRejectingWholeFlightExtent() async throws {
        let f = Fixture(configuration: .device)
        await f.start()
        await f.model.chooseMode(.custom)
        await f.model.beginMarking()
        await f.model.recordStart()
        f.move(2.0); await f.model.addTurn()
        f.move(4.8, y: 3.20); await f.model.recordEnd()
        f.move(0)
        await f.model.startNavigation()
        f.move(2.0)
        XCTAssertEqual(f.model.targetIndex, 2)

        // First feed a giant whole-flight .stairs bounding rectangle -> must be rejected.
        var giantStairBox = FloorSurface(id: UUID(), transform: pose(3.4, y: 0.80), width: 2.8, depth: 1.2, isStairs: true)
        f.model.apply(.floor(.init(id: giantStairBox.id, event: .added, timestamp: 1, alignment: "horizontal",
                                   classification: "stairs", extent: giantStairBox), accepted: giantStairBox))
        XCTAssertTrue(f.model.layout.placements.isEmpty)
        XCTAssertEqual(f.model.directionTarget?.key.kind, .stairPlatform)
        f.model.apply(.floor(.init(id: giantStairBox.id, event: .removed, timestamp: 2, alignment: "horizontal",
                                   classification: "stairs", extent: nil), accepted: nil))

        // Now feed 5 narrow single-tread .stairs planes along the flight -> must place 5 step arrows.
        for step in 0..<5 {
            let x: Float = 2.14 + Float(step) * 0.28
            let y: Float = Float(step + 1) * 0.16
            giantStairBox = FloorSurface(id: UUID(), transform: pose(x, y: y), width: 0.28, depth: 1.2, isStairs: true)
            f.model.apply(.floor(.init(id: giantStairBox.id, event: .added, timestamp: 3, alignment: "horizontal",
                                       classification: "stairs", extent: giantStairBox), accepted: giantStairBox))
        }
        XCTAssertEqual(f.model.stairPlaneCount, 5)
        XCTAssertEqual(f.model.layout.stairDiagnostics.stepArrows, 5)
        XCTAssertEqual(f.model.layout.stairDiagnostics.stairPlaneArrows, 5)
        XCTAssertTrue(f.model.layout.placements.allSatisfy { $0.ground.source == .stairPlane && $0.scale < 1 })
        XCTAssertNil(f.model.directionTarget)
        await f.model.stopTracking()
    }

    func testMeshPrunePreservesRouteStairsAfterReturningToStartAndSyncsSnapshots() async throws {
        let f = Fixture(configuration: .device)
        await f.start()
        await f.model.chooseMode(.custom)
        await f.model.beginMarking()
        await f.model.recordStart()
        f.move(10.0); await f.model.addTurn()
        f.move(12.8, y: 3.20); await f.model.recordEnd()

        // MeshAnchor reports origin=(0,0,0) while actual stair triangles live at x=10...12.8.
        let stairMeshID = UUID()
        let treads = (0..<8).flatMap { step -> [WalkableTriangle] in
            let start: Float = 10.0 + Float(step) * 0.28
            let height = Float(step + 1) * 0.16
            return meshStrip(from: start, to: start + 0.28, low: height, high: height)
        }
        let stairChunk = MeshPatchChunk(id: stairMeshID, center: .zero, triangles: treads)
        XCTAssertGreaterThan(stairChunk.center.x, 10.5)
        f.model.apply(.mesh(stairMeshID, stairChunk))

        // Add an unrelated far mesh patch at x=45 that should still be pruned.
        let farMeshID = UUID()
        f.model.apply(.mesh(farMeshID, MeshPatchChunk(id: farMeshID, triangles: meshStrip(from: 44, to: 46, low: 0, high: 0))))
        XCTAssertEqual(f.model.meshPatchCount, 2)

        // Return all the way back to P1 (x=0): >10m from stairs, yet route stair mesh must stay intact.
        f.move(0)
        XCTAssertEqual(f.model.meshPatchCount, 1)
        XCTAssertEqual(f.model.meshTriangleCount, treads.count)

        // Trigger a stale panelActionFeedback, then start navigation and verify it clears and syncs snapshots.
        XCTAssertTrue(f.model.requestPanelAction(.saveRoute))
        f.model.cancelPanelAction(try XCTUnwrap(f.model.panelAction?.id))
        XCTAssertNotNil(f.model.panelActionFeedback)
        let syncsBefore = f.source.meshSnapshotSyncs
        await f.model.startNavigation()
        XCTAssertNil(f.model.panelActionFeedback)
        XCTAssertEqual(f.source.meshSnapshotSyncs, syncsBefore + 1)

        // Walking into the stair segment immediately renders tread arrows from preserved mesh and triggers sync.
        f.move(10.0)
        XCTAssertEqual(f.model.targetIndex, 2)
        XCTAssertEqual(f.source.meshSnapshotSyncs, syncsBefore + 2)
        XCTAssertGreaterThanOrEqual(f.model.layout.stairDiagnostics.stepArrows, 8)
        XCTAssertNil(f.model.directionTarget)
        await f.model.stopTracking()
    }

    // MARK: - 箭头外观类型与拐点转弯提示

    func testTurnStyleDetectsLeftRightAndIgnoresGentleBends() {
        let east = scope(1, a: [0, 1.6, 0], b: [4, 1.6, 0])
        let angle: Float = .pi / 6
        XCTAssertNil(ArrowStyle.turn(from: east, to: scope(2, a: [4, 1.6, 0], b: [8, 1.6, 1]), minimumAngle: angle))
        XCTAssertEqual(ArrowStyle.turn(from: east, to: scope(2, a: [4, 1.6, 0], b: [4, 1.6, -3]), minimumAngle: angle), .turnLeft)
        XCTAssertEqual(ArrowStyle.turn(from: east, to: scope(2, a: [4, 1.6, 0], b: [4, 1.6, 3]), minimumAngle: angle), .turnRight)
        XCTAssertEqual(ArrowStyle.turn(from: east, to: scope(2, a: [4, 1.6, 0], b: [0, 1.6, 0]), minimumAngle: angle), .turnLeft)
    }

    func testUpcomingCornerGetsTurnCueForCornerWaypoint() throws {
        let current = scope(1, a: [0, 1.6, 0], b: [8, 1.6, 0])
        let next = scope(2, a: [8, 1.6, 0], b: [8, 1.6, -5])
        let layout = RouteLayout.make(current: current, next: next, device: current.a, floors: [floor()],
                                      fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        let cue = try XCTUnwrap(layout.turnCues.first)
        XCTAssertEqual(layout.turnCues.count, 1)
        XCTAssertEqual(cue.style, .turnLeft)
        XCTAssertEqual(cue.waypointID, current.endID)
        XCTAssertEqual(cue.direction, [1, 0, 0])
        XCTAssertTrue(layout.placements.allSatisfy { $0.style == .straight })

        let gentle = RouteLayout.make(current: current, next: scope(2, a: [8, 1.6, 0], b: [12, 1.6, 1]), device: current.a,
                                      floors: [floor()], fallback: nil, clearance: 0.01, navigating: true, configuration: .init())
        XCTAssertTrue(gentle.turnCues.isEmpty)
        let rejoining = RouteLayout.make(current: current, next: next, device: [3, 1.6, 1.2], floors: [floor()], fallback: nil,
                                         clearance: 0.01, navigating: true, configuration: .init(), rejoinDistance: 3)
        XCTAssertTrue(rejoining.turnCues.isEmpty)
        let distant = RouteLayout.make(current: scope(1, a: [0, 1.6, 0], b: [20, 1.6, 0]), next: scope(2, a: [20, 1.6, 0], b: [20, 1.6, -5]),
                                       device: [0, 1.6, 0], floors: [floor()], fallback: nil, clearance: 0.01, navigating: true,
                                       configuration: .init())
        XCTAssertTrue(distant.turnCues.isEmpty, "拐点超出可视距离时不提示")
    }

    func testPassedCornerKeepsTurnCueUntilKeepDistance() {
        let previous = scope(1, a: [0, 1.6, 0], b: [8, 1.6, 0])
        let current = scope(2, a: [8, 1.6, 0], b: [8, 1.6, 6])
        let near = RouteLayout.make(current: current, next: nil, device: [8, 1.6, 0.5], floors: [floor()], fallback: nil,
                                    clearance: 0.01, navigating: true, configuration: .init(), previous: previous)
        XCTAssertEqual(near.turnCues.map(\.style), [.turnRight])
        XCTAssertEqual(near.turnCues.first?.waypointID, previous.endID)
        let far = RouteLayout.make(current: current, next: nil, device: [8, 1.6, 1.2], floors: [floor()], fallback: nil,
                                   clearance: 0.01, navigating: true, configuration: .init(), previous: previous)
        XCTAssertTrue(far.turnCues.isEmpty)
    }

    func testRendererHangsTurnCueOnCornerMarker() async throws {
        let f = Fixture()
        await f.start(); await f.model.chooseMode(.custom); await f.model.beginMarking(); await f.model.recordStart()
        f.move(3); await f.model.addTurn()
        f.move(3, -3); await f.model.recordEnd()
        f.move(0)
        let value = floor()
        f.model.apply(.floor(value.id, value))
        await f.model.startNavigation()
        f.move(1)
        let cue = try XCTUnwrap(f.model.layout.turnCues.first)
        XCTAssertEqual(cue.style, .turnLeft)
        XCTAssertEqual(cue.waypointID, f.model.waypoints[1].id)
        let renderer = RouteRenderer()
        renderer.sync(with: f.model)
        XCTAssertEqual(renderer.visibleTurnCueCount, 1)
        await f.model.stopTracking()
    }

    func testStairSegmentArrowsUseStairStyle() {
        let current = scope(1, a: [0, 1.6, 0], b: [8, 1.6, 0])
        let stairs = scope(2, a: [8, 1.6, 0], b: [10.8, 3.2, 0])
        let ground = GroundMatch(height: 0, source: .detected)
        var layout = NavigationLayout(placements: [
            ArrowPlacement(id: "a", segment: 1, position: [7.6, 0.01, 0], direction: [1, 0, 0], isActive: true, ground: ground),
            ArrowPlacement(id: "b", segment: 2, position: [9, 0.6, 0], direction: [1, 0, 0], isActive: false, ground: ground)])
        layout.applyArrowStyles(current: current, next: stairs)
        XCTAssertEqual(layout.placements.map(\.style), [.straight, .stairs])
    }

    func testCoreBreathingMatchesBlenderKeyframes() {
        // Blender 关键帧（24 fps，从第 1 帧开始）：1→0.85, 15→1.298, 30→0.897, 45→0.402，导出时基准强度 1.295。
        for (frame, strength) in [(1.0, 0.85), (15.0, 1.298), (30.0, 0.897), (45.0, 0.402)] {
            let time = (frame - 1) / 24
            XCTAssertEqual(Double(CoreBreathingSystem.intensity(at: time)) * 1.295, strength, accuracy: 0.03)
        }
    }

    func testMarkerChevronAssetIsUprightWithBakedAnimation() async throws {
        let url = try XCTUnwrap(Bundle.main.url(forResource: "MarkerChevron", withExtension: "usdz"))
        let loaded = try await Entity(contentsOf: url)
        let bounds = loaded.visualBounds(relativeTo: nil)
        XCTAssertEqual(bounds.min.y, 0, accuracy: 0.05, "标记底部应贴地（upAxis 已改成 Y）")
        XCTAssertEqual(bounds.extents.y, 1.18, accuracy: 0.1, "正立，高约 1.18 m")
        for name in ["MARKER_Chevron_1_Bob", "MARKER_Chevron_2_Bob", "MARKER_Chevron_3_Bob", "MARKER_RingPulse",
                     "MARKER_Ring_Contrast", "MARKER_Ring_Shell", "MARKER_Ring_Core", "MARKER_Chevron_Halo_Plane"] {
            XCTAssertNotNil(loaded.findEntity(named: name), name)
        }
        func animated(_ entity: Entity) -> Bool { !entity.availableAnimations.isEmpty || entity.children.contains(where: animated) }
        XCTAssertTrue(animated(loaded), "设计稿烘焙的浮动和脉冲动画应能播放")
    }

    func testTurnMorphBendsOnceAndStaysBent() {
        XCTAssertEqual(TurnMorphSystem.bend(at: 0), 0)
        XCTAssertEqual(TurnMorphSystem.bend(at: 0.4), 0, "出现后前 12 帧保持直")
        XCTAssertEqual(TurnMorphSystem.bend(at: 1.0), 0.5, accuracy: 0.05, "12→38 帧中点弯一半")
        XCTAssertEqual(TurnMorphSystem.bend(at: 1.6), 1)
        XCTAssertEqual(TurnMorphSystem.bend(at: 4), 1, "弯过去之后不再回直")
        XCTAssertEqual(TurnMorphSystem.bend(at: 60), 1)
    }

    func testMarkerPlanesAreUnlitAndDrawnBottomUp() async throws {
        let url = try XCTUnwrap(Bundle.main.url(forResource: "MarkerChevron", withExtension: "usdz"))
        let loaded = try await Entity(contentsOf: url)
        await WaypointMarkerSetup.prepare(loaded)
        func models(_ entity: Entity) -> [ModelEntity] {
            ((entity as? ModelEntity).map { [$0] } ?? []) + entity.children.flatMap(models)
        }
        var orders: [Int32] = []
        for name in WaypointMarkerSetup.planeLayers {
            let parts = models(try XCTUnwrap(loaded.findEntity(named: name), name))
            let materials = parts.flatMap { $0.model?.materials ?? [] }
            XCTAssertFalse(materials.isEmpty, name)
            XCTAssertTrue(materials.allSatisfy { $0 is UnlitMaterial }, "\(name) 应为不受光照的材质，避免透明处反光显出方板")
            XCTAssertTrue(materials.allSatisfy { ($0 as? UnlitMaterial)?.faceCulling == UnlitMaterial.FaceCulling.none },
                          "\(name) 正面朝下，必须两面都画，否则从上往下看不见")
            orders.append(try XCTUnwrap(parts.first?.components[ModelSortGroupComponent.self], name).order)
        }
        XCTAssertEqual(orders, orders.sorted(), "面片固定自下而上绘制")
        XCTAssertEqual(Set(orders).count, orders.count)
        // 青色外壳的颜色来自材质底色（贴图只管透明度），转成 Unlit 后不能变成白色。
        let shell = try XCTUnwrap(models(try XCTUnwrap(loaded.findEntity(named: "MARKER_Ring_Shell"))).first?.model?.materials.first as? UnlitMaterial)
        var red: CGFloat = 0, green: CGFloat = 0, blue: CGFloat = 0, alpha: CGFloat = 0
        shell.color.tint.getRed(&red, green: &green, blue: &blue, alpha: &alpha)
        XCTAssertLessThan(red, 0.3)
        XCTAssertGreaterThan(blue, 0.8)
    }

    func testTurnArrowAssetsHaveBendShapeOnEveryLayer() async throws {
        func models(_ entity: Entity) -> [ModelEntity] {
            ((entity as? ModelEntity).map { [$0] } ?? []) + entity.children.flatMap(models)
        }
        for name in ["ArrowTurnLeft", "ArrowTurnRight"] {
            let url = try XCTUnwrap(Bundle.main.url(forResource: name, withExtension: "usdz"))
            let loaded = try await Entity(contentsOf: url)
            let parts = models(loaded)
            XCTAssertEqual(parts.count, 4, "\(name)：主箭头 + 3 层柔光")
            for part in parts {
                let mesh = try XCTUnwrap(part.model?.mesh)
                let weights = part.components[BlendShapeWeightsComponent.self]
                    ?? BlendShapeWeightsComponent(weightsMapping: BlendShapeWeightsMapping(meshResource: mesh))
                XCTAssertTrue(weights.weightSet.contains { $0.weightNames.contains { $0.contains(TurnMorphSystem.shapeName) } },
                              "\(part.name) 应带 Bend 形态")
            }
            let bounds = loaded.visualBounds(relativeTo: nil)
            XCTAssertLessThan(bounds.extents.y, 0.05, "\(name) 应平躺")
            XCTAssertGreaterThan(bounds.extents.z, bounds.extents.x, "\(name) 静止时是直的，沿 -Z 伸长")
        }
    }
}
