#if targetEnvironment(simulator)
import ARKit
import Combine
import Foundation
import QuartzCore
import simd

@MainActor
final class SimulatorTrackingService: ObservableObject, TrackingSource {
    struct Status: Equatable {
        var ground: Float?
        var eyeHeight: Float?
        var visibleTreads = 0
        var isWalking = false
        var hasNativePose = false
        var usesManualView = false
        var isOccluded = false
        var hasInjectedLoss = false
        var hasAnchorDrift = false
    }

    enum Input: String {
        case forward = "w", left = "a", back = "s", right = "d"
        case raise = "e", lower = "q", turnLeft = "←", turnRight = "→", lookUp = "↑", lookDown = "↓"
    }

    private enum AnchorError: LocalizedError {
        case notRunning, missingAnchor, invalidFile

        var errorDescription: String? {
            switch self {
            case .notRunning: return "仿真追踪尚未启动。"
            case .missingAnchor: return "找不到待注册的仿真锚点。"
            case .invalidFile: return "仿真锚点文件包含无效位姿。"
            }
        }
    }

    private struct Walk {
        let path: [SIMD3<Float>]
        var index = 0
        var distance: Float = 0
        var elapsed: Float = 0
    }

    let scene = SimulatedIndoorScene()
    var onInput: ((TrackingInput) -> Void)?
    private(set) var isRunning = false
    @Published private(set) var status = Status()
    private(set) var visiblePatches: [SimulatorMeshPatchChunk] = []

    private let anchorURL: URL
    private var anchors: [UUID: [Float]] = [:]
    private var prepared: [UUID: simd_float4x4] = [:]
    private var emittedFloorIDs: Set<UUID> = []
    private var nativeTask: Task<Void, Never>?
    private var nativeSession: ARKitSession?
    private var nativeProvider: WorldTrackingProvider?
    private var worldFromCourse: simd_float4x4?
    private var nativePose: simd_float4x4?
    private var nativePoseUnavailable = false
    private var manualPose: simd_float4x4?
    private var walk: Walk?
    private var lostUntil: TimeInterval = 0
    private var occludedUntil: TimeInterval = 0
    private var injectDrift = false
    private var lastUpdate: TimeInterval?
    private var nextSensing: TimeInterval = 0

    init(anchorURL: URL = FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
        .appendingPathComponent("SimulationAnchors.json")) {
        self.anchorURL = anchorURL
    }

    private var pose: simd_float4x4 {
        manualPose ?? nativePose ?? makePose(at: [0, SimulatedIndoorScene.eyeHeight, 0], yaw: 0)
    }

    // A nil world transform means use the head anchor as the camera for the virtual view.
    var courseWorldTransform: simd_float4x4? { manualPose == nil && nativePose != nil ? worldFromCourse : nil }
    var courseHeadTransform: simd_float4x4 { simd_inverse(pose) }

    func start() async throws {
        guard !isRunning else { return }
        do {
            let data = try Data(contentsOf: anchorURL)
            anchors = try JSONDecoder().decode([UUID: [Float]].self, from: data)
            guard anchors.values.allSatisfy({ $0.count == 16 && $0.allSatisfy(\.isFinite) }) else {
                throw AnchorError.invalidFile
            }
        } catch let error as CocoaError where error.code == .fileReadNoSuchFile {
            anchors = [:]
        }
        isRunning = true
        nextSensing = 0
        onInput?(.provider(world: false, running: true, description: "仿真地面与台阶"))
        for (id, values) in anchors { emitAnchor(id, values: values, event: .added) }
        update(at: CACurrentMediaTime())

        // Native tracking is available on some Simulator runtimes. If the provider cannot
        // run, the head-anchored course and the manual controls share a virtual pose.
        guard WorldTrackingProvider.isSupported else { return }
        let session = ARKitSession()
        let provider = WorldTrackingProvider()
        nativeSession = session
        nativeProvider = provider
        nativeTask = Task { [weak self] in
            do { try await session.run([provider]) }
            catch {
                guard let self, self.nativeSession === session else { return }
                self.nativeProvider = nil
                self.nativeSession = nil
            }
        }
    }

    func stop() {
        isRunning = false
        nativeTask?.cancel()
        nativeTask = nil
        nativeSession?.stop()
        nativeSession = nil
        nativeProvider = nil
        nativePose = nil
        nativePoseUnavailable = false
        worldFromCourse = nil
        prepared.removeAll()
        emittedFloorIDs.removeAll()
        visiblePatches.removeAll()
        lostUntil = 0
        occludedUntil = 0
        lastUpdate = nil
        walk = nil
        status = Status()
    }

    func sample() -> DeviceTrackingSample {
        let time = CACurrentMediaTime()
        guard isRunning else { return .init(pose: nil, queryTime: time, reason: "providerNotRunning") }
        guard time >= lostUntil else { return .init(pose: nil, queryTime: time, reason: "deviceAnchorNil") }
        if manualPose == nil && nativePoseUnavailable {
            return .init(pose: nil, queryTime: time, reason: "deviceAnchorNil")
        }
        return .init(pose: pose, queryTime: time, reason: manualPose == nil && nativePose != nil ? "tracked" : "simulatedPose")
    }

    func prepareAnchor(at pose: simd_float4x4) -> UUID {
        let id = UUID()
        prepared[id] = pose
        return id
    }

    func addAnchor(id: UUID) async throws {
        guard isRunning else { throw AnchorError.notRunning }
        guard let pose = prepared.removeValue(forKey: id) else { throw AnchorError.missingAnchor }
        // Store the measured pose so injecting drift never alters the recorded route.
        var updated = anchors
        updated[id] = pose.values
        try saveAnchors(updated)
        emitAnchor(id, values: pose.values, event: .added)
    }

    func removeAnchor(id: UUID) async throws {
        guard isRunning else { throw AnchorError.notRunning }
        prepared[id] = nil
        var updated = anchors
        if updated.removeValue(forKey: id) != nil { try saveAnchors(updated) }
        onInput?(.waypoint(.init(id: id, event: .removed, pose: nil, isTracked: false, sourceTimestamp: CACurrentMediaTime())))
    }

    private func saveAnchors(_ value: [UUID: [Float]]) throws {
        try FileManager.default.createDirectory(at: anchorURL.deletingLastPathComponent(), withIntermediateDirectories: true)
        try JSONEncoder().encode(value).write(to: anchorURL, options: .atomic)
        anchors = value
    }

    private func emitAnchor(_ id: UUID, values: [Float], event: ObservationEvent) {
        var pose = simd_float4x4(columns: (
            SIMD4(values[0], values[1], values[2], values[3]), SIMD4(values[4], values[5], values[6], values[7]),
            SIMD4(values[8], values[9], values[10], values[11]), SIMD4(values[12], values[13], values[14], values[15])
        ))
        if injectDrift && pose.translation.y > 4.45 { pose.columns.3.x += 0.25 }
        onInput?(.waypoint(.init(id: id, event: event, pose: pose, isTracked: true, sourceTimestamp: CACurrentMediaTime())))
    }

    func update(at time: TimeInterval) {
        guard isRunning else { return }
        let elapsed = Float(lastUpdate.map { min(max(time - $0, 0), 0.25) } ?? 0)
        lastUpdate = time
        updateNativePose(at: time)
        if walk != nil, time >= lostUntil { advanceWalk(by: elapsed) }
        guard time >= nextSensing else { return }
        nextSensing = time + 0.2
        updateSensing(at: time)
    }

    private func updateNativePose(at time: TimeInterval) {
        guard let nativeProvider, nativeProvider.state == .running,
              let device = nativeProvider.queryDeviceAnchor(atTimestamp: time), device.isTracked,
              device.originFromAnchorTransform.isFinite else {
            nativePoseUnavailable = nativePose != nil
            return
        }
        nativePoseUnavailable = false
        let worldPose = device.originFromAnchorTransform
        if worldFromCourse == nil {
            worldFromCourse = makePose(at: worldPose.translation - [0, SimulatedIndoorScene.eyeHeight, 0], yaw: yaw(of: worldPose))
        }
        if let worldFromCourse {
            nativePose = simd_inverse(worldFromCourse) * worldPose
        }
    }

    private func updateSensing(at time: TimeInterval) {
        let position = pose.translation
        let forward = -SIMD3(pose.columns.2.x, pose.columns.2.y, pose.columns.2.z)
        let nearbyFloors = time >= lostUntil ? scene.floors.filter { $0.distance(to: position) <= 8 } : []
        let nearbyIDs = Set(nearbyFloors.map(\.id))
        for id in emittedFloorIDs.subtracting(nearbyIDs) {
            onInput?(.floor(.init(id: id, event: .removed, timestamp: time, alignment: "horizontal",
                                  classification: "floor", extent: nil), accepted: nil))
        }
        for floor in nearbyFloors {
            let surface = floor.observation(at: time)
            let event: ObservationEvent = emittedFloorIDs.contains(floor.id) ? .updated : .added
            onInput?(.floor(.init(id: floor.id, event: event, timestamp: time, alignment: "horizontal",
                                  classification: "floor", extent: surface), accepted: surface))
        }
        emittedFloorIDs = nearbyIDs
        visiblePatches = time >= max(lostUntil, occludedUntil) ? scene.patches.filter { patch in
            let delta = patch.treadCenter - position
            let distance = simd_length(delta)
            return distance <= 4.5 && distance > 0.01 && simd_dot(forward, delta / distance) >= 0.42
        } : []
        let ground = scene.groundHeight(at: position)
        let value = Status(ground: ground, eyeHeight: ground.map { position.y - $0 }, visibleTreads: visiblePatches.count,
                           isWalking: walk != nil, hasNativePose: nativePose != nil && !nativePoseUnavailable,
                           usesManualView: manualPose != nil,
                           isOccluded: time < occludedUntil, hasInjectedLoss: time < lostUntil, hasAnchorDrift: injectDrift)
        if value != status { status = value }
    }

    func move(_ input: Input) {
        guard isRunning else { return }
        walk = nil
        let initial = pose
        var position = initial.translation
        var yaw = yaw(of: initial)
        var pitch = asin(min(max(-initial.columns.2.y, -1), 1))
        let forward = SIMD3<Float>(-sin(yaw), 0, -cos(yaw))
        let right = SIMD3<Float>(cos(yaw), 0, -sin(yaw))
        switch input {
        case .forward: position += forward * 0.18
        case .back: position -= forward * 0.18
        case .left: position -= right * 0.18
        case .right: position += right * 0.18
        case .raise: position.y += SimulatedIndoorScene.riserHeight
        case .lower: position.y -= SimulatedIndoorScene.riserHeight
        case .turnLeft: yaw += .pi / 12
        case .turnRight: yaw -= .pi / 12
        case .lookUp: pitch += .pi / 15
        case .lookDown: pitch -= .pi / 15
        }
        manualPose = makePose(at: position, yaw: yaw, pitch: min(max(pitch, -1.48), 1.48))
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    func place(at point: SIMD3<Float>, facing next: SIMD3<Float>? = nil) {
        walk = nil
        let yaw = next.map { heading(from: point, to: $0) } ?? 0
        manualPose = makePose(at: point, yaw: yaw)
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    func useNativeCamera() {
        guard nativePose != nil, !nativePoseUnavailable else { return }
        walk = nil
        manualPose = nil
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    func startWalk(path: [SIMD3<Float>]) {
        guard isRunning, path.count >= 2 else { return }
        place(at: path[0], facing: path[1])
        walk = Walk(path: path)
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    func stopWalk() {
        walk = nil
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    private func advanceWalk(by interval: Float) {
        guard var walk else { return }
        walk.elapsed += interval
        walk.distance += 1.2 * interval
        while walk.index < walk.path.count - 1 {
            let a = walk.path[walk.index]
            let b = walk.path[walk.index + 1]
            let length = horizontalDistance(a, b)
            if walk.distance < length {
                let point = a + (b - a) * (walk.distance / length)
                let y = scene.groundHeight(at: point).map { $0 + SimulatedIndoorScene.eyeHeight } ?? point.y
                let strideBob = 0.015 * sin(walk.elapsed * 2 * .pi * 1.8)
                let currentYaw = yaw(of: pose)
                let change = heading(from: a, to: b) - currentYaw
                let delta = atan2(sin(change), cos(change))
                let maxTurn = 4 * interval
                let nextYaw = currentYaw + min(max(delta, -maxTurn), maxTurn)
                let pitch: Float = abs(a.y - b.y) > 0.35 ? -.pi / 8 : -.pi / 16
                manualPose = makePose(at: [point.x, y + strideBob, point.z], yaw: nextYaw, pitch: pitch)
                self.walk = walk
                return
            }
            walk.distance -= length
            walk.index += 1
        }
        let end = walk.path[walk.index]
        manualPose = makePose(at: end, yaw: heading(from: walk.path[walk.index - 1], to: end), pitch: -.pi / 16)
        self.walk = nil
    }

    func injectTrackingLoss() {
        let time = CACurrentMediaTime()
        walk = nil
        lostUntil = time + 1
        nextSensing = 0
        update(at: time)
    }

    func toggleAnchorDrift() {
        injectDrift.toggle()
        for (id, values) in anchors where values[13] > 4.45 {
            emitAnchor(id, values: values, event: .updated)
        }
        nextSensing = 0
        update(at: CACurrentMediaTime())
    }

    func occludeTreads() {
        let time = CACurrentMediaTime()
        occludedUntil = time + 4
        nextSensing = 0
        update(at: time)
    }

    private func yaw(of pose: simd_float4x4) -> Float { atan2(pose.columns.2.x, pose.columns.2.z) }
    private func heading(from a: SIMD3<Float>, to b: SIMD3<Float>) -> Float { atan2(a.x - b.x, a.z - b.z) }

    private func makePose(at position: SIMD3<Float>, yaw: Float, pitch: Float = 0) -> simd_float4x4 {
        let orientation = simd_quatf(angle: yaw, axis: [0, 1, 0]) * simd_quatf(angle: pitch, axis: [1, 0, 0])
        var matrix = simd_float4x4(orientation)
        matrix.columns.3 = SIMD4(position, 1)
        return matrix
    }
}
#endif
