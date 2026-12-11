import ARKit
import Foundation
import Observation
import QuartzCore
import RealityKit
import WearerIDCore

/// 一次采集的产出：原始帧 + 提取出的特征 + 便于现场查看的摘要。
struct CaptureOutput: Sendable {
    var capture: CaptureResult
    var features: SampleFeatures
    var rejections: [WearerIDCore.Chirality: [HandFrameRejection: Int]]
    var status: HandCaptureStatus
}

/// 沉浸空间里的采集会话（设计文档第 2、3 节）：
/// 准备倒计时 → 站直 2 秒测身高 → 双手举到胸前采集 → 提取特征。
///
/// ARKit 的数据提供者只能运行一次，所以每次打开沉浸空间都新建一组。
@MainActor
@Observable
final class CaptureSession {
    enum Phase: Equatable {
        /// 还没启动 ARKit。
        case stopped
        /// ARKit 已运行，等待操作者点"开始"。
        case ready
        /// 开始前的倒计时，让护工退开、佩戴者站好。
        case preparing(secondsLeft: Int)
        /// 第 1 步：测身高。
        case measuringHeight(progress: Double)
        /// 第 2 步：采集手部。
        case capturingHands(secondsLeft: Int)
        /// 采完，等待保存 / 重来。
        case finished
        /// 出错（不支持、没有权限、两只手都没采到等）。
        case failed(String)
    }

    private(set) var phase: Phase = .stopped
    /// 本次手部采集中各只手已采到的有效帧数。
    private(set) var validFrames: [WearerIDCore.Chirality: Int] = [:]
    private(set) var output: CaptureOutput?
    /// 提示面板的位置：开始时放在佩戴者视线前方，之后不再跟着头动。
    private(set) var panelPlacement: (position: SIMD3<Float>, lookAt: SIMD3<Float>)?

    /// 采完一次（`phase` 刚变成 `.finished`）时调用，识别模式用它自动开始匹配。
    var onFinished: ((CaptureOutput) -> Void)?

    var showDebugSkeleton = true {
        didSet { debugSkeleton.root.isEnabled = showDebugSkeleton }
    }

    let debugSkeleton = DebugSkeleton()

    private var session: ARKitSession?
    private var worldTracking: WorldTrackingProvider?
    private var tasks: [Task<Void, Never>] = []
    private var captureTask: Task<Void, Never>?

    /// 检测到的地面平面：平面 ID → (中心 x, z, 高度 y)。
    private var floorPlanes: [UUID: SIMD3<Float>] = [:]

    // 手部采集期间的缓冲
    private var isRecordingHands = false
    private var handFrames: [HandFrame] = []
    private var handHeadFrames: [HeadFrame] = []
    private var previousFrame: [WearerIDCore.Chirality: HandFrame] = [:]
    private var configuration = CaptureConfiguration()

    // MARK: 启动与停止

    func start() async {
        guard phase == .stopped else { return }
        guard HandTrackingProvider.isSupported, WorldTrackingProvider.isSupported else {
            phase = .failed("这台设备不支持手部追踪或世界追踪（模拟器里没有手部数据）。")
            return
        }

        let session = ARKitSession()
        let authorization = await session.requestAuthorization(for: [.handTracking, .worldSensing])
        if authorization.values.contains(where: { $0 != .allowed }) {
            phase = .failed("需要在设置里允许手部追踪和周围环境感知。")
            return
        }

        let handTracking = HandTrackingProvider()
        let worldTracking = WorldTrackingProvider()
        var providers: [any DataProvider] = [handTracking, worldTracking]
        let planeDetection: PlaneDetectionProvider? = PlaneDetectionProvider.isSupported
            ? PlaneDetectionProvider(alignments: [.horizontal]) : nil
        if let planeDetection { providers.append(planeDetection) }

        do {
            try await session.run(providers)
        } catch {
            phase = .failed("ARKit 启动失败：\(error.localizedDescription)")
            return
        }
        self.session = session
        self.worldTracking = worldTracking

        tasks.append(Task { [weak self] in
            for await update in handTracking.anchorUpdates {
                self?.handle(update)
            }
        })
        if let planeDetection {
            tasks.append(Task { [weak self] in
                for await update in planeDetection.anchorUpdates {
                    self?.handle(update)
                }
            })
        }
        phase = .ready
    }

    func stop() {
        captureTask?.cancel()
        captureTask = nil
        tasks.forEach { $0.cancel() }
        tasks.removeAll()
        session?.stop()
        session = nil
        worldTracking = nil
        floorPlanes.removeAll()
        isRecordingHands = false
        debugSkeleton.hideAll()
        phase = .stopped
    }

    // MARK: 采集流程

    /// 开始一次采集。完成后 `phase == .finished`，结果在 `output`。
    func beginCapture(posture: Posture, configuration: CaptureConfiguration, preparationSeconds: Int = 3) {
        guard phase == .ready || phase == .finished || isFailedAfterStart else { return }
        self.configuration = configuration
        output = nil
        placePanelInFrontOfWearer()
        captureTask = Task { [weak self] in
            await self?.runCapture(posture: posture, preparationSeconds: preparationSeconds)
        }
    }

    /// ARKit 是否已经在运行（启动失败、没有权限时为 false）。
    var isRunning: Bool { session != nil }

    /// 启动失败后重试：清掉失败状态，重新申请权限并启动 ARKit。
    func restart() async {
        stop()
        await start()
    }

    /// 放弃这次结果，回到"等待开始"。
    func discardResult() {
        output = nil
        if session != nil { phase = .ready }
    }

    private var isFailedAfterStart: Bool {
        if case .failed = phase { return session != nil }
        return false
    }

    private func runCapture(posture: Posture, preparationSeconds: Int) async {
        do {
            for second in stride(from: preparationSeconds, to: 0, by: -1) {
                phase = .preparing(secondsLeft: second)
                try await Task.sleep(for: .seconds(1))
            }

            let heightFrames = try await measureHeight(duration: 2)
            let handResult = try await captureHands()

            let capture = CaptureResult(
                capturedAt: Date(),
                posture: posture,
                floorPlaneY: floorPlaneY(),
                heightHeadFrames: heightFrames,
                handHeadFrames: handResult.heads,
                handFrames: handResult.frames
            )
            if handResult.status == .failed {
                phase = .failed("没采到手。请两只手张开、手背朝向自己，举到胸前保持不动，再试一次。")
                return
            }
            let features = FeatureExtractor.extract(from: capture, configuration: configuration)
            var rejections: [WearerIDCore.Chirality: [HandFrameRejection: Int]] = [:]
            for chirality in Chirality.allCases {
                rejections[chirality] = FeatureExtractor.selectValidFrames(
                    chirality, frames: capture.handFrames, heads: capture.handHeadFrames,
                    configuration: configuration
                ).rejections
            }
            let finished = CaptureOutput(capture: capture, features: features, rejections: rejections,
                                         status: handResult.status)
            output = finished
            phase = .finished
            onFinished?(finished)
        } catch {
            isRecordingHands = false
            if session != nil { phase = .ready }
        }
    }

    /// 第 1 步：约 90 Hz 采样设备位姿。
    private func measureHeight(duration: TimeInterval) async throws -> [HeadFrame] {
        var frames: [HeadFrame] = []
        let start = CACurrentMediaTime()
        while true {
            let now = CACurrentMediaTime()
            let elapsed = now - start
            if elapsed >= duration { break }
            phase = .measuringHeight(progress: elapsed / duration)
            if let anchor = worldTracking?.queryDeviceAnchor(atTimestamp: now), anchor.isTracked {
                frames.append(HeadFrame(deviceAnchor: anchor, timestamp: now))
            }
            try await Task.sleep(for: .milliseconds(11))
        }
        return frames
    }

    /// 第 2 步：打开记录开关，等到两只手采满或超时。帧本身在 `handle(_:)` 里收集。
    private func captureHands() async throws
        -> (frames: [HandFrame], heads: [HeadFrame], status: HandCaptureStatus) {
        handFrames.removeAll()
        handHeadFrames.removeAll()
        previousFrame.removeAll()
        validFrames = [:]
        isRecordingHands = true
        defer { isRecordingHands = false }

        let start = CACurrentMediaTime()
        while true {
            let elapsed = CACurrentMediaTime() - start
            let status = HandCaptureProgress.status(validFrames: validFrames, elapsed: elapsed,
                                                    configuration: configuration)
            if status != .inProgress {
                return (handFrames, handHeadFrames, status)
            }
            phase = .capturingHands(secondsLeft: max(0, Int((configuration.handCaptureTimeout - elapsed).rounded(.up))))
            try await Task.sleep(for: .milliseconds(50))
        }
    }

    // MARK: ARKit 更新

    private func handle(_ update: AnchorUpdate<HandAnchor>) {
        let anchor = update.anchor
        let chirality: WearerIDCore.Chirality = anchor.chirality == .left ? .left : .right
        guard update.event != .removed, anchor.isTracked,
              let frame = HandFrame(anchor: anchor, timestamp: update.timestamp) else {
            debugSkeleton.hide(chirality)
            return
        }

        let head = worldTracking?.queryDeviceAnchor(atTimestamp: update.timestamp)
            .map { HeadFrame(deviceAnchor: $0, timestamp: update.timestamp) }
        let rejection = HandFrameFilter.evaluate(frame, previous: previousFrame[chirality], head: head,
                                                 configuration: configuration)
        previousFrame[chirality] = frame

        if isRecordingHands {
            handFrames.append(frame)
            if let head { handHeadFrames.append(head) }
            if rejection == nil { validFrames[chirality, default: 0] += 1 }
        }
        if showDebugSkeleton {
            debugSkeleton.update(frame, frameValid: rejection == nil)
        }
    }

    private func handle(_ update: AnchorUpdate<PlaneAnchor>) {
        let anchor = update.anchor
        guard anchor.surfaceClassification == .floor else { return }
        if update.event == .removed {
            floorPlanes[anchor.id] = nil
        } else {
            let t = anchor.originFromAnchorTransform.columns.3
            floorPlanes[anchor.id] = SIMD3(t.x, t.y, t.z)
        }
    }

    /// 离佩戴者水平距离最近的地面平面的高度；没检测到返回 nil。
    private func floorPlaneY() -> Float? {
        let head = worldTracking?.queryDeviceAnchor(atTimestamp: CACurrentMediaTime())?.originFromAnchorTransform.columns.3
        let headXZ = SIMD2<Float>(head?.x ?? 0, head?.z ?? 0)
        return floorPlanes.values.min {
            simd_distance(SIMD2($0.x, $0.z), headXZ) < simd_distance(SIMD2($1.x, $1.z), headXZ)
        }?.y
    }

    private func placePanelInFrontOfWearer() {
        guard let anchor = worldTracking?.queryDeviceAnchor(atTimestamp: CACurrentMediaTime()) else { return }
        let head = HeadFrame(deviceAnchor: anchor, timestamp: 0)
        let forward = head.horizontalForward ?? SIMD3(0, 0, -1)
        // 视线前方 1.1 米、比眼睛略高，避开胸前举手的位置
        let position = head.position + forward * 1.1 + SIMD3(0, 0.05, 0)
        panelPlacement = (position, head.position)
    }
}
