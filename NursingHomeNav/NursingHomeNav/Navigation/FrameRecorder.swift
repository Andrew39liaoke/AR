import Foundation
import NursingHomeNavCore
import QuartzCore

/// Times every refresh of the display while navigating (`FrameSecond`) and keeps the log in Documents/FrameLogs. Not
/// observable on purpose: it changes with every frame.
@MainActor
final class FrameRecorder {
    /// A longer gap is the headset taken off or the app in the background, not a stutter.
    private static let pause: TimeInterval = 2
    private static let secondsPerWrite = 5

    private let root = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
    private let queue = DispatchQueue(label: "FrameRecorder", qos: .utility)
    private var link: CADisplayLink?
    private var onFrame: (() -> Void)?
    private var file: FrameLogFile?
    private var startedAt: TimeInterval = 0
    private var last: TimeInterval?
    private var current: FrameSecond?
    private var unwritten: [FrameSecond] = []

    /// Calls `onFrame` at every refresh until `finish`; it answers with `tick` or `pause`.
    func start(_ onFrame: @escaping () -> Void) {
        self.onFrame = onFrame
        guard link == nil else { return }
        let link = CADisplayLink(target: self, selector: #selector(refreshed))
        link.preferredFrameRateRange = CAFrameRateRange(minimum: 60, maximum: 120, preferred: 120)   // every refresh
        link.add(to: .main, forMode: .common)
        self.link = link
    }

    @objc private func refreshed() { onFrame?() }

    /// Once per refresh. `head` is only asked for when a second is complete.
    func tick(miniature: FrameSecond.Miniature, head: () -> SIMD3<Float>?) {
        guard let link, link.duration > 0 else { return }
        let now = link.timestamp
        defer { last = now }
        guard let last, now - last < Self.pause else { return }
        if file == nil {
            file = try? FrameLogFile(rootURL: root)
            startedAt = now
        }
        if let entry = current, entry.miniature != miniature || entry.seconds >= 1 { close(entry, head: head()) }
        if current == nil { current = FrameSecond(t: now - startedAt, miniature: miniature, refreshRate: 1 / link.duration) }
        current?.add(interval: now - last)
    }

    /// Guidance is interrupted (locating again): the gap is not a frame.
    func pause() { last = nil }

    /// End of navigation: writes what is left. The summary of the whole log comes once it is on disk.
    func finish(_ done: @escaping @MainActor (FrameSummary?) -> Void) {
        link?.invalidate()   // it holds on to this object
        link = nil
        onFrame = nil
        last = nil
        if let entry = current { close(entry, head: nil) }
        guard let file else { return }
        write()
        self.file = nil
        queue.async {
            let summary = FrameSummary(FrameLogFile.read(file.url))
            Task { @MainActor in done(summary) }
        }
    }

    static func latestSummary() async -> FrameSummary? {
        await Task.detached(priority: .utility) {
            let root = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            return FrameLogFile.latest(rootURL: root).flatMap { FrameSummary(FrameLogFile.read($0)) }
        }.value
    }

    private func close(_ entry: FrameSecond, head: SIMD3<Float>?) {
        var entry = entry
        entry.thermal = ProcessInfo.processInfo.thermalState.rawValue
        entry.head = head
        unwritten.append(entry)
        current = nil
        if unwritten.count >= Self.secondsPerWrite { write() }
    }

    private func write() {
        guard let file, !unwritten.isEmpty else { return }
        let entries = unwritten
        unwritten = []
        queue.async {
            do { try file.append(entries) } catch { print("[Frames] log not written: \(error)") }
        }
    }
}
