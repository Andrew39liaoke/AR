import AVFoundation
import Foundation
import NursingHomeNavCore

/// Chinese voice prompts for walking guidance, a little slower than the default rate for older users.
/// `SpeechQueue` decides what is said when: stairs before turns before small talk, and lines of the same
/// importance let each other finish for a moment.
@MainActor
final class NavigationVoice {
    private let synthesizer = AVSpeechSynthesizer()
    private let observer = SpeechEndObserver()
    private let voice = AVSpeechSynthesisVoice(language: "zh-CN")
    private var queue = SpeechQueue()
    private var utterance: AVSpeechUtterance?
    private var deadline: Task<Void, Never>?
    var isEnabled = true

    enum Outcome { case spoken(interruptedPrevious: Bool), muted, skipped }
    /// Every prompt (for the run log), when it is said or given up.
    var onSpeak: ((_ text: String, _ outcome: Outcome) -> Void)?

    init() {
        observer.ended = { [weak self] id in
            guard let self, let utterance = self.utterance, ObjectIdentifier(utterance) == id else { return }
            self.utterance = nil
            self.handle(self.queue.finished(now: Self.now))
        }
        synthesizer.delegate = observer
    }

    func speak(_ text: String, priority: SpeechPriority = .guidance) {
        guard !text.isEmpty else { return }
        guard isEnabled else {
            onSpeak?(text, .muted)
            return
        }
        handle(queue.add(text, priority: priority, now: Self.now))
    }

    func stop() {
        queue.clear()
        deadline?.cancel()
        utterance = nil
        synthesizer.stopSpeaking(at: .immediate)
    }

    /// Lines not said yet are about a walk that is over; the one being spoken may finish.
    func clearWaiting() {
        queue.clearWaiting()
        deadline?.cancel()
    }

    private static var now: TimeInterval { ProcessInfo.processInfo.systemUptime }

    private func handle(_ events: [SpeechQueue.Event]) {
        for event in events {
            switch event {
            case .skipped(let text):
                onSpeak?(text, .skipped)
            case .speak(let text, let interrupting):
                onSpeak?(text, .spoken(interruptedPrevious: interrupting))
                if synthesizer.isSpeaking { synthesizer.stopSpeaking(at: .word) }
                let utterance = AVSpeechUtterance(string: text)
                utterance.voice = voice
                utterance.rate = AVSpeechUtteranceDefaultSpeechRate * 0.85
                utterance.preUtteranceDelay = 0.05
                self.utterance = utterance
                synthesizer.speak(utterance)
            }
        }
        deadline?.cancel()
        guard let next = queue.nextDeadline else { return }
        deadline = Task { [weak self] in
            try? await Task.sleep(for: .seconds(max(0.01, next - Self.now)))
            guard let self, !Task.isCancelled else { return }
            self.handle(self.queue.advance(now: Self.now))
        }
    }
}

/// Reports on the main actor that an utterance ended, by itself or cut off.
private final class SpeechEndObserver: NSObject, AVSpeechSynthesizerDelegate {
    @MainActor var ended: ((ObjectIdentifier) -> Void)?

    func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didFinish utterance: AVSpeechUtterance) { report(utterance) }
    func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didCancel utterance: AVSpeechUtterance) { report(utterance) }

    private func report(_ utterance: AVSpeechUtterance) {
        let id = ObjectIdentifier(utterance)
        Task { @MainActor in self.ended?(id) }
    }
}
