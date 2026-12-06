import AVFoundation
import Foundation

/// Chinese voice prompts for walking guidance, a little slower than the default rate for older users.
/// A new prompt interrupts an unfinished one so the latest instruction is always current.
@MainActor
final class NavigationVoice {
    private let synthesizer = AVSpeechSynthesizer()
    private let voice = AVSpeechSynthesisVoice(language: "zh-CN")
    var isEnabled = true

    func speak(_ text: String) {
        guard isEnabled, !text.isEmpty else { return }
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .word)
        }
        let utterance = AVSpeechUtterance(string: text)
        utterance.voice = voice
        utterance.rate = AVSpeechUtteranceDefaultSpeechRate * 0.85
        utterance.preUtteranceDelay = 0.05
        synthesizer.speak(utterance)
    }

    func stop() {
        synthesizer.stopSpeaking(at: .immediate)
    }
}
