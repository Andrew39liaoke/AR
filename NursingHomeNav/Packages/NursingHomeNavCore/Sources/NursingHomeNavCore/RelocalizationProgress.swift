import Foundation

/// What the user sees (and hears) while the app waits for the saved WorldAnchors to line up.
///
/// Relocalization has two phases on device:
/// 1. *searching* — no saved anchor has been recognised yet; the user is not where the map was recorded or
///    has not looked around enough;
/// 2. *converging* — anchors are back, but visionOS still reports them in a frame whose floor is off
///    (`AnchorChainRelocalizer.verticalPlausibility`); on device this lasted 15–70 s and always ended once the
///    user walked a few steps.
/// The progress bar is deliberately coarse: it tells the user that something is happening and which action
/// helps, it is not a time estimate.
public struct RelocalizationProgress: Sendable, Equatable {
    public enum Stage: Sendable, Equatable {
        case searching
        case converging
        case aligned
    }

    public let stage: Stage
    public let trackedAnchors: Int
    public let totalAnchors: Int
    /// Mapped floor height error of the best current alignment (m), when anchors are tracked.
    public let floorOffset: Float?
    public let elapsed: TimeInterval
    /// 0…1 for a progress bar.
    public let fraction: Double
    public let title: String
    public let hint: String
    /// Key of the spoken hint for this state; speak it when it changes (nil = nothing new to say).
    public let voiceKey: String?

    /// Seconds without any recognised anchor before the hint asks the user to move somewhere else.
    public static let searchingPatience: TimeInterval = 8
    /// Floor error that counts as converged (matches `verticalPlausibility`'s default tolerance).
    public static let floorTolerance: Float = 0.35

    public static func evaluate(
        elapsed: TimeInterval,
        trackedAnchors: Int,
        totalAnchors: Int,
        floorOffset: Float?,
        isAligned: Bool
    ) -> RelocalizationProgress {
        if isAligned {
            return RelocalizationProgress(
                stage: .aligned, trackedAnchors: trackedAnchors, totalAnchors: totalAnchors, floorOffset: floorOffset,
                elapsed: elapsed, fraction: 1, title: "定位完成", hint: "", voiceKey: nil
            )
        }

        if trackedAnchors == 0 || floorOffset == nil {
            // Creeps toward 0.3 so the bar visibly moves while the user looks around.
            let fraction = 0.05 + 0.25 * min(1, elapsed / 20)
            let patient = elapsed < searchingPatience
            return RelocalizationProgress(
                stage: .searching, trackedAnchors: trackedAnchors, totalAnchors: totalAnchors, floorOffset: nil,
                elapsed: elapsed, fraction: fraction,
                title: "正在识别周围环境",
                hint: patient
                    ? "请站在建图时走过的地方，慢慢环视四周的墙面和家具。"
                    : "还没认出这里：请走到建图时走过的走廊或房间门口，面向墙面慢慢环视。",
                voiceKey: patient ? nil : "searchingMove"
            )
        }

        let offset = abs(floorOffset ?? 0)
        // 1.0 m or more off → 0.4, at the tolerance → 0.95.
        let closeness = Double(max(0, min(1, 1 - (offset - floorTolerance) / (1.0 - floorTolerance))))
        return RelocalizationProgress(
            stage: .converging, trackedAnchors: trackedAnchors, totalAnchors: totalAnchors, floorOffset: offset,
            elapsed: elapsed, fraction: 0.4 + 0.55 * closeness,
            title: "已认出 \(trackedAnchors) 个锚点，正在校准",
            hint: offset <= floorTolerance
                // The floor lines up but the head is at no known height (e.g. on stairs the map has no record of).
                ? "地面已对上，但当前位置的高度和地图里的楼层对不上：请走到平地上，系统会自动校准。"
                : String(format: "高度偏差 %.1f 米（降到 0.35 米以内即可）：请沿走廊慢慢走几步，系统会自动校准。", offset),
            voiceKey: "converging"
        )
    }

    /// Spoken text for `voiceKey`.
    public static func spokenText(for voiceKey: String) -> String? {
        switch voiceKey {
        case "searchingMove": return "还没认出这里，请走到走廊或房间门口，慢慢环视四周"
        case "converging": return "已认出周围环境，请沿走廊慢慢走几步，正在校准位置"
        default: return nil
        }
    }
}
