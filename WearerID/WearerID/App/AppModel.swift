import Foundation
import Observation
import WearerIDCore

/// App 全局状态。P0 只有骨架：姿势选择、沉浸空间开关和当前步骤；
/// 采集（P1）、识别与用户管理（P2）在后续阶段接入。
@MainActor
@Observable
final class AppModel {
    static let captureSpaceID = "CaptureSpace"

    enum ImmersiveSpaceState {
        case closed
        case inTransition
        case open
    }

    /// 识别流程的步骤（设计文档第 2 节）。
    enum Step: Equatable {
        case idle
        /// 第 1 步：站直 2 秒测身高。
        case measuringHeight
        /// 第 2 步：双手张开举到胸前。
        case capturingHands
        /// 显示识别结果，等待确认或纠正。
        case showingResult
    }

    var immersiveSpaceState: ImmersiveSpaceState = .closed
    var step: Step = .idle
    var posture: Posture = .standing

    /// 有效帧条件与采集目标。
    var captureConfiguration = CaptureConfiguration()
    /// 匹配阈值与权重。
    var matcherConfiguration = MatcherConfiguration()
}
