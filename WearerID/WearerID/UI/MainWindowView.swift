import SwiftUI
import WearerIDCore

/// 主窗口（设计文档第 9 节）。P0 只有姿势选择和开始识别按钮；用户列表、统计、设置在 P2 加入。
struct MainWindowView: View {
    @Bindable var model: AppModel
    @Environment(\.openImmersiveSpace) private var openImmersiveSpace
    @Environment(\.dismissImmersiveSpace) private var dismissImmersiveSpace

    var body: some View {
        NavigationStack {
            Form {
                Section("识别") {
                    Picker("姿势", selection: $model.posture) {
                        Text("站着").tag(Posture.standing)
                        Text("坐着").tag(Posture.seated)
                    }
                    .pickerStyle(.segmented)

                    Button(model.immersiveSpaceState == .open ? "结束" : "开始识别") {
                        Task { await toggleCaptureSpace() }
                    }
                    .disabled(model.immersiveSpaceState == .inTransition)
                }

                Section("用户") {
                    Text("还没有用户。")
                        .foregroundStyle(.secondary)
                }
            }
            .navigationTitle("WearerID")
        }
    }

    private func toggleCaptureSpace() async {
        switch model.immersiveSpaceState {
        case .open:
            model.immersiveSpaceState = .inTransition
            await dismissImmersiveSpace()
            // 状态在 CaptureImmersiveView.onDisappear 里改回 .closed
        case .closed:
            model.immersiveSpaceState = .inTransition
            switch await openImmersiveSpace(id: AppModel.captureSpaceID) {
            case .opened:
                break // 状态在 CaptureImmersiveView.onAppear 里改成 .open
            case .userCancelled, .error:
                model.immersiveSpaceState = .closed
            @unknown default:
                model.immersiveSpaceState = .closed
            }
        case .inTransition:
            break
        }
    }
}
