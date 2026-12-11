import RealityKit
import SwiftUI

/// 沉浸空间：视线前方的提示面板（P1 加入采集进度、调试骨架和结果卡片）。
struct CaptureImmersiveView: View {
    var model: AppModel

    var body: some View {
        RealityView { content, attachments in
            if let panel = attachments.entity(for: "prompt") {
                // 视线前方 1 米、略低于眼睛高度
                panel.position = [0, 1.3, -1.0]
                content.add(panel)
            }
        } attachments: {
            Attachment(id: "prompt") {
                VStack(spacing: 12) {
                    Text("WearerID")
                        .font(.title)
                    Text("采集功能在 P1 实现")
                        .foregroundStyle(.secondary)
                }
                .padding(32)
                .glassBackgroundEffect()
            }
        }
        .onAppear { model.immersiveSpaceState = .open }
        .onDisappear {
            model.immersiveSpaceState = .closed
            model.step = .idle
        }
    }
}
