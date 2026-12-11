import RealityKit
import SwiftUI

/// 沉浸空间：调试骨架 + 视线前方的提示面板（设计文档第 9 节）。
/// 打开时启动 ARKit，关闭时停止。
struct CaptureImmersiveView: View {
    var model: AppModel

    var body: some View {
        RealityView { content, attachments in
            content.add(model.capture.debugSkeleton.root)
            if let panel = attachments.entity(for: "panel") {
                panel.name = "CapturePanel"
                panel.position = [0, 1.5, -1.1]
                content.add(panel)
            }
        } update: { content, attachments in
            guard let panel = attachments.entity(for: "panel"),
                  let placement = model.capture.panelPlacement else { return }
            panel.look(at: placement.lookAt, from: placement.position, relativeTo: nil, forward: .positiveZ)
        } attachments: {
            Attachment(id: "panel") {
                CapturePanelView(model: model)
            }
        }
        .task {
            model.immersiveSpaceState = .open
            await model.capture.start()
        }
        .onDisappear {
            model.capture.stop()
            model.captureSpaceClosed()
            model.immersiveSpaceState = .closed
        }
    }
}
