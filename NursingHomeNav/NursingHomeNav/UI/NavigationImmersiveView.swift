import RealityKit
import SwiftUI

struct NavigationImmersiveView: View {
    let coordinator: AppCoordinator
    @State private var lastDragTranslation: CGSize = .zero
    @State private var lastMagnification: CGFloat = 1.0

    /// Exact head-space offset proven in VisionArrowDemo:
    /// right 22 cm, down 22 cm, forward 55 cm — comfortable bottom-right arm-reach & gaze-pinch zone.
    private let bottomRightControlsOffset = SIMD3<Float>(0.22, -0.22, -0.55)

    var body: some View {
        RealityView { content, attachments in
            content.add(coordinator.workspaceRenderer.workspaceRoot)

            if let controls = attachments.entity(for: "controls") {
                let headAnchor = AnchorEntity(.head)
                controls.position = bottomRightControlsOffset
                headAnchor.addChild(controls)
                content.add(headAnchor)
            }
        } attachments: {
            Attachment(id: "controls") {
                FloatingScanHUDView(coordinator: coordinator)
            }
        }
        .gesture(
            DragGesture()
                .targetedToEntity(coordinator.workspaceRenderer.turntablePivot)
                .onChanged { value in
                    guard coordinator.phase == .inspectingMiniature else { return }
                    let dx = Float(value.translation.width - lastDragTranslation.width)
                    let dy = Float(value.translation.height - lastDragTranslation.height)
                    lastDragTranslation = value.translation
                    coordinator.rotateMiniature(deltaYaw: dx * 0.008, deltaPitch: dy * 0.006)
                }
                .onEnded { _ in
                    lastDragTranslation = .zero
                }
        )
        .gesture(
            MagnifyGesture()
                .targetedToEntity(coordinator.workspaceRenderer.turntablePivot)
                .onChanged { value in
                    guard coordinator.phase == .inspectingMiniature else { return }
                    let ratio = Float(value.magnification / max(0.01, lastMagnification))
                    lastMagnification = value.magnification
                    coordinator.scaleMiniature(multiplier: ratio)
                }
                .onEnded { _ in
                    lastMagnification = 1.0
                }
        )
        .task {
            await coordinator.onImmersiveSpaceOpened()
        }
        .onDisappear {
            coordinator.onImmersiveSpaceClosed()
        }
    }
}
