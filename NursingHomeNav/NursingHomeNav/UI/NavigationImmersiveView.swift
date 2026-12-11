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
            // Floor miniature while navigating: tap a storey's floor or a destination pin to pick the goal.
            SpatialTapGesture()
                .targetedToAnyEntity()
                .onEnded { value in
                    guard coordinator.floorMiniature.isPart(value.entity) else { return }
                    let point = value.convert(value.location3D, from: .local, to: value.entity)
                    coordinator.handleFloorMiniatureTap(on: value.entity, at: point)
                }
        )
        .gesture(
            DragGesture()
                .targetedToAnyEntity()
                .onChanged { value in
                    let dx = Float(value.translation.width - lastDragTranslation.width)
                    let dy = Float(value.translation.height - lastDragTranslation.height)
                    lastDragTranslation = value.translation
                    if coordinator.floorMiniature.isPart(value.entity) {
                        coordinator.floorMiniature.rotate(deltaYaw: dx * 0.01)
                        return
                    }
                    guard coordinator.phase == .inspectingMiniature, isTurntable(value.entity) else { return }
                    coordinator.rotateMiniature(deltaYaw: dx * 0.008, deltaPitch: dy * 0.006)
                }
                .onEnded { _ in
                    lastDragTranslation = .zero
                }
        )
        .gesture(
            MagnifyGesture()
                .targetedToAnyEntity()
                .onChanged { value in
                    let ratio = Float(value.magnification / max(0.01, lastMagnification))
                    lastMagnification = value.magnification
                    if coordinator.floorMiniature.isPart(value.entity) {
                        coordinator.floorMiniature.zoom(multiplier: ratio)
                        return
                    }
                    guard coordinator.phase == .inspectingMiniature, isTurntable(value.entity) else { return }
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

    /// The 3D sandbox turntable (mapping) or one of its parts.
    private func isTurntable(_ entity: Entity) -> Bool {
        var e: Entity? = entity
        while let current = e {
            if current === coordinator.workspaceRenderer.turntablePivot { return true }
            e = current.parent
        }
        return false
    }
}
