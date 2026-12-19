import RealityKit
import SwiftUI

struct NavigationImmersiveView: View {
    let coordinator: AppCoordinator
    @Environment(\.openWindow) private var openWindow
    @Environment(\.dismissWindow) private var dismissWindow
    @State private var lastDragTranslation: CGSize = .zero
    @State private var lastMagnification: CGFloat = 1.0
    /// Drag on the floor miniature: where and when it began, where it was last, and whether it has become a real drag.
    @State private var miniatureDrag: (start: Point3D, began: Date, last: SIMD3<Float>, moving: Bool)?
    /// When a two-hand pinch last changed the miniature; one hand of it letting go is not a tap.
    @State private var lastMiniaturePinch = Date.distantPast

    @State private var headAnchor = AnchorEntity(.head)

    /// Exact head-space offset proven in VisionArrowDemo:
    /// right 22 cm, down 22 cm, forward 55 cm — comfortable bottom-right arm-reach & gaze-pinch zone.
    private let bottomRightControlsOffset = SIMD3<Float>(0.22, -0.22, -0.55)
    /// Hand movement (m) up to which a pinch or touch on the miniature still counts as a tap.
    private static let slipDistance: Float = 0.015
    /// While choosing, a touch shorter than this is a tap however far the finger slid: a quick poke slides by 3 cm
    /// or more on its way out, and means the spot it first touched.
    private static let pokeDuration: TimeInterval = 0.35

    var body: some View {
        RealityView { content, attachments in
            content.add(coordinator.workspaceRenderer.workspaceRoot)

            if let controls = attachments.entity(for: "controls") {
                controls.position = bottomRightControlsOffset
                headAnchor.addChild(controls)
                content.add(headAnchor)
            }
        } update: { _, attachments in
            // Beside the magnifier while a storey is opened, else in front of the head.
            guard let controls = attachments.entity(for: "controls") else { return }
            let besideStorey = coordinator.openStoreyLabel != nil && coordinator.phase == .inspectingRealScale
            let place: Entity = besideStorey ? coordinator.floorMiniature.controlsPlace : headAnchor
            guard controls.parent !== place else { return }
            controls.transform = Transform(translation: besideStorey ? .zero : bottomRightControlsOffset)
            place.addChild(controls)
        } attachments: {
            Attachment(id: "controls") {
                FloatingScanHUDView(coordinator: coordinator)
            }
        }
        .gesture(
            // Floor miniature while navigating: after “选择目的地”, tap any storey to pick the goal.
            SpatialTapGesture()
                .targetedToAnyEntity()
                .onEnded { value in
                    guard coordinator.floorMiniature.isPart(value.entity) else { return }
                    let point = value.convert(value.location3D, from: .local, to: coordinator.floorMiniature.panel)
                    coordinator.handleFloorMiniatureTap(on: value.entity, at: point, source: "tap")
                }
        )
        .gesture(
            DragGesture()
                .targetedToAnyEntity()
                .onChanged { value in
                    if coordinator.floorMiniature.isPart(value.entity) {
                        // Two hands zoom; they do not turn or move anything as well.
                        guard Date.now.timeIntervalSince(lastMiniaturePinch) > 0.3 else { return }
                        // Read in the panel's own frame: right is the user's right whichever way they face.
                        let panel = coordinator.floorMiniature.panel
                        let now = value.convert(value.location3D, from: .local, to: panel)
                        var drag = miniatureDrag ?? (value.startLocation3D, .now, now, false)
                        if drag.start != value.startLocation3D { drag = (value.startLocation3D, .now, now, false) }
                        let start = value.convert(value.startLocation3D, from: .local, to: panel)
                        let isPoke = coordinator.isMiniatureChoosing && Date.now.timeIntervalSince(drag.began) < Self.pokeDuration
                        if !drag.moving, !isPoke, simd_distance(now, start) > Self.slipDistance {
                            drag.moving = true
                            drag.last = now
                            coordinator.beginFloorMiniatureDrag(on: value.entity, at: start)
                        }
                        if drag.moving { coordinator.dragFloorMiniature(previous: drag.last, to: now) }
                        drag.last = now
                        miniatureDrag = drag
                        return
                    }
                    let dx = Float(value.translation.width - lastDragTranslation.width)
                    let dy = Float(value.translation.height - lastDragTranslation.height)
                    lastDragTranslation = value.translation
                    guard coordinator.phase == .inspectingMiniature, isTurntable(value.entity) else { return }
                    coordinator.rotateMiniature(deltaYaw: dx * 0.008, deltaPitch: dy * 0.006)
                }
                .onEnded { value in
                    lastDragTranslation = .zero
                    guard coordinator.floorMiniature.isPart(value.entity) else { return }
                    if miniatureDrag?.moving == true {
                        coordinator.floorMiniatureDragEnded()
                    } else if coordinator.isMiniatureChoosing {
                        // The hand slipped a little while tapping: still a tap, where it began.
                        let point = value.convert(value.startLocation3D, from: .local, to: coordinator.floorMiniature.panel)
                        coordinator.handleFloorMiniatureTap(on: value.entity, at: point, source: "tap with slip")
                    }
                    miniatureDrag = nil
                }
        )
        // At the same time as the drag: otherwise the drag, recognised first, keeps it from ever starting.
        .simultaneousGesture(
            MagnifyGesture()
                .targetedToAnyEntity()
                .onChanged { value in
                    let ratio = Float(value.magnification / max(0.01, lastMagnification))
                    lastMagnification = value.magnification
                    if coordinator.floorMiniature.isPart(value.entity) {
                        guard !coordinator.isMiniatureChoosing else { return }
                        lastMiniaturePinch = .now
                        coordinator.zoomFloorMiniature(multiplier: ratio)
                        return
                    }
                    guard coordinator.phase == .inspectingMiniature, isTurntable(value.entity) else { return }
                    coordinator.scaleMiniature(multiplier: ratio)
                }
                .onEnded { value in
                    lastMagnification = 1.0
                    if coordinator.floorMiniature.isPart(value.entity), !coordinator.isMiniatureChoosing { coordinator.floorMiniatureZoomEnded() }
                }
        )
        .task {
            await coordinator.onImmersiveSpaceOpened()
        }
        .onChange(of: coordinator.hidesMainWindow) { _, hides in
            hides ? dismissWindow(id: NursingHomeNavApp.mainWindowID) : showMainWindow()
        }
        .onChange(of: coordinator.navigationTargetID) { _, target in
            // Opened again in between (e.g. to export the test logs): out of the way once a walk starts.
            if target != nil, coordinator.hidesMainWindow { dismissWindow(id: NursingHomeNavApp.mainWindowID) }
        }
        .onDisappear {
            coordinator.onImmersiveSpaceClosed()
            showMainWindow()
        }
    }

    private func showMainWindow() {
        // `openWindow` on a window group always makes another window.
        if !coordinator.isMainWindowOpen { openWindow(id: NursingHomeNavApp.mainWindowID) }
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
