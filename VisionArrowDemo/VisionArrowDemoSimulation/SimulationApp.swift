#if targetEnvironment(simulator)
import QuartzCore
import RealityKit
import SwiftUI

enum AppWindow {
    static let mainID = "main"
    static let mainValue = "routeSelection"
}

@main
@MainActor
struct VisionArrowDemoSimulationApp: App {
    @StateObject private var route: RouteModel
    @StateObject private var tracking: SimulatorTrackingService

    init() {
        let tracking = SimulatorTrackingService()
        var configuration = NavigationConfiguration()
        configuration.minimumWaypointSpacing = 0.65
        configuration.waypointHeightTolerance = 0.42
        configuration.offRouteHeightTolerance = 0.65
        let layoutConfiguration = configuration
        _tracking = StateObject(wrappedValue: tracking)
        _route = StateObject(wrappedValue: RouteModel(tracking: tracking, configuration: configuration) {
            [weak tracking] layout, current, next, position, clearance, navigating, rejoinDistance in
            tracking?.stairLayout(layout, current: current, next: next, device: position, clearance: clearance,
                                  navigating: navigating, rejoinDistance: rejoinDistance, configuration: layoutConfiguration) ?? layout
        })
    }

    var body: some SwiftUI.Scene {
        WindowGroup(id: AppWindow.mainID, for: String.self) { _ in
            ControlWindow(route: route)
                .safeAreaInset(edge: .bottom, spacing: 0) {
                    SimulationControls(route: route, tracking: tracking)
                        .padding(16)
                        .background(.regularMaterial)
                }
        } defaultValue: {
            AppWindow.mainValue
        }
        .defaultSize(width: 670, height: 720)

        ImmersiveSpace(id: "navigation") {
            SimulationImmersiveView(route: route, tracking: tracking)
        }
        .immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}

@MainActor
private final class SimulationEntities {
    let world = Entity()
    let head = AnchorEntity(.head)
    let course = Entity()
    let renderer = RouteRenderer()

    func updateView(from tracking: SimulatorTrackingService) {
        if let transform = tracking.courseWorldTransform {
            if course.parent !== world { world.addChild(course) }
            course.transform.matrix = transform
        } else {
            if course.parent !== head { head.addChild(course) }
            course.transform.matrix = tracking.courseHeadTransform
        }
    }
}

@MainActor
private struct SimulationImmersiveView: View {
    @ObservedObject var route: RouteModel
    @ObservedObject var tracking: SimulatorTrackingService
    @Environment(\.openWindow) private var openWindow
    @State private var entities = SimulationEntities()

    var body: some View {
        RealityView { content, attachments in
            entities.course.addChild(tracking.scene.makeEntity())
            entities.course.addChild(entities.renderer.root)
            if let controls = attachments.entity(for: "controls") {
                controls.position = [0.22, -0.22, -0.55]
                entities.head.addChild(controls)
            }
            content.add(entities.head)
            content.add(entities.world)
            entities.updateView(from: tracking)
        } update: { _, _ in
            let _ = route.renderTick
            entities.renderer.sync(with: route)
        } attachments: {
            Attachment(id: "controls") {
                VStack(spacing: 4) {
                    MarkerPanel(route: route)
                    if let cue = tracking.stairCue(for: route) {
                        SimulationStairCueView(cue: cue, tracking: tracking)
                    }
                }
            }
        }
        .task {
            await route.startTracking()
            while !Task.isCancelled {
                tracking.update(at: CACurrentMediaTime())
                entities.updateView(from: tracking)
                do { try await Task.sleep(for: .milliseconds(33)) } catch { return }
            }
        }
        .task(id: route.panelActionWindowRequestID) {
            guard let token = route.panelActionWindowRequestID else { return }
            route.panelActionWindowRequested(token)
            openWindow(id: AppWindow.mainID, value: AppWindow.mainValue)
            do { try await Task.sleep(for: .seconds(3)) } catch { return }
            route.checkPanelActionPresentation(token)
        }
        .onAppear { route.isImmersivePresented = true }
        .onChange(of: route.routeID) { _, _ in tracking.stopWalk() }
        .onDisappear {
            route.isImmersivePresented = false
            Task { await route.stopTracking() }
        }
    }
}

@MainActor
private struct SimulationStairCueView: View {
    let cue: SimulatorStairCue
    let tracking: SimulatorTrackingService
    @StateObject private var direction = PanelDirection()

    var body: some View {
        HStack(spacing: 6) {
            Image(systemName: "arrow.up")
                .rotationEffect(.degrees(direction.angle ?? 0))
                .opacity(direction.angle == nil ? 0 : 1)
                .accessibilityHidden(true)
            Text(cue.message)
        }
        .font(.caption.bold())
        .padding(8)
        .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 6))
        .task(id: cue.point) {
            let target = DirectionTarget(key: .init(kind: .destination, segment: 0, epoch: 0),
                                         point: cue.point, distance: 0)
            while !Task.isCancelled {
                direction.update(pose: tracking.sample().pose, target: target)
                do { try await Task.sleep(for: .milliseconds(33)) } catch { return }
            }
        }
    }
}
#endif
