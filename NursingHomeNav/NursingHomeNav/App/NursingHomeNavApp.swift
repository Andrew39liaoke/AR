import Foundation
import SwiftUI

@main
struct NursingHomeNavApp: App {
    static let mainWindowID = "main"
    @State private var coordinator = AppCoordinator()

    init() {
        // When stdout is a pipe (e.g. `devicectl device process launch --console`) it is block-buffered, so
        // the few diagnostic `print`s never reached the captured log. Flush every line instead.
        setvbuf(stdout, nil, _IOLBF, 0)
    }

    var body: some Scene {
        WindowGroup(id: Self.mainWindowID) {
            ControlPanelView(coordinator: coordinator)
                .onAppear { coordinator.isMainWindowOpen = true }
                .onDisappear { coordinator.isMainWindowOpen = false }
        }
        .defaultSize(width: 660, height: 780)

        ImmersiveSpace(id: "NavigationSpace") {
            NavigationImmersiveView(coordinator: coordinator)
        }
        .immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}
