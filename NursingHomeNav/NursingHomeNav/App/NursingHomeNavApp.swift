import SwiftUI

@main
struct NursingHomeNavApp: App {
    @State private var coordinator = AppCoordinator()

    var body: some Scene {
        WindowGroup {
            ControlPanelView(coordinator: coordinator)
        }
        .defaultSize(width: 660, height: 780)

        ImmersiveSpace(id: "NavigationSpace") {
            NavigationImmersiveView(coordinator: coordinator)
        }
        .immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}
