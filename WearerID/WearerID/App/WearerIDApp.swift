import SwiftUI

@main
struct WearerIDApp: App {
    @State private var model = AppModel()

    var body: some Scene {
        WindowGroup {
            MainWindowView(model: model)
        }
        .defaultSize(width: 560, height: 680)

        ImmersiveSpace(id: AppModel.captureSpaceID) {
            CaptureImmersiveView(model: model)
        }
        .immersionStyle(selection: .constant(.mixed), in: .mixed)
    }
}
