import SwiftUI

@main
struct UWBLinkStandaloneApp: App {
    init() {
        // Apply this requested address once to existing installations too.
        // Subsequent launches keep any address edited by the user.
        let defaults = UserDefaults.standard
        let updateKey = "uwb.gateway.defaultHostApplied.10.73.225.234"
        if !defaults.bool(forKey: updateKey) {
            defaults.set("10.73.225.234", forKey: "uwb.gateway.host")
            defaults.set(true, forKey: updateKey)
        }
    }

    var body: some Scene {
        WindowGroup { UWBLinkDemoView() }
            .defaultSize(width: 900, height: 760)
    }
}
