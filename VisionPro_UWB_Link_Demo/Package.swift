// swift-tools-version: 6.0
import PackageDescription

// macOS tests share the exact protocol and NWConnection client used by visionOS.
let package = Package(
    name: "UWBLinkCore",
    platforms: [.macOS(.v13), .visionOS(.v2)],
    products: [.library(name: "UWBLinkCore", targets: ["UWBLinkCore"])],
    targets: [
        .target(name: "UWBLinkCore", path: "visionOS",
                exclude: ["UWBLinkDemoView.swift", "UWBLinkStandaloneApp.swift"]),
        .testTarget(name: "UWBLinkCoreTests", dependencies: ["UWBLinkCore"], path: "tests/swift")
    ]
)
