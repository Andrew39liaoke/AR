// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "NursingHomeNavCore",
    platforms: [
        .macOS(.v15),
        .visionOS(.v2)
    ],
    products: [
        .library(
            name: "NursingHomeNavCore",
            targets: ["NursingHomeNavCore"]
        )
    ],
    targets: [
        .target(
            name: "NursingHomeNavCore",
            swiftSettings: [
                .swiftLanguageMode(.v6)
            ]
        ),
        .testTarget(
            name: "NursingHomeNavCoreTests",
            dependencies: ["NursingHomeNavCore"],
            swiftSettings: [
                .swiftLanguageMode(.v6)
            ]
        )
    ]
)
