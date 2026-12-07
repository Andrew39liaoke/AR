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
                .swiftLanguageMode(.v6),
                // Mesh cleaning / resume de-duplication are tight array + simd loops that run ~30x slower
                // at -Onone (clean 7 s -> 217 s on a real map), which made saving from an Xcode Debug run
                // take minutes. Optimise this package even in Debug; the app target stays debuggable.
                .unsafeFlags(["-O"], .when(configuration: .debug))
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
