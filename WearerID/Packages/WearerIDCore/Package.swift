// swift-tools-version: 6.0
import PackageDescription

/// 佩戴者识别的纯 Swift 核心：数据模型、特征提取、匹配与判定。
/// 不依赖 ARKit / RealityKit，可在 macOS 上 `swift test`。
let package = Package(
    name: "WearerIDCore",
    platforms: [
        .macOS(.v15),
        .visionOS(.v2)
    ],
    products: [
        .library(name: "WearerIDCore", targets: ["WearerIDCore"])
    ],
    targets: [
        .target(
            name: "WearerIDCore",
            swiftSettings: [.swiftLanguageMode(.v6)]
        ),
        .testTarget(
            name: "WearerIDCoreTests",
            dependencies: ["WearerIDCore"],
            swiftSettings: [.swiftLanguageMode(.v6)]
        )
    ]
)
