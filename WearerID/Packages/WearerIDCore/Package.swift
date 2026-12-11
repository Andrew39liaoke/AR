// swift-tools-version: 6.0
import PackageDescription

/// 佩戴者识别的纯 Swift 核心：数据模型、特征提取、匹配与判定、本地存储。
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
    dependencies: [
        .package(url: "https://github.com/groue/GRDB.swift.git", from: "7.12.0")
    ],
    targets: [
        .target(
            name: "WearerIDCore",
            dependencies: [.product(name: "GRDB", package: "GRDB.swift")],
            swiftSettings: [.swiftLanguageMode(.v6)]
        ),
        .testTarget(
            name: "WearerIDCoreTests",
            dependencies: ["WearerIDCore", .product(name: "GRDB", package: "GRDB.swift")],
            swiftSettings: [.swiftLanguageMode(.v6)]
        )
    ]
)
