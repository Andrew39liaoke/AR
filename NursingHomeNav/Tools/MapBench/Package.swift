// swift-tools-version: 6.0
import PackageDescription

/// Offline regression benchmark: runs the current `MeshCleaner` + `MapModelExporter` on a real map
/// bundle copied off the Vision Pro (`SavedMaps/<UUID>/manifest.json + geometry.bin + planes.json`).
/// Not part of the Xcode app project.
let package = Package(
    name: "MapBench",
    platforms: [.macOS(.v15)],
    dependencies: [
        .package(path: "../../Packages/NursingHomeNavCore")
    ],
    targets: [
        .executableTarget(
            name: "map-bench",
            dependencies: [.product(name: "NursingHomeNavCore", package: "NursingHomeNavCore")],
            swiftSettings: [.swiftLanguageMode(.v6)]
        )
    ]
)
