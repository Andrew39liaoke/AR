import Foundation
import NursingHomeNavCore
import simd

// Usage:
//   swift run --package-path Tools/MapBench map-bench <mapDir> [outDir]
// <mapDir> is a copied `SavedMaps/<UUID>` folder. Writes `<outDir>/<UUID>_bench.usdz` and
// `<outDir>/<UUID>_metrics.json`, and prints a human-readable report.

struct GridKey: Hashable {
    let x: Int
    let z: Int
    init(_ p: SIMD3<Float>, cell: Float) {
        x = Int((p.x / cell).rounded(.down))
        z = Int((p.z / cell).rounded(.down))
    }
    init(x: Int, z: Int) {
        self.x = x
        self.z = z
    }
}

let args = CommandLine.arguments
guard args.count >= 2 else {
    print("usage: map-bench <mapDir> [outDir]")
    exit(2)
}
let mapDir = URL(fileURLWithPath: args[1])
let outDir = URL(fileURLWithPath: args.count >= 3 ? args[2] : mapDir.path)
try FileManager.default.createDirectory(at: outDir, withIntermediateDirectories: true)

let loaded = try BuildingMapStore.load(directory: mapDir)
let manifest = loaded.manifest
let trajectory = manifest.walkedTrajectory
let rawTriangles = loaded.chunks.reduce(0) { $0 + $1.faceCount }

let t0 = CFAbsoluteTimeGetCurrent()
let cleaned = MeshCleaner().clean(
    chunks: loaded.chunks,
    planes: loaded.planes,
    walkedTrajectory: trajectory,
    rooms: manifest.rooms
)
let cleanMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000

// Scanned-floor footprint from RAW mesh (upward floor/none faces near a floor), 0.25m cells dilated 0.5m.
let cell: Float = 0.25
var scanned = Set<GridKey>()
for chunk in loaded.chunks {
    for f in 0..<chunk.faceCount {
        let cls = f < chunk.faceClassifications.count ? chunk.faceClassifications[f] : 0
        guard cls == SemanticSurfaceClass.floor.rawValue || cls == SemanticSurfaceClass.none.rawValue else { continue }
        let a = chunk.vertices[Int(chunk.triangleIndices[f * 3])]
        let b = chunk.vertices[Int(chunk.triangleIndices[f * 3 + 1])]
        let c = chunk.vertices[Int(chunk.triangleIndices[f * 3 + 2])]
        let n = simd_cross(b - a, c - a)
        let len = simd_length(n)
        guard len > 1e-6, n.y / len >= 0.85 else { continue }
        let centroid = (a + b + c) / 3
        guard cleaned.floors.contains(where: { abs($0.baseElevationY - centroid.y) <= 0.45 }) else { continue }
        scanned.insert(GridKey(centroid, cell: cell))
    }
}
var footprint = Set<GridKey>()
for k in scanned {
    for dx in -2...2 {
        for dz in -2...2 where dx * dx + dz * dz <= 4 {
            footprint.insert(GridKey(x: k.x + dx, z: k.z + dz))
        }
    }
}

// Upward NavMesh input area outside the scanned footprint (phantom walkable floor).
let nav = cleaned.navMeshBuffers
var navUpwardArea: Float = 0
var navOutsideArea: Float = 0
for t in 0..<nav.triangleCount {
    let a = nav.vertices[Int(nav.triangleIndices[t * 3])]
    let b = nav.vertices[Int(nav.triangleIndices[t * 3 + 1])]
    let c = nav.vertices[Int(nav.triangleIndices[t * 3 + 2])]
    let n = simd_cross(b - a, c - a)
    let len = simd_length(n)
    guard len > 1e-6, n.y / len >= 0.85 else { continue }
    let area = len * 0.5
    navUpwardArea += area
    if !footprint.contains(GridKey((a + b + c) / 3, cell: cell)) {
        navOutsideArea += area
    }
}

// Visual floor quality: steep ("cliff") triangles inside the floor layer.
var steepFloorTris = 0
var visualFloorTris = 0
if let floor = cleaned.layeredMeshes[.floor] {
    visualFloorTris = floor.triangleCount
    for t in 0..<floor.triangleCount {
        let a = floor.vertices[Int(floor.triangleIndices[t * 3])]
        let b = floor.vertices[Int(floor.triangleIndices[t * 3 + 1])]
        let c = floor.vertices[Int(floor.triangleIndices[t * 3 + 2])]
        let n = simd_cross(b - a, c - a)
        let len = simd_length(n)
        if len > 1e-6 && abs(n.y / len) < 0.7 { steepFloorTris += 1 }
    }
}

// Walkable samples sanity: outside footprint / far from floor height.
let samplesOutside = cleaned.walkableSamples.filter { !footprint.contains(GridKey($0.position, cell: cell)) }.count
let sampleYs = cleaned.walkableSamples.map(\.position.y)

// Trajectory diagnostics.
var jumps: [String] = []
for i in 1..<max(1, trajectory.count) {
    let p0 = trajectory[i - 1], p1 = trajectory[i]
    let d = simd_distance(SIMD2(p0.positionInMap.x, p0.positionInMap.z), SIMD2(p1.positionInMap.x, p1.positionInMap.z))
    if d > 1.5 {
        var line = String(format: "#%d→#%d %.2fm", i - 1, i, d)
        if let ta = p0.capturedAt, let tb = p1.capturedAt { line += String(format: " in %.2fs", tb - ta) }
        jumps.append(line)
    }
}
let headYs = trajectory.compactMap(\.headYInMap)
@MainActor func hasScannedFloorNear(_ p: SIMD3<Float>) -> Bool {
    let k = GridKey(p, cell: cell)
    for dx in -2...2 {
        for dz in -2...2 where scanned.contains(GridKey(x: k.x + dx, z: k.z + dz)) {
            return true
        }
    }
    return false
}
let trajNoScan = trajectory.filter { !hasScannedFloorNear($0.positionInMap) }.count

// Export.
let stem = manifest.mapID.uuidString
let usdzURL = outDir.appendingPathComponent("\(stem)_bench.usdz")
try MapModelExporter().exportUSDZ(
    mapName: "\(manifest.displayName) (bench)",
    cleaned: cleaned,
    pois: manifest.pois,
    includeCeiling: false,
    to: usdzURL
)
let usdzBytes = (try FileManager.default.attributesOfItem(atPath: usdzURL.path)[.size] as? NSNumber)?.intValue ?? 0

var layerStats: [String: Int] = [:]
for layer in MapVisualLayer.allCases {
    if let m = cleaned.layeredMeshes[layer] { layerStats[layer.usdPrimName] = m.triangleCount }
}

let metrics: [String: Any] = [
    "map": manifest.displayName,
    "chunks": loaded.chunks.count,
    "rawTriangles": rawTriangles,
    "planes": loaded.planes.count,
    "trajectoryPoints": trajectory.count,
    "cleanMs": Int(cleanMs),
    "floors": cleaned.floors.map { ["label": $0.label, "baseY": $0.baseElevationY, "area": $0.estimatedArea] },
    "rejectedFloorClusters": cleaned.rejectedFloorClusters,
    "planeHoleFillArea": cleaned.planeHoleFillArea,
    "unusedPlaneRectangleArea": cleaned.discardedPlaneOverreachArea,
    "navTriangles": nav.triangleCount,
    "navUpwardArea": navUpwardArea,
    "navUpwardAreaOutsideScannedFootprint": navOutsideArea,
    "visualTriangles": cleaned.optimizedVisualTriangleCount,
    "visualLayerTriangles": layerStats,
    "visualFloorSteepTriangles": steepFloorTris,
    "walkableSamples": cleaned.walkableSamples.count,
    "walkableSamplesOutsideFootprint": samplesOutside,
    "walkableSampleYRange": [sampleYs.min() ?? 0, sampleYs.max() ?? 0],
    "trajectoryPointsWithoutScannedFloorWithin0.5m": trajNoScan,
    "trajectoryJumps": jumps,
    "trajectoryHasHeadHeight": !headYs.isEmpty,
    "boundsMin": [cleaned.boundsMin.x, cleaned.boundsMin.y, cleaned.boundsMin.z],
    "boundsMax": [cleaned.boundsMax.x, cleaned.boundsMax.y, cleaned.boundsMax.z],
    "usdzMB": Double(usdzBytes) / 1_048_576
]
let json = try JSONSerialization.data(withJSONObject: metrics, options: [.prettyPrinted, .sortedKeys])
try json.write(to: outDir.appendingPathComponent("\(stem)_metrics.json"))

print("== \(manifest.displayName) ==")
print("raw: \(loaded.chunks.count) chunks, \(rawTriangles) tris, \(loaded.planes.count) planes, \(trajectory.count) trajectory pts; clean \(Int(cleanMs)) ms")
print("floors: " + cleaned.floors.map { String(format: "%@ y=%.3f area=%.0fm²", $0.label, $0.baseElevationY, $0.estimatedArea) }.joined(separator: ", ")
      + "  (rejected spurious clusters: \(cleaned.rejectedFloorClusters))")
print(String(format: "plane hole fill: %.1f m²   unused plane-rectangle area: %.0f m²", cleaned.planeHoleFillArea, cleaned.discardedPlaneOverreachArea))
print(String(format: "nav: %d tris, upward %.0f m², upward OUTSIDE scanned footprint %.1f m²", nav.triangleCount, navUpwardArea, navOutsideArea))
print("visual: \(cleaned.optimizedVisualTriangleCount) tris \(layerStats); steep floor tris: \(steepFloorTris)/\(visualFloorTris)")
print(String(format: "walkable samples: %d (outside footprint: %d), y range [%.3f, %.3f]", cleaned.walkableSamples.count, samplesOutside, sampleYs.min() ?? 0, sampleYs.max() ?? 0))
print("trajectory: \(trajNoScan) pts without scanned floor within 0.5m; jumps: \(jumps.isEmpty ? "none" : jumps.joined(separator: "; ")); head height recorded: \(!headYs.isEmpty)")
print(String(format: "bounds y [%.2f, %.2f]; usdz %.2f MB -> %@", cleaned.boundsMin.y, cleaned.boundsMax.y, Double(usdzBytes) / 1_048_576, usdzURL.path))
