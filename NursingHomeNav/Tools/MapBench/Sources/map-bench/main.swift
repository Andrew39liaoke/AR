import Foundation
import NursingHomeNavCore
import simd

// Usage:
//   swift run --package-path Tools/MapBench map-bench <mapDir> [outDir] [--inherited-from <oldManifest.json>] [--write-deduped] [--dump-nav <file>]
// <mapDir> is a copied `SavedMaps/<UUID>` folder. Writes `<outDir>/<UUID>_bench.usdz` and
// `<outDir>/<UUID>_metrics.json`, and prints a human-readable report.
// `--inherited-from` replays the resume-scan de-duplication: chunks listed in that older manifest are
// treated as inherited, all others as freshly scanned. `--write-deduped` additionally writes the
// de-duplicated bundle to `<outDir>/SavedMaps/<UUID>/` (copy it back into the app's Documents/SavedMaps).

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

// Offline route check on a NavMesh exported from the device (Documents/NavMeshDebug/<mapID>.json):
//   map-bench --route <navdbg.json> <out.json> <x,z> <x,z> [<x,z> ...]
// Routes from the first point to each of the others with NavMeshPathfinder and writes them as JSON.
if CommandLine.arguments.count >= 5, CommandLine.arguments[1] == "--route" {
    let args = Array(CommandLine.arguments.dropFirst(2))
    let json = try JSONSerialization.jsonObject(with: Data(contentsOf: URL(fileURLWithPath: args[0]))) as! [String: Any]
    let flat = (json["vertices"] as! [NSNumber]).map(\.floatValue)
    let vertices = stride(from: 0, to: flat.count, by: 3).map { SIMD3(flat[$0], flat[$0 + 1], flat[$0 + 2]) }
    let polygons = (json["polygons"] as! [[NSNumber]]).map { $0.map(\.intValue) }
    let floors = (json["floorElevations"] as? [NSNumber])?.map(\.floatValue) ?? []
    let region = NavMeshWalkableRegion(vertices: vertices, polygonIndices: polygons, floorElevations: floors)
    let floorY = floors.first ?? 0
    let points = args.dropFirst(2).map { s -> SIMD3<Float> in
        let c = s.split(separator: ",").compactMap { Float($0) }
        return SIMD3(c[0], floorY, c[1])
    }
    let finder = NavMeshPathfinder(region: region)
    var routes: [[String: Any]] = []
    for goal in points.dropFirst() {
        let start = points[0]
        let t0 = Date()
        let path = finder.findPath(from: start, to: goal)
        let ms = Date().timeIntervalSince(t0) * 1000
        let length = path.map { p in zip(p, p.dropFirst()).reduce(Float(0)) { $0 + simd_distance($1.0, $1.1) } } ?? 0
        print(String(format: "(%.1f, %.1f) -> (%.1f, %.1f): %@  %.1f m, %d pts, %.1f ms", start.x, start.z, goal.x, goal.z,
                     path == nil ? "NO PATH" : "ok", length, path?.count ?? 0, ms))
        var markerRows: [[String: Any]] = []
        if let path {
            let route = PathPostProcessor().process(rawPoints: path)
            let maneuvers = RouteManeuverBuilder().maneuvers(for: route)
            let markers = RouteWaypointPlanner().markers(for: route, maneuvers: maneuvers)
            print("   turns: " + maneuvers.map { String(format: "%@@%.1f", $0.kind.rawValue, $0.distanceFromStart) }.joined(separator: " "))
            print("   markers: " + markers.map { m -> String in
                let tag = m.turnKind.map { "T(\($0.rawValue))" } ?? (m.role == .afterTurn ? "after" : (m.role == .beforeTurn ? "before" : (m.role == .straight ? "S" : "step")))
                return String(format: "%@@%.1f", tag, m.distanceFromStart)
            }.joined(separator: " "))
            markerRows = markers.map { m -> [String: Any] in
                let role: String
                switch m.role {
                case .turn(let kind): role = "turn:\(kind.rawValue)"
                case .beforeTurn: role = "beforeTurn"
                case .afterTurn: role = "afterTurn"
                case .beforeStep: role = "beforeStep"
                case .straight: role = "straight"
                }
                return ["x": m.position.x, "z": m.position.z, "turn": m.turnKind != nil, "after": m.role == .afterTurn,
                        "role": role, "distance": m.distanceFromStart]
            }
        }
        routes.append([
            "start": [start.x, start.z], "goal": [goal.x, goal.z],
            "path": (path ?? []).map { [$0.x, $0.y, $0.z] },
            "markers": markerRows
        ])
    }
    let out = try JSONSerialization.data(withJSONObject: ["routes": routes], options: [.prettyPrinted])
    try out.write(to: URL(fileURLWithPath: args[1]))
    exit(0)
}

var positional: [String] = []
var inheritedManifestPath: String?
var writeDeduped = false
var dumpNavPath: String?
var argIndex = 1
while argIndex < CommandLine.arguments.count {
    let arg = CommandLine.arguments[argIndex]
    switch arg {
    case "--inherited-from":
        argIndex += 1
        inheritedManifestPath = argIndex < CommandLine.arguments.count ? CommandLine.arguments[argIndex] : nil
    case "--write-deduped":
        writeDeduped = true
    case "--dump-nav":
        argIndex += 1
        dumpNavPath = argIndex < CommandLine.arguments.count ? CommandLine.arguments[argIndex] : nil
    default:
        positional.append(arg)
    }
    argIndex += 1
}
guard !positional.isEmpty else {
    print("usage: map-bench <mapDir> [outDir] [--inherited-from <oldManifest.json>] [--write-deduped]")
    exit(2)
}
let mapDir = URL(fileURLWithPath: positional[0])
let outDir = URL(fileURLWithPath: positional.count >= 2 ? positional[1] : mapDir.path)
try FileManager.default.createDirectory(at: outDir, withIntermediateDirectories: true)

let loaded = try BuildingMapStore.load(directory: mapDir)
let manifest = loaded.manifest
let trajectory = manifest.walkedTrajectory
var chunks = loaded.chunks
var dedupSummary: [String: Any] = [:]
if let inheritedManifestPath {
    let decoder = JSONDecoder()
    decoder.dateDecodingStrategy = .iso8601
    let oldData = try Data(contentsOf: URL(fileURLWithPath: inheritedManifestPath))
    let oldIDs: Set<UUID>
    if let old = try? decoder.decode(BuildingMapManifest.self, from: oldData) {
        oldIDs = Set(old.chunkTable.map(\.chunkID))
    } else {
        // Fall back to a loose parse so date-format differences do not block the replay.
        let json = try JSONSerialization.jsonObject(with: oldData) as? [String: Any]
        let table = json?["chunkTable"] as? [[String: Any]] ?? []
        oldIDs = Set(table.compactMap { ($0["chunkID"] as? String).flatMap(UUID.init(uuidString:)) })
    }
    let inherited = chunks.filter { oldIDs.contains($0.id) }
    let fresh = chunks.filter { !oldIDs.contains($0.id) }
    let td = CFAbsoluteTimeGetCurrent()
    let result = ResumeScanDeduplicator().deduplicate(inherited: inherited, fresh: fresh)
    let dedupMs = Int((CFAbsoluteTimeGetCurrent() - td) * 1000)
    chunks = result.chunks
    dedupSummary = [
        "inheritedChunks": inherited.count, "freshChunks": fresh.count,
        "removedInheritedFaces": result.removedInheritedFaces, "removedInheritedChunks": result.removedInheritedChunks,
        "keptInheritedFaces": result.keptInheritedFaces, "freshFaces": result.freshFaces, "dedupMs": dedupMs
    ]
    print("dedup: inherited \(inherited.count) chunks / fresh \(fresh.count) chunks; removed \(result.removedInheritedFaces) inherited faces (\(result.removedInheritedChunks) whole chunks), kept \(result.keptInheritedFaces) + \(result.freshFaces) fresh; \(dedupMs) ms")
    if writeDeduped {
        let store = BuildingMapStore(baseDirectory: outDir)
        try store.save(manifest: manifest, chunks: chunks, planes: loaded.planes)
        print("deduped bundle -> \(store.mapDirectory(for: manifest.mapID).path)")
    }
}
let rawTriangles = chunks.reduce(0) { $0 + $1.faceCount }

let t0 = CFAbsoluteTimeGetCurrent()
let cleaned = MeshCleaner().clean(
    chunks: chunks,
    planes: loaded.planes,
    walkedTrajectory: trajectory,
    rooms: manifest.rooms
)
let cleanMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000

// Scanned-floor footprint from RAW mesh (upward floor/none faces near a floor), 0.25m cells dilated 0.5m.
let cell: Float = 0.25
var scanned = Set<GridKey>()
for chunk in chunks {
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
if let dumpNavPath {
    // Raw NavMesh input: UInt32 vertexCount, UInt32 indexCount, Float32 xyz..., UInt32 indices...
    var data = Data()
    func put<T>(_ v: T) { withUnsafeBytes(of: v) { data.append(contentsOf: $0) } }
    put(UInt32(nav.vertices.count)); put(UInt32(nav.triangleIndices.count))
    for v in nav.vertices { put(v.x); put(v.y); put(v.z) }
    for i in nav.triangleIndices { put(i) }
    try data.write(to: URL(fileURLWithPath: dumpNavPath))
    print("nav input dumped -> \(dumpNavPath)")
}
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
    "chunks": chunks.count,
    "resumeDedup": dedupSummary,
    "rawTriangles": rawTriangles,
    "planes": loaded.planes.count,
    // Real plane shapes (schema 4+): how many planes carry one, their size, and rectangle vs real area.
    "planeShapes": [
        "withMesh": loaded.planes.filter(\.hasMesh).count,
        "meshVertices": loaded.planes.reduce(0) { $0 + ($1.meshXZ?.count ?? 0) / 2 },
        "meshTriangles": loaded.planes.reduce(0) { $0 + ($1.meshIndices?.count ?? 0) / 3 },
        "rectangleArea": loaded.planes.filter(\.hasMesh).reduce(Float(0)) { $0 + $1.area },
        "meshArea": loaded.planes.reduce(Float(0)) { $0 + ($1.meshArea ?? 0) },
        "planesJsonKB": ((try? FileManager.default.attributesOfItem(atPath: mapDir.appendingPathComponent("planes.json").path)[.size] as? Int) ?? 0) / 1024
    ] as [String: Any],
    "trajectoryPoints": trajectory.count,
    "cleanMs": Int(cleanMs),
    "floors": cleaned.floors.map { ["label": $0.label, "baseY": $0.baseElevationY, "area": $0.estimatedArea] },
    "rejectedFloorClusters": cleaned.rejectedFloorClusters,
    "planeHoleFillArea": cleaned.planeHoleFillArea,
    "widenedDoorwaySegments": cleaned.widenedDoorwaySegments,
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
print("raw: \(chunks.count) chunks, \(rawTriangles) tris, \(loaded.planes.count) planes, \(trajectory.count) trajectory pts; clean \(Int(cleanMs)) ms")
print("floors: " + cleaned.floors.map { String(format: "%@ y=%.3f area=%.0fm²", $0.label, $0.baseElevationY, $0.estimatedArea) }.joined(separator: ", ")
      + "  (rejected spurious clusters: \(cleaned.rejectedFloorClusters))")
print("widened doorway segments: \(cleaned.widenedDoorwaySegments)")
print(String(format: "plane hole fill: %.1f m²   unused plane-rectangle area: %.0f m²", cleaned.planeHoleFillArea, cleaned.discardedPlaneOverreachArea))
print(String(format: "nav: %d tris, upward %.0f m², upward OUTSIDE scanned footprint %.1f m²", nav.triangleCount, navUpwardArea, navOutsideArea))
print("visual: \(cleaned.optimizedVisualTriangleCount) tris \(layerStats); steep floor tris: \(steepFloorTris)/\(visualFloorTris)")
print(String(format: "walkable samples: %d (outside footprint: %d), y range [%.3f, %.3f]", cleaned.walkableSamples.count, samplesOutside, sampleYs.min() ?? 0, sampleYs.max() ?? 0))
print("trajectory: \(trajNoScan) pts without scanned floor within 0.5m; jumps: \(jumps.isEmpty ? "none" : jumps.joined(separator: "; ")); head height recorded: \(!headYs.isEmpty)")
print(String(format: "bounds y [%.2f, %.2f]; usdz %.2f MB -> %@", cleaned.boundsMin.y, cleaned.boundsMax.y, Double(usdzBytes) / 1_048_576, usdzURL.path))
