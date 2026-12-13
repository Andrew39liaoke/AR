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
//   map-bench --route <navdbg.json> <out.json> [--manifest <manifest.json>] <x,z | x,y,z> <x,z | x,y,z> [...]
// Routes from the first point to each of the others with NavMeshPathfinder and writes them as JSON.
// `--manifest` adds the map's walked trajectory (one main island per floor) and its floor connections
// (stairs); points given as x,z sit on the first floor.
if CommandLine.arguments.count >= 5, CommandLine.arguments[1] == "--route" {
    var args = Array(CommandLine.arguments.dropFirst(2))
    var routeManifest: BuildingMapManifest?
    var routePlanes: [CapturedFloorPlane] = []
    // `--replay <navlog.json>`: feeds the run log's trace to the S2 step counter of each staircase on the route
    // (head height as logged, or foot height + 1.5 m in logs from before it was recorded) and prints how the count
    // moves; then the log's prompt timeline (speech and HUD changes), if it has one.
    var replayTrace: [[String: Any]] = []
    var replayPrompts: [[String: Any]] = []
    var replayTaps: [[String: Any]] = []
    if let i = args.firstIndex(of: "--replay"), i + 1 < args.count {
        let log = try JSONSerialization.jsonObject(with: Data(contentsOf: URL(fileURLWithPath: args[i + 1]))) as! [String: Any]
        replayTrace = log["trace"] as? [[String: Any]] ?? []
        replayPrompts = log["prompts"] as? [[String: Any]] ?? []
        replayTaps = log["miniatureTaps"] as? [[String: Any]] ?? []
        args.removeSubrange(i...(i + 1))
    }
    if let i = args.firstIndex(of: "--manifest"), i + 1 < args.count {
        let manifestURL = URL(fileURLWithPath: args[i + 1])
        routeManifest = try BuildingMapStore.decodeManifest(Data(contentsOf: manifestURL))
        let planesURL = manifestURL.deletingLastPathComponent().appendingPathComponent("planes.json")
        let planeDecoder = JSONDecoder()
        planeDecoder.dateDecodingStrategy = .iso8601
        routePlanes = (try? planeDecoder.decode([CapturedFloorPlane].self, from: Data(contentsOf: planesURL))) ?? []
        args.removeSubrange(i...(i + 1))
    }
    let json = try JSONSerialization.jsonObject(with: Data(contentsOf: URL(fileURLWithPath: args[0]))) as! [String: Any]
    let flat = (json["vertices"] as! [NSNumber]).map(\.floatValue)
    let vertices = stride(from: 0, to: flat.count, by: 3).map { SIMD3(flat[$0], flat[$0 + 1], flat[$0 + 2]) }
    let polygons = (json["polygons"] as! [[NSNumber]]).map { $0.map(\.intValue) }
    let floors = (json["floorElevations"] as? [NSNumber])?.map(\.floatValue) ?? []
    let region = NavMeshWalkableRegion(
        vertices: vertices, polygonIndices: polygons, floorElevations: floors,
        trajectory: routeManifest?.walkedTrajectory.map(\.positionInMap) ?? []
    )
    let floorY = floors.min() ?? 0
    let points = args.dropFirst(2).map { s -> SIMD3<Float> in
        let c = s.split(separator: ",").compactMap { Float($0) }
        return c.count >= 3 ? SIMD3(c[0], c[1], c[2]) : SIMD3(c[0], floorY, c[1])
    }
    if let floors = routeManifest?.floors, let model = StackedFloorModel(region: region, floors: floors) {
        // 2.4: the stacked floor miniature built from this navigation mesh.
        print(String(format: "miniature: scale %.4f (1 m → %.1f mm), ", model.scale, model.scale * 1000)
              + model.storeys.map { String(format: "%@ %.0f m² y %.2f, %d tris", $0.label, $0.area, $0.modelY, $0.indices.count / 3) }.joined(separator: "; "))
    }
    let finder = NavMeshPathfinder(region: region, connections: routeManifest?.floorConnections ?? [])
    print("main islands \(region.mainIslandIDs), floor connections \(routeManifest?.floorConnections?.count ?? 0) (bridging \(finder.bridgeCount))")
    var routes: [[String: Any]] = []
    for (routeIndex, goal) in points.dropFirst().enumerated() {
        let start = points[0]
        let t0 = Date()
        let planned = finder.findRoute(from: start, to: goal)
        let path = planned?.points
        let ms = Date().timeIntervalSince(t0) * 1000
        let length = path.map { p in zip(p, p.dropFirst()).reduce(Float(0)) { $0 + simd_distance($1.0, $1.1) } } ?? 0
        print(String(format: "(%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f): %@  %.1f m, %d pts, %.1f ms", start.x, start.y, start.z, goal.x, goal.y, goal.z,
                     path == nil ? "NO PATH" : "ok", length, path?.count ?? 0, ms))
        for change in planned?.floorChanges ?? [] {
            print("   floor \(change.fromFloorID) → \(change.toFloorID) by \(change.kind.rawValue), route points \(change.startIndex)…\(change.endIndex)")
        }
        var markerRows: [[String: Any]] = []
        var chevronRows: [[String: Any]] = []
        if let path {
            let route = PathPostProcessor().process(rawPoints: path)
            let maneuvers = RouteManeuverBuilder().maneuvers(for: route)
            let stairPlan = StairGuidePlanner().plan(route: route, planes: routePlanes)
            chevronRows = stairPlan.chevrons.map {
                ["distance": $0.distanceFromStart, "position": [$0.position.x, $0.position.y, $0.position.z],
                 "direction": [$0.direction.x, $0.direction.z], "kind": $0.kind.rawValue]
            }
            // Same rule as NavigationGuideRenderer: on stairs only landing turns keep their beacon.
            let markers = RouteWaypointPlanner().markers(for: route, maneuvers: maneuvers).filter {
                !stairPlan.covers($0.distanceFromStart) || ($0.turnKind != nil && stairPlan.landing(at: $0.distanceFromStart) != nil)
            }
            for m in markers {
                if let landing = stairPlan.landing(at: m.distanceFromStart), stairPlan.covers(m.distanceFromStart) {
                    print(String(format: "   landing beacon %@ @%.1f m on landing y %.2f (%.1f…%.1f m)", m.turnKind?.rawValue ?? "", m.distanceFromStart,
                                 landing.y, landing.range.lowerBound, landing.range.upperBound))
                }
            }
            for stretch in stairPlan.stretches {
                let on = stairPlan.chevrons.filter { stretch.contains($0.distanceFromStart) }
                print(String(format: "   stairs %.1f…%.1f m: %d chevrons (%d on treads, %d landing / floor / fallback)", stretch.lowerBound, stretch.upperBound,
                             on.count, on.filter(\.onTread).count, on.filter { !$0.onTread }.count))
                print("     " + on.map { String(format: "%@%@%.2f", $0.caution ? "!" : "", $0.onTread ? ($0.kind == .filledTread ? "+" : "") : "*", $0.position.y) }.joined(separator: " "))
                if let profile = stairPlan.profiles.first(where: { $0.stretch == stretch }) {
                    print(String(format: "   profile: %@, %d flights, median riser %@, width %@", profile.ascending ? "up" : "down", profile.flightCount,
                                 profile.medianRiser.map { String(format: "%.3f", $0) } ?? "-", profile.width.map { String(format: "%.2f", $0) } ?? "-"))
                    for f in 0..<profile.flightCount {
                        let risers = profile.risers.filter { $0.flight == f }
                        print("     flight \(f + 1): " + risers.map { r in
                            (r.isMeasured ? String(format: "%.3f", r.height) : "?") + (r.irregular ? (r.isShort ? "(矮)" : "(高)") : "")
                        }.joined(separator: " "))
                    }
                    print("     treads w×d: " + profile.treads.map { t in
                        t.width.map { String(format: "%.2f×%.2f%@", $0, t.depth ?? 0, t.isComplete ? "" : "(部分)") } ?? "插值"
                    }.joined(separator: " "))
                    print("     caution: \(profile.cautionText ?? "无")")
                    if !replayTrace.isEmpty {
                        var counter = StairStepCounter(profile: profile)
                        var last = ""
                        for p in replayTrace {
                            guard let y = (p["y"] as? NSNumber)?.floatValue, let along = (p["along"] as? NSNumber)?.floatValue,
                                  let t = (p["t"] as? NSNumber)?.doubleValue else { continue }
                            let headY = (p["headY"] as? NSNumber)?.floatValue ?? y + 1.5
                            let (status, speech) = counter.update(headY: headY, distanceAlongRoute: along)
                            let line = "\(counter.stepsTaken) \(status?.text ?? "-")" + (speech.map { " 🔊\($0)" } ?? "")
                            if line != last {
                                print(String(format: "     replay t=%5.1f along=%5.1f y=%5.2f steps=%@", t, along, y, line))
                                last = line
                            }
                        }
                        print(String(format: "     replay eye height %.2f", counter.eyeHeight))
                    }
                    print("     shape: \(profile.shapeText); landings " + profile.landingRanges.indices.map { i in
                        String(format: "%.1f…%.1f %@ → %@", profile.landingRanges[i].lowerBound, profile.landingRanges[i].upperBound,
                               profile.landingTurns[i]?.rawValue ?? "straight", profile.nextFlightText(afterLanding: i) ?? "-")
                    }.joined(separator: "; "))
                }
            }
            if !replayTrace.isEmpty, routeIndex == 0 {
                // What the current rules would say on that walk (companion wording aside). Durations: 0.27 s a
                // character + 0.2 s, as measured with the zh-CN voice at the app's rate.
                print("   voice now:")
                var session = NavigationSession(targetID: UUID(), targetName: "目的地", route: route, maneuvers: maneuvers, now: 0)
                var counters = stairPlan.profiles.map { StairStepCounter(profile: $0) }
                var queue = SpeechQueue()
                var endsAt: Double?
                func show(_ events: [SpeechQueue.Event], _ t: Double) {
                    for e in events {
                        switch e {
                        case .speak(let text, let cut):
                            endsAt = t + 0.2 + 0.27 * Double(text.count)
                            print(String(format: "     t=%6.2f–%6.2f %@ %@", t, endsAt!, cut ? "🔊✂" : "🔊", text))
                        case .skipped(let text): print(String(format: "     t=%6.2f 不说 %@", t, text))
                        }
                    }
                }
                let last = (replayTrace.last?["t"] as? NSNumber)?.doubleValue ?? 0
                var samples = replayTrace[...]
                for tick in 0...Int((last + 8) * 50) {
                    let t = Double(tick) / 50
                    if let e = endsAt, t >= e { endsAt = nil; show(queue.finished(now: t), t) }
                    if let d = queue.nextDeadline, t >= d { show(queue.advance(now: t), t) }
                    while let p = samples.first, let at = (p["t"] as? NSNumber)?.doubleValue, at <= t {
                        samples = samples.dropFirst()
                        guard let x = (p["x"] as? NSNumber)?.floatValue, let y = (p["y"] as? NSNumber)?.floatValue, let z = (p["z"] as? NSNumber)?.floatValue else { continue }
                        let update = session.update(userFloorPosition: SIMD3(x, y, z), now: at)
                        for a in update.announcements {
                            let text = stairPlan.profile(atOrAfter: update.distanceAlongRoute)
                                .flatMap { a.stairsText(profile: $0, along: update.distanceAlongRoute) } ?? session.spokenText(for: a)
                            show(queue.add(text, priority: a.speechPriority, now: t), t)
                        }
                        let headY = (p["headY"] as? NSNumber)?.floatValue ?? y + 1.5
                        if let i = counters.firstIndex(where: { ($0.profile.stretch.lowerBound - 3)...($0.profile.stretch.upperBound + 0.5) ~= update.distanceAlongRoute }),
                           let speech = counters[i].update(headY: headY, distanceAlongRoute: update.distanceAlongRoute).speech {
                            show(queue.add(speech, priority: .urgent, now: t), t)
                        }
                    }
                }
            }
            if !replayPrompts.isEmpty, routeIndex == 0 {
                print("   prompts (🔊 speech, ✂ cut off the previous one, ▢ HUD):")
                for p in replayPrompts {
                    let t = (p["t"] as? NSNumber)?.doubleValue ?? 0
                    let along = (p["along"] as? NSNumber)?.floatValue
                    let kind = p["kind"] as? String == "speech" ? ((p["interruptedPrevious"] as? Bool) == true ? "🔊✂" : "🔊") : "▢"
                    print(String(format: "     t=%6.1f along=%@ %@ %@", t, along.map { String(format: "%5.1f", $0) } ?? "    -", kind, p["text"] as? String ?? ""))
                }
            }
            if !replayTaps.isEmpty, routeIndex == 0 {
                print("   miniature taps (t < 0: before this run):")
                for tap in replayTaps {
                    func xyz(_ key: String) -> String {
                        guard let v = tap[key] as? [NSNumber], v.count == 3 else { return "-" }
                        return String(format: "(%.2f, %.2f, %.2f)", v[0].floatValue, v[1].floatValue, v[2].floatValue)
                    }
                    print(String(format: "     t=%6.1f %@ tapped %@ → %@ %@", (tap["t"] as? NSNumber)?.doubleValue ?? 0,
                                 tap["storey"] as? String ?? "", xyz("tapped"), xyz("result"), tap["poiName"] as? String ?? ""))
                }
            }
            print("   turns: " + maneuvers.map { String(format: "%@%@@%.1f(y %.2f)", $0.onLanding ? "landing:" : "", $0.kind.rawValue, $0.distanceFromStart, $0.position.y) }.joined(separator: " "))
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
            "markers": markerRows,
            "chevrons": chevronRows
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
var usePlaneShapes = false
var argIndex = 1
while argIndex < CommandLine.arguments.count {
    let arg = CommandLine.arguments[argIndex]
    switch arg {
    case "--inherited-from":
        argIndex += 1
        inheritedManifestPath = argIndex < CommandLine.arguments.count ? CommandLine.arguments[argIndex] : nil
    case "--write-deduped":
        writeDeduped = true
    case "--plane-shapes":
        usePlaneShapes = true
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
var cleanerConfiguration = MeshCleaner.Configuration()
cleanerConfiguration.usePlaneShapes = usePlaneShapes
let cleaned = MeshCleaner(configuration: cleanerConfiguration).clean(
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
// Stairs between floors (schema 5+ / analysed on load): not "outside the scanned floor", report them apart.
let connections = manifest.floorConnections ?? []
func isOnStairs(_ p: SIMD3<Float>) -> Bool {
    connections.contains { c in
        c.path.contains { q in simd_distance(SIMD2(p.x, p.z), SIMD2(q.x, q.z)) <= 1.0 && abs(p.y - q.y) <= 0.5 }
    }
}
var navUpwardArea: Float = 0
var navOutsideArea: Float = 0
var navStairsArea: Float = 0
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
        if isOnStairs((a + b + c) / 3) { navStairsArea += area } else { navOutsideArea += area }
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
let trajNoScan = trajectory.filter { $0.isOnStairs != true && !hasScannedFloorNear($0.positionInMap) }.count
let trajOnStairs = trajectory.filter { $0.isOnStairs == true }.count
let trajByFloor = Dictionary(grouping: trajectory.filter { $0.isOnStairs != true }, by: \.floorID).mapValues(\.count)
let anchorsByFloor = Dictionary(grouping: manifest.anchorNodes, by: \.floorID).mapValues(\.count)
// R2: the scan-time floor estimate replayed with the final planes, heights only (old rule) vs real shapes,
// against the head height minus the eye height on the stairs.
let replayEye = FloorTopology.eyeHeight(of: trajectory, floors: manifest.floors)
var scanFloorOff: [String: Int] = ["heightOnly": 0, "shape": 0, "stairsPoints": 0, "underfoot": 0]
for p in trajectory where p.isOnStairs == true {
    guard let head = p.headYInMap else { continue }
    scanFloorOff["stairsPoints", default: 0] += 1
    let truth = head - replayEye
    let old = ScanFloorEstimator.floorY(headY: head, planes: loaded.planes)
    let new = ScanFloorEstimator.floorY(headY: head, xz: SIMD2(p.positionInMap.x, p.positionInMap.z), planes: loaded.planes)
    if abs(old.floorY - truth) > 0.2 { scanFloorOff["heightOnly", default: 0] += 1 }
    if abs(new.floorY - truth) > 0.2 { scanFloorOff["shape", default: 0] += 1 }
    if new.underfoot { scanFloorOff["underfoot", default: 0] += 1 }
}
let poisByFloor = Dictionary(grouping: manifest.pois, by: \.floorID).mapValues(\.count)
func turnText(_ d: Float) -> String {
    abs(d) < 30 ? "直行" : abs(d) > 150 ? (d > 0 ? "右后转" : "左后转") : (d > 0 ? "右转" : "左转")
}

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
    // Stairs points whose replayed scan floor estimate is > 0.2 m off (R2).
    "scanFloorOffOnStairs": scanFloorOff,
    "cleanMs": Int(cleanMs),
    "floors": cleaned.floors.map { ["label": $0.label, "baseY": $0.baseElevationY, "area": $0.estimatedArea] },
    "rejectedFloorClusters": cleaned.rejectedFloorClusters,
    "planeHoleFillArea": cleaned.planeHoleFillArea,
    "widenedDoorwaySegments": cleaned.widenedDoorwaySegments,
    "unusedPlaneRectangleArea": cleaned.discardedPlaneOverreachArea,
    "navTriangles": nav.triangleCount,
    "navUpwardArea": navUpwardArea,
    "navUpwardAreaOutsideScannedFootprint": navOutsideArea,
    "navUpwardAreaOnStairs": navStairsArea,
    "floorConnections": connections.map { c -> [String: Any] in
        [
            "kind": c.kind.rawValue,
            "floors": [c.lowerFloorID, c.upperFloorID],
            "bottom": [c.bottom.x, c.bottom.y, c.bottom.z],
            "top": [c.top.x, c.top.y, c.top.z],
            "length": c.length,
            "rise": c.rise,
            "landings": c.landings.map { [$0.x, $0.y, $0.z] },
            "turnsAtLandings": c.turnsAtLandings,
            "traversals": c.traversalCount
        ]
    },
    "trajectoryOnStairs": trajOnStairs,
    "trajectoryByFloor": Dictionary(uniqueKeysWithValues: trajByFloor.map { ("\($0.key)", $0.value) }),
    "anchorsByFloor": Dictionary(uniqueKeysWithValues: anchorsByFloor.map { ("\($0.key)", $0.value) }),
    "poisByFloor": Dictionary(uniqueKeysWithValues: poisByFloor.map { ("\($0.key)", $0.value) }),
    "visualTriangles": cleaned.optimizedVisualTriangleCount,
    "visualLayerTriangles": layerStats,
    "visualFloorSteepTriangles": steepFloorTris,
    "walkableSamples": cleaned.walkableSamples.count,
    "walkableSamplesByFloor": Dictionary(grouping: cleaned.walkableSamples, by: { "\($0.floorID)" }).mapValues(\.count),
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
print(String(format: "nav: %d tris, upward %.0f m², upward OUTSIDE scanned footprint %.1f m² (+ %.1f m² on stairs)", nav.triangleCount, navUpwardArea, navOutsideArea, navStairsArea))
for c in connections {
    print(String(format: "stairs %d→%d: bottom (%.2f, %.2f) top (%.2f, %.2f), length %.1f m, rise %.2f m, %d landing(s) at y %@, turns %@, walked %d×",
                 c.lowerFloorID, c.upperFloorID, c.bottom.x, c.bottom.z, c.top.x, c.top.z, c.length, c.rise, c.landings.count,
                 c.landings.map { String(format: "%.2f", $0.y) }.joined(separator: "/"),
                 c.turnsAtLandings.map { String(format: "%@ %.0f°", turnText($0), $0) }.joined(separator: ", "), c.traversalCount))
}
print("per floor — trajectory \(trajByFloor.sorted { $0.key < $1.key }) (+\(trajOnStairs) on stairs), anchors \(anchorsByFloor.sorted { $0.key < $1.key }), POIs \(poisByFloor.sorted { $0.key < $1.key })")
print("visual: \(cleaned.optimizedVisualTriangleCount) tris \(layerStats); steep floor tris: \(steepFloorTris)/\(visualFloorTris)")
print(String(format: "walkable samples: %d (outside footprint: %d), y range [%.3f, %.3f]", cleaned.walkableSamples.count, samplesOutside, sampleYs.min() ?? 0, sampleYs.max() ?? 0))
print("trajectory: \(trajNoScan) pts without scanned floor within 0.5m; jumps: \(jumps.isEmpty ? "none" : jumps.joined(separator: "; ")); head height recorded: \(!headYs.isEmpty)")
print(String(format: "bounds y [%.2f, %.2f]; usdz %.2f MB -> %@", cleaned.boundsMin.y, cleaned.boundsMax.y, Double(usdzBytes) / 1_048_576, usdzURL.path))
