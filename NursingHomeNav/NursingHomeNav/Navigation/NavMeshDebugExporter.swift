import Foundation
import NursingHomeNavCore
import simd

/// Writes the baked NavMesh and its island classification to
/// `Documents/NavMeshDebug/<mapID>.json` so it can be pulled off the device
/// (`xcrun devicectl device copy from --domain-type appDataContainer ...`) and inspected offline.
/// The NavMesh can only be baked on visionOS, so this is the only way to see it on a Mac.
enum NavMeshDebugExporter {
    private struct Snapshot: Encodable {
        struct Island: Encodable {
            let id: Int
            let kind: String
            let area: Float
            let meanY: Float
            let heightAboveFloor: Float?
            let trajectorySupport: Int
        }

        let mapID: String
        let exportedAt: Date
        let bakeMilliseconds: Double
        let floorElevations: [Float]
        let mainIslandID: Int?
        let mainIslandIDs: [Int]
        let isMainSupportedByTrajectory: Bool
        /// Flattened x, y, z triples.
        let vertices: [Float]
        let polygons: [[Int]]
        let polygonIslands: [Int]
        let islands: [Island]
    }

    private struct RouteSnapshot: Encodable {
        let mapID: String
        let exportedAt: Date
        let target: String
        let start: [Float]
        let goal: [Float]
        let path: [[Float]]
        /// Column-major 4x4 map → world transform at the time the route was computed.
        let worldFromMap: [Float]
    }

    /// Writes the last computed route to `Documents/NavMeshDebug/<mapID>_route.json` (map coordinates),
    /// so a route that looks wrong on the device can be checked against the NavMesh offline.
    static func exportRoute(mapID: UUID, target: String, start: SIMD3<Float>, goal: SIMD3<Float>, path: [SIMD3<Float>], worldFromMap: simd_float4x4) {
        let snapshot = RouteSnapshot(
            mapID: mapID.uuidString,
            exportedAt: Date(),
            target: target,
            start: [start.x, start.y, start.z],
            goal: [goal.x, goal.y, goal.z],
            path: path.map { [$0.x, $0.y, $0.z] },
            worldFromMap: worldFromMap.flatColumnMajorArray
        )
        Task.detached(priority: .utility) {
            do {
                let dir = directory()
                try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                let encoder = JSONEncoder()
                encoder.dateEncodingStrategy = .iso8601
                try encoder.encode(snapshot).write(to: dir.appendingPathComponent("\(mapID.uuidString)_route.json"), options: .atomic)
            } catch {
                // Diagnostics only.
            }
        }
    }

    struct AlignmentSnapshot: Encodable {
        struct Anchor: Encodable {
            let id: String
            let kind: String
            /// Saved mapFromAnchor (column-major).
            let mapFromAnchor: [Float]
            /// Live world pose when tracked (column-major), else nil.
            let worldFromAnchor: [Float]?
        }
        let exportedAt: Date
        let reason: String
        let phase: String
        let mode: String
        let headInWorld: [Float]
        /// Full device pose (column-major) so heading can be checked offline.
        let worldFromDevice: [Float]?
        /// Mapped floor height in world under the head (≈ 0 when the alignment is right).
        let floorHeightInWorld: Float?
        /// Head height above the floor / stairs under it, and which height check failed
        /// ("floor": alignment wrong, "head": user at a height the map does not know, "none").
        let headAboveFloor: Float?
        let failedCheck: String?
        let onStairs: Bool?
        let worldFromMapInUse: [Float]
        let fittedWorldFromMap: [Float]?
        let nearestAnchorID: String?
        let trackedAnchorCount: Int
        let anchors: [Anchor]
    }

    /// Rolling alignment snapshots → `Documents/NavMeshDebug/<mapID>_align.json` (to diagnose a 1:1 overlay
    /// that does not match the room: are the re-localized WorldAnchors consistent with each other?).
    static func exportAlignment(mapID: UUID, snapshots: [AlignmentSnapshot]) {
        Task.detached(priority: .utility) {
            do {
                let dir = directory()
                try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                let encoder = JSONEncoder()
                encoder.dateEncodingStrategy = .iso8601
                try encoder.encode(snapshots).write(to: dir.appendingPathComponent("\(mapID.uuidString)_align.json"), options: .atomic)
            } catch {
                // Diagnostics only.
            }
        }
    }

    /// Timing of one map save, stage by stage.
    struct SaveTiming: Codable, Sendable {
        struct Stage: Codable, Sendable {
            let name: String
            let milliseconds: Double
        }

        let savedAt: Date
        let wasResuming: Bool
        let chunkCount: Int
        let rawTriangleCount: Int
        let trajectoryPointCount: Int
        let stages: [Stage]
        let totalMilliseconds: Double
    }

    /// Appends a save timing to `Documents/NavMeshDebug/<mapID>_save_timing.json` (newest last, last 20 kept),
    /// so save performance can be read off the device without a console attached.
    static func exportSaveTiming(mapID: UUID, timing: SaveTiming) {
        Task.detached(priority: .utility) {
            let url = directory().appendingPathComponent("\(mapID.uuidString)_save_timing.json")
            let decoder = JSONDecoder()
            decoder.dateDecodingStrategy = .iso8601
            var history = (try? Data(contentsOf: url)).flatMap { try? decoder.decode([SaveTiming].self, from: $0) } ?? []
            history.append(timing)
            history = Array(history.suffix(20))
            do {
                try FileManager.default.createDirectory(at: directory(), withIntermediateDirectories: true)
                let encoder = JSONEncoder()
                encoder.dateEncodingStrategy = .iso8601
                encoder.outputFormatting = [.prettyPrinted]
                try encoder.encode(history).write(to: url, options: .atomic)
            } catch {
                // Diagnostics only.
            }
        }
    }

    static func directory() -> URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("NavMeshDebug", isDirectory: true)
    }

    /// Encodes and writes off the main actor; failures are ignored (diagnostics only).
    static func export(
        region: NavMeshWalkableRegion,
        mapID: UUID,
        floorElevations: [Float],
        bakeMilliseconds: Double
    ) {
        Task.detached(priority: .utility) {
            let snapshot = Snapshot(
                mapID: mapID.uuidString,
                exportedAt: Date(),
                bakeMilliseconds: bakeMilliseconds,
                floorElevations: floorElevations,
                mainIslandID: region.mainIslandID,
                mainIslandIDs: region.mainIslandIDs,
                isMainSupportedByTrajectory: region.isMainSupportedByTrajectory,
                vertices: region.vertices.flatMap { [$0.x, $0.y, $0.z] },
                polygons: region.polygons.map(\.indices),
                polygonIslands: region.polygons.map(\.island),
                islands: region.islands.map {
                    Snapshot.Island(
                        id: $0.id,
                        kind: { switch $0.kind {
                        case .main: return "main"
                        case .disconnectedFloor: return "disconnectedFloor"
                        case .elevated: return "elevated"
                        } }($0),
                        area: $0.area,
                        meanY: $0.meanY,
                        heightAboveFloor: $0.heightAboveFloor,
                        trajectorySupport: $0.trajectorySupport
                    )
                }
            )
            do {
                let dir = directory()
                try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                let encoder = JSONEncoder()
                encoder.dateEncodingStrategy = .iso8601
                let data = try encoder.encode(snapshot)
                try data.write(to: dir.appendingPathComponent("\(mapID.uuidString).json"), options: .atomic)
            } catch {
                // Diagnostics only.
            }
        }
    }
}
