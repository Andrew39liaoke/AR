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
        let isMainSupportedByTrajectory: Bool
        /// Flattened x, y, z triples.
        let vertices: [Float]
        let polygons: [[Int]]
        let polygonIslands: [Int]
        let islands: [Island]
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
