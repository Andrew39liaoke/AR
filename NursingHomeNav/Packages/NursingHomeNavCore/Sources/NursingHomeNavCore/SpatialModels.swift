import Foundation
import simd

/// Semantic surface classes aligned with ARKit `MeshAnchor.MeshClassification` raw values.
public enum SemanticSurfaceClass: UInt8, Codable, Sendable, Equatable {
    case none = 0
    case wall = 1
    case floor = 2
    case ceiling = 3
    case table = 4
    case seat = 5
    case window = 6
    case door = 7
    case stairs = 8
    case bed = 9
    case cabinet = 10
    case homeAppliance = 11
    case tv = 12
    case plant = 13

    public var isStaticObstacleClass: Bool {
        switch self {
        case .wall, .table, .seat, .bed, .cabinet, .homeAppliance, .tv, .plant:
            return true
        default:
            return false
        }
    }

    public var isFurnitureClass: Bool {
        switch self {
        case .table, .seat, .bed, .cabinet, .homeAppliance, .tv, .plant:
            return true
        default:
            return false
        }
    }
}

/// Seven semantic layers for RoomPlan-style layered 3D inspection and `.usdz` / `.obj` export,
/// cleanly separating traversable doors from translucent glass/window partitions.
public enum MapVisualLayer: String, Codable, Sendable, CaseIterable, Identifiable {
    case floor
    case wall
    case door
    case window
    case furniture
    case stairs
    case ceiling

    public var id: String { rawValue }

    public var displayTitle: String {
        switch self {
        case .floor: return "地面"
        case .wall: return "墙体"
        case .door: return "门"
        case .window: return "玻璃/窗"
        case .furniture: return "家具"
        case .stairs: return "楼梯"
        case .ceiling: return "天花板"
        }
    }

    public var usdPrimName: String {
        switch self {
        case .floor: return "Floor"
        case .wall: return "Wall"
        case .door: return "Door"
        case .window: return "Window"
        case .furniture: return "Furniture"
        case .stairs: return "Stairs"
        case .ceiling: return "Ceiling"
        }
    }

    public var defaultVisibleInInspector: Bool {
        self != .ceiling
    }

    /// RoomPlan-inspired architectural RGB palette with crisp separation between cool walls,
    /// warm-toned furniture, bright doorway accents, and subtle mist-blue glass partitions.
    public var rgbColor: SIMD3<Float> {
        switch self {
        case .floor:     return SIMD3(0.42, 0.76, 0.72) // Crisp architectural sage-teal
        case .wall:      return SIMD3(0.87, 0.91, 0.96) // Clean cool architectural white
        case .door:      return SIMD3(0.20, 0.78, 0.88) // Clear cyan doorway accent
        case .window:    return SIMD3(0.64, 0.82, 0.94) // Subtle translucent mist-blue glass
        case .furniture: return SIMD3(0.79, 0.76, 0.71) // Warm light sandstone-gray for depth separation
        case .stairs:    return SIMD3(0.98, 0.72, 0.28) // Warm amber gold
        case .ceiling:   return SIMD3(0.92, 0.93, 0.95) // Soft light gray
        }
    }

    /// Material opacity for `.usdz` / `.mtl` export (glass partitions export semi-transparent).
    public var defaultExportOpacity: Float {
        switch self {
        case .window: return 0.42
        case .ceiling: return 0.55
        default: return 1.0
        }
    }

    /// Surface roughness for `.usdz` PBR material preview.
    public var defaultExportRoughness: Float {
        switch self {
        case .window: return 0.18
        case .door: return 0.42
        default: return 0.78
        }
    }
}

/// Nursing home POI category presets for rapid on-the-fly tagging.
public enum POICategory: String, Codable, Sendable, CaseIterable, Identifiable {
    case room
    case nurseStation
    case corridor
    case activityRoom
    case dining
    case restroom
    case entrance
    case custom

    public var id: String { rawValue }

    public var displayTitle: String {
        switch self {
        case .room: return "房间"
        case .nurseStation: return "护理站"
        case .corridor: return "走廊"
        case .activityRoom: return "活动室"
        case .dining: return "餐厅"
        case .restroom: return "卫生间"
        case .entrance: return "出入口"
        case .custom: return "自定义"
        }
    }

    public var systemImage: String {
        switch self {
        case .room: return "bed.double.fill"
        case .nurseStation: return "cross.case.fill"
        case .corridor: return "arrow.left.and.right"
        case .activityRoom: return "figure.socialdance"
        case .dining: return "fork.knife"
        case .restroom: return "figure.stand"
        case .entrance: return "door.left.hand.open"
        case .custom: return "mappin.circle.fill"
        }
    }

    public var rgbColor: SIMD3<Float> {
        switch self {
        case .room:         return SIMD3(0.24, 0.64, 0.98)
        case .nurseStation: return SIMD3(0.96, 0.30, 0.34)
        case .corridor:     return SIMD3(0.20, 0.80, 0.78)
        case .activityRoom: return SIMD3(0.98, 0.66, 0.18)
        case .dining:       return SIMD3(0.32, 0.84, 0.44)
        case .restroom:     return SIMD3(0.66, 0.48, 0.98)
        case .entrance:     return SIMD3(0.96, 0.46, 0.70)
        case .custom:       return SIMD3(0.98, 0.84, 0.24)
        }
    }
}

/// Named point of interest tagged along the scan or edited later during inspection.
public struct NamedPOI: Codable, Sendable, Identifiable, Equatable {
    public let id: UUID
    public var name: String
    public var category: POICategory
    public var floorID: Int
    public var roomID: UUID?
    /// Where the place is (room centre / where it was tagged). Used for labels and pins.
    public var positionInMap: SIMD3<Float>
    public var nearestAnchorID: UUID?
    public var note: String
    public let createdAt: Date
    /// Where navigation should end (e.g. just inside the door, clear of furniture). `nil` = `positionInMap`.
    public var entrancePositionInMap: SIMD3<Float>?
    /// Shown first in the destination list.
    public var isFavorite: Bool

    /// Point that routes lead to and arrival is measured against.
    public var navigationTarget: SIMD3<Float> { entrancePositionInMap ?? positionInMap }

    public init(
        id: UUID = UUID(),
        name: String,
        category: POICategory,
        floorID: Int = 1,
        roomID: UUID? = nil,
        positionInMap: SIMD3<Float>,
        nearestAnchorID: UUID? = nil,
        note: String = "",
        createdAt: Date = Date(),
        entrancePositionInMap: SIMD3<Float>? = nil,
        isFavorite: Bool = false
    ) {
        self.id = id
        self.name = name
        self.category = category
        self.floorID = floorID
        self.roomID = roomID
        self.positionInMap = positionInMap
        self.nearestAnchorID = nearestAnchorID
        self.note = note
        self.createdAt = createdAt
        self.entrancePositionInMap = entrancePositionInMap
        self.isFavorite = isFavorite
    }

    /// Older manifests have no entrance / favourite fields.
    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        id = try c.decode(UUID.self, forKey: .id)
        name = try c.decode(String.self, forKey: .name)
        category = try c.decode(POICategory.self, forKey: .category)
        floorID = try c.decodeIfPresent(Int.self, forKey: .floorID) ?? 1
        roomID = try c.decodeIfPresent(UUID.self, forKey: .roomID)
        positionInMap = try c.decode(SIMD3<Float>.self, forKey: .positionInMap)
        nearestAnchorID = try c.decodeIfPresent(UUID.self, forKey: .nearestAnchorID)
        note = try c.decodeIfPresent(String.self, forKey: .note) ?? ""
        createdAt = try c.decodeIfPresent(Date.self, forKey: .createdAt) ?? Date()
        entrancePositionInMap = try c.decodeIfPresent(SIMD3<Float>.self, forKey: .entrancePositionInMap)
        isFavorite = try c.decodeIfPresent(Bool.self, forKey: .isFavorite) ?? false
    }
}

public extension Array where Element == NamedPOI {
    /// Destination-list order: favourites first, then by category, then by name (natural number order).
    var sortedForDestinationList: [NamedPOI] {
        let order = Dictionary(uniqueKeysWithValues: POICategory.allCases.enumerated().map { ($1, $0) })
        return sorted { a, b in
            if a.isFavorite != b.isFavorite { return a.isFavorite }
            if a.category != b.category { return (order[a.category] ?? 0) < (order[b.category] ?? 0) }
            return a.name.localizedStandardCompare(b.name) == .orderedAscending
        }
    }

    /// Names used by more than one POI (connectivity reports and voice prompts refer to POIs by name).
    var duplicateNames: Set<String> {
        var seen: Set<String> = [], dup: Set<String> = []
        for poi in self where !seen.insert(poi.name).inserted { dup.insert(poi.name) }
        return dup
    }
}

public enum AnchorKind: String, Codable, Sendable, Equatable {
    case origin
    case corridor
    case roomTransition
    case poi
    case stairBoundary
}

/// Persisted WorldAnchor entry in Map Space forming the local relocalization anchor chain.
public struct AnchorNode: Codable, Sendable, Identifiable, Equatable {
    public var id: UUID { worldAnchorID }
    public let worldAnchorID: UUID
    /// Column-major 4x4 matrix (`mapFromAnchor`) stored as 16 floats.
    public let mapFromAnchor: [Float]
    public let floorID: Int
    public let kind: AnchorKind

    public init(
        worldAnchorID: UUID,
        matrix: simd_float4x4,
        floorID: Int = 1,
        kind: AnchorKind = .corridor
    ) {
        self.worldAnchorID = worldAnchorID
        self.mapFromAnchor = matrix.flatColumnMajorArray
        self.floorID = floorID
        self.kind = kind
    }

    public init(
        worldAnchorID: UUID,
        mapFromAnchor: [Float],
        floorID: Int = 1,
        kind: AnchorKind = .corridor
    ) {
        self.worldAnchorID = worldAnchorID
        self.mapFromAnchor = mapFromAnchor
        self.floorID = floorID
        self.kind = kind
    }

    public var matrix: simd_float4x4 {
        simd_float4x4(flatColumnMajorArray: mapFromAnchor)
    }

    public var positionInMap: SIMD3<Float> {
        let m = matrix
        return SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z)
    }
}

/// Sample along the user's physically walked floor trajectory recorded during scanning.
public struct WalkedTrajectoryPoint: Codable, Sendable, Equatable {
    public let positionInMap: SIMD3<Float>
    public let floorID: Int
    public let roomID: UUID?
    /// Raw headset (eye) height in map space when this sample was taken. `nil` for maps saved before schema v3.
    /// Lets offline analysis tell real floor steps apart from vertical tracking drift.
    public let headYInMap: Float?
    /// Capture time (seconds since 1970). `nil` for older maps. Used to diagnose trajectory jumps.
    public let capturedAt: TimeInterval?
    /// Walked on stairs between two floors (set by `FloorTopology`; `nil` for maps saved before schema v5).
    /// `floorID` of such a sample is the floor nearest to the foot.
    public let isOnStairs: Bool?

    public init(
        positionInMap: SIMD3<Float>,
        floorID: Int = 1,
        roomID: UUID? = nil,
        headYInMap: Float? = nil,
        capturedAt: TimeInterval? = nil,
        isOnStairs: Bool? = nil
    ) {
        self.positionInMap = positionInMap
        self.floorID = floorID
        self.roomID = roomID
        self.headYInMap = headYInMap
        self.capturedAt = capturedAt
        self.isOnStairs = isOnStairs
    }
}

/// Summary of an ARKit `RoomAnchor` captured during scanning.
public struct SavedRoomSummary: Codable, Sendable, Identifiable, Equatable {
    public let id: UUID
    public var label: String
    public let boundsMin: SIMD3<Float>
    public let boundsMax: SIMD3<Float>

    public init(id: UUID, label: String, boundsMin: SIMD3<Float>, boundsMax: SIMD3<Float>) {
        self.id = id
        self.label = label
        self.boundsMin = boundsMin
        self.boundsMax = boundsMax
    }

    public func contains(_ point: SIMD3<Float>, margin: Float = 0.25) -> Bool {
        point.x >= boundsMin.x - margin && point.x <= boundsMax.x + margin &&
        point.y >= boundsMin.y - margin && point.y <= boundsMax.y + margin &&
        point.z >= boundsMin.z - margin && point.z <= boundsMax.z + margin
    }
}

/// A single cached mesh block captured from ARKit `SceneReconstructionProvider` in Map Space.
/// Bounds are always computed from real vertices rather than the anchor origin.
public struct CapturedMeshChunk: Codable, Sendable, Equatable, Identifiable {
    public let id: UUID
    public let vertices: [SIMD3<Float>]
    public let triangleIndices: [UInt32]
    public let faceClassifications: [UInt8]
    public let boundsMin: SIMD3<Float>
    public let boundsMax: SIMD3<Float>
    public let approximateFloorArea: Float

    public init(
        id: UUID,
        vertices: [SIMD3<Float>],
        triangleIndices: [UInt32],
        faceClassifications: [UInt8],
        approximateFloorArea: Float = 0
    ) {
        self.id = id
        self.vertices = vertices
        self.triangleIndices = triangleIndices
        self.faceClassifications = faceClassifications
        self.approximateFloorArea = approximateFloorArea

        if let first = vertices.first {
            var minV = first
            var maxV = first
            for vertex in vertices.dropFirst() {
                minV = simd_min(minV, vertex)
                maxV = simd_max(maxV, vertex)
            }
            self.boundsMin = minV
            self.boundsMax = maxV
        } else {
            self.boundsMin = .zero
            self.boundsMax = .zero
        }
    }

    public var faceCount: Int {
        triangleIndices.count / 3
    }
}

/// Horizontal plane patch captured from ARKit `PlaneDetectionProvider` in Map Space.
///
/// `worldCorners` / `width` / `depth` are the plane's bounding rectangle along its own horizontal axes (that
/// is what all algorithms use today). visionOS merges connected floor at one height into one plane, so for an
/// L- or U-shaped corridor that rectangle also covers the gaps between the wings; the real shape is kept in
/// the optional `meshXZ` / `meshIndices` triangle mesh (schema 4+, `nil` in older maps).
public struct CapturedFloorPlane: Codable, Sendable, Equatable, Identifiable {
    public let id: UUID
    public let worldCorners: [SIMD3<Float>]
    public let elevationY: Float
    public let width: Float
    public let depth: Float
    public let isStairs: Bool
    /// Real plane shape: vertex X, Z pairs (`[x0, z0, x1, z1, ...]`, same space as `worldCorners`, mm-rounded);
    /// the height of every vertex is `elevationY` (planes are flat to ≤ 0.2 m).
    public let meshXZ: [Float]?
    /// Triangle list into `meshXZ` vertices (3 indices per triangle).
    public let meshIndices: [UInt32]?
    /// Summed triangle area of the real shape in m² (`nil` without a mesh).
    public let meshArea: Float?

    public init(
        id: UUID,
        worldCorners: [SIMD3<Float>],
        elevationY: Float,
        width: Float,
        depth: Float,
        isStairs: Bool = false,
        meshXZ: [Float]? = nil,
        meshIndices: [UInt32]? = nil,
        meshArea: Float? = nil
    ) {
        self.id = id
        self.worldCorners = worldCorners
        self.elevationY = elevationY
        self.width = width
        self.depth = depth
        self.isStairs = isStairs
        self.meshXZ = meshXZ
        self.meshIndices = meshIndices
        self.meshArea = meshArea
    }

    /// Bounding-rectangle area (what the algorithms use today; larger than `meshArea` for non-rectangular floor).
    public var area: Float {
        max(0, width * depth)
    }

    /// True when the real shape is stored.
    public var hasMesh: Bool {
        guard let meshXZ, let meshIndices else { return false }
        return meshXZ.count >= 6 && meshIndices.count >= 3
    }

    /// Builds the shape fields from vertex X, Z pairs and triangle indices: X/Z rounded to millimetres
    /// (smaller JSON, far below LiDAR noise), triangles with out-of-range indices dropped, area summed.
    public static func shape(xz: [SIMD2<Float>], indices: [UInt32]) -> (meshXZ: [Float], meshIndices: [UInt32], meshArea: Float)? {
        guard xz.count >= 3, indices.count >= 3 else { return nil }
        var flat: [Float] = []
        flat.reserveCapacity(xz.count * 2)
        for p in xz {
            flat.append((p.x * 1000).rounded() / 1000)
            flat.append((p.y * 1000).rounded() / 1000)
        }
        var kept: [UInt32] = []
        kept.reserveCapacity(indices.count)
        var area: Float = 0
        var t = 0
        while t + 2 < indices.count {
            let a = Int(indices[t]), b = Int(indices[t + 1]), c = Int(indices[t + 2])
            t += 3
            guard a < xz.count, b < xz.count, c < xz.count else { continue }
            let ab = xz[b] - xz[a], ac = xz[c] - xz[a]
            area += abs(ab.x * ac.y - ab.y * ac.x) * 0.5
            kept.append(contentsOf: [UInt32(a), UInt32(b), UInt32(c)])
        }
        guard !kept.isEmpty else { return nil }
        return (flat, kept, area)
    }

    /// Whether the real shape covers this X, Z point (`nil` without a stored shape: the bounding rectangle
    /// would say yes for the gaps of an L-shaped floor, so callers fall back to their old rule).
    public func containsXZ(_ point: SIMD2<Float>) -> Bool? {
        guard hasMesh, let meshXZ, let meshIndices else { return nil }
        // Cheap reject: the corners' axis-aligned box contains the whole shape.
        if !worldCorners.isEmpty {
            var lo = SIMD2<Float>(repeating: .greatestFiniteMagnitude), hi = -lo
            for c in worldCorners {
                lo = simd_min(lo, SIMD2(c.x, c.z))
                hi = simd_max(hi, SIMD2(c.x, c.z))
            }
            if point.x < lo.x - 0.01 || point.y < lo.y - 0.01 || point.x > hi.x + 0.01 || point.y > hi.y + 0.01 { return false }
        }
        let vertexCount = meshXZ.count / 2
        func v(_ i: UInt32) -> SIMD2<Float>? {
            let k = Int(i)
            return k < vertexCount ? SIMD2(meshXZ[2 * k], meshXZ[2 * k + 1]) : nil
        }
        func side(_ p: SIMD2<Float>, _ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float {
            (p.x - b.x) * (a.y - b.y) - (a.x - b.x) * (p.y - b.y)
        }
        var t = 0
        while t + 2 < meshIndices.count {
            defer { t += 3 }
            guard let a = v(meshIndices[t]), let b = v(meshIndices[t + 1]), let c = v(meshIndices[t + 2]) else { continue }
            let d1 = side(point, a, b), d2 = side(point, b, c), d3 = side(point, c, a)
            let hasNegative = d1 < 0 || d2 < 0 || d3 < 0
            let hasPositive = d1 > 0 || d2 > 0 || d3 > 0
            if !(hasNegative && hasPositive) { return true }
        }
        return false
    }

    /// Same plane expressed in another frame (e.g. world → map). `transform` must be rigid with a vertical
    /// rotation axis (true for `mapFromWorld`), so the plane stays horizontal and its area is unchanged.
    public func transformed(by transform: simd_float4x4) -> CapturedFloorPlane {
        func apply(_ p: SIMD3<Float>) -> SIMD3<Float> {
            let q = transform * SIMD4(p, 1)
            return SIMD3(q.x, q.y, q.z)
        }
        let corners = worldCorners.map(apply)
        let y = corners.isEmpty
            ? apply(SIMD3(0, elevationY, 0)).y
            : corners.reduce(Float(0)) { $0 + $1.y } / Float(corners.count)
        var mesh: [Float]?
        if let meshXZ {
            var out: [Float] = []
            out.reserveCapacity(meshXZ.count)
            var i = 0
            while i + 1 < meshXZ.count {
                let p = apply(SIMD3(meshXZ[i], elevationY, meshXZ[i + 1]))
                out.append((p.x * 1000).rounded() / 1000)
                out.append((p.z * 1000).rounded() / 1000)
                i += 2
            }
            mesh = out
        }
        return CapturedFloorPlane(
            id: id, worldCorners: corners, elevationY: y, width: width, depth: depth, isStairs: isStairs,
            meshXZ: mesh, meshIndices: meshIndices, meshArea: meshArea
        )
    }
}

/// Raw triangle buffers ready for RealityKit `NavigationMeshResource` or `OcclusionMaterial`.
public struct RawMeshBuffers: Sendable, Equatable {
    public var vertices: [SIMD3<Float>]
    public var triangleIndices: [UInt32]

    public init(vertices: [SIMD3<Float>] = [], triangleIndices: [UInt32] = []) {
        self.vertices = vertices
        self.triangleIndices = triangleIndices
    }

    public var triangleCount: Int {
        triangleIndices.count / 3
    }

    public var isEmpty: Bool {
        vertices.isEmpty || triangleIndices.count < 3
    }
}

/// Triangle buffers with area-weighted crease-preserving smooth vertex normals for 3D rendering & export.
public struct SmoothMeshBuffers: Sendable, Equatable {
    public var vertices: [SIMD3<Float>]
    public var normals: [SIMD3<Float>]
    public var triangleIndices: [UInt32]

    public init(
        vertices: [SIMD3<Float>] = [],
        normals: [SIMD3<Float>] = [],
        triangleIndices: [UInt32] = []
    ) {
        self.vertices = vertices
        self.normals = normals
        self.triangleIndices = triangleIndices
    }

    public var triangleCount: Int {
        triangleIndices.count / 3
    }

    public var isEmpty: Bool {
        vertices.isEmpty || triangleIndices.count < 3
    }
}

/// Upward-facing walkable floor triangle stored for vertical floor projection raycasts.
public struct FloorTriangle: Sendable, Equatable {
    public let a: SIMD3<Float>
    public let b: SIMD3<Float>
    public let c: SIMD3<Float>
    public let minX: Float
    public let maxX: Float
    public let minZ: Float
    public let maxZ: Float
    public let centroidY: Float

    public init(a: SIMD3<Float>, b: SIMD3<Float>, c: SIMD3<Float>) {
        self.a = a
        self.b = b
        self.c = c
        self.minX = min(a.x, min(b.x, c.x))
        self.maxX = max(a.x, max(b.x, c.x))
        self.minZ = min(a.z, min(b.z, c.z))
        self.maxZ = max(a.z, max(b.z, c.z))
        self.centroidY = (a.y + b.y + c.y) / 3.0
    }
}

/// Floor level metadata detected from floor height clustering.
public struct FloorCluster: Codable, Sendable, Identifiable, Equatable {
    public let id: Int
    public let label: String
    public let baseElevationY: Float
    public let minY: Float
    public let maxY: Float
    public let estimatedArea: Float

    public init(
        id: Int,
        label: String,
        baseElevationY: Float,
        minY: Float,
        maxY: Float,
        estimatedArea: Float
    ) {
        self.id = id
        self.label = label
        self.baseElevationY = baseElevationY
        self.minY = minY
        self.maxY = maxY
        self.estimatedArea = estimatedArea
    }
}

/// Candidate walkable floor point used for random destination sampling.
public struct WalkableSample: Codable, Sendable, Equatable {
    public let floorID: Int
    public let position: SIMD3<Float>
    public let roomID: UUID?

    public init(floorID: Int, position: SIMD3<Float>, roomID: UUID? = nil) {
        self.floorID = floorID
        self.position = position
        self.roomID = roomID
    }
}

/// Semantic path segment classification shared by path post-processing and visual rendering.
public enum PathSegmentKind: String, Codable, Sendable, Equatable {
    case flatCorridor
    case stairsUp
    case stairsDown
    case localDetour
}

/// Resampled navigation waypoint along a processed route.
public struct NavigationWaypoint: Sendable, Equatable {
    public let position: SIMD3<Float>
    public let forward: SIMD3<Float>
    public let segmentKind: PathSegmentKind
    public let distanceFromStart: Float

    public init(
        position: SIMD3<Float>,
        forward: SIMD3<Float>,
        segmentKind: PathSegmentKind,
        distanceFromStart: Float
    ) {
        self.position = position
        self.forward = forward
        self.segmentKind = segmentKind
        self.distanceFromStart = distanceFromStart
    }
}

/// Scope filter for one-tap random destination selection.
public enum RandomSelectionScope: String, Codable, Sendable, CaseIterable, Identifiable {
    case entireBuilding
    case crossFloorOnly
    case sameFloorOnly

    public var id: String { rawValue }

    public var displayTitle: String {
        switch self {
        case .entireBuilding: return "全楼随机"
        case .crossFloorOnly: return "仅跨楼层"
        case .sameFloorOnly: return "仅本层"
        }
    }
}

/// Byte offset index entry for a chunk stored inside `geometry.bin`.
public struct MeshChunkRecord: Codable, Sendable, Equatable {
    public let chunkID: UUID
    public let vertexByteOffset: Int
    public let vertexCount: Int
    public let indexByteOffset: Int
    public let indexCount: Int
    public let classificationByteOffset: Int
    public let faceCount: Int
    public let approximateFloorArea: Float

    public init(
        chunkID: UUID,
        vertexByteOffset: Int,
        vertexCount: Int,
        indexByteOffset: Int,
        indexCount: Int,
        classificationByteOffset: Int,
        faceCount: Int,
        approximateFloorArea: Float
    ) {
        self.chunkID = chunkID
        self.vertexByteOffset = vertexByteOffset
        self.vertexCount = vertexCount
        self.indexByteOffset = indexByteOffset
        self.indexCount = indexCount
        self.classificationByteOffset = classificationByteOffset
        self.faceCount = faceCount
        self.approximateFloorArea = approximateFloorArea
    }
}

/// Persistent map manifest written as `manifest.json` alongside compact `geometry.bin`.
public struct BuildingMapManifest: Codable, Sendable, Identifiable, Equatable {
    public var id: UUID { mapID }
    public let schemaVersion: Int
    public let mapID: UUID
    public var displayName: String
    public let createdAt: Date
    public var updatedAt: Date
    public var estimatedFloorArea: Float
    public var maxSpanMeters: Float
    public var boundsMin: SIMD3<Float>
    public var boundsMax: SIMD3<Float>
    public var floors: [FloorCluster]
    public var rooms: [SavedRoomSummary]
    public var anchorNodes: [AnchorNode]
    public var pois: [NamedPOI]
    public var walkedTrajectory: [WalkedTrajectoryPoint]
    public var chunkTable: [MeshChunkRecord]
    /// Stairs (later elevators) between floors, from `FloorTopology`. `nil` = not analysed yet (maps saved
    /// before schema v5); `[]` = analysed, none walked.
    public var floorConnections: [FloorConnection]?

    public init(
        // 4: planes.json may carry the real plane shape (`CapturedFloorPlane.meshXZ` / `meshIndices`).
        // 5: floors assigned to trajectory / anchors / POIs, `floorConnections`.
        schemaVersion: Int = 5,
        mapID: UUID = UUID(),
        displayName: String,
        createdAt: Date = Date(),
        updatedAt: Date = Date(),
        estimatedFloorArea: Float,
        maxSpanMeters: Float,
        boundsMin: SIMD3<Float>,
        boundsMax: SIMD3<Float>,
        floors: [FloorCluster],
        rooms: [SavedRoomSummary],
        anchorNodes: [AnchorNode],
        pois: [NamedPOI],
        walkedTrajectory: [WalkedTrajectoryPoint],
        chunkTable: [MeshChunkRecord] = [],
        floorConnections: [FloorConnection]? = nil
    ) {
        self.schemaVersion = schemaVersion
        self.mapID = mapID
        self.displayName = displayName
        self.createdAt = createdAt
        self.updatedAt = updatedAt
        self.estimatedFloorArea = estimatedFloorArea
        self.maxSpanMeters = maxSpanMeters
        self.boundsMin = boundsMin
        self.boundsMax = boundsMax
        self.floors = floors
        self.rooms = rooms
        self.anchorNodes = anchorNodes
        self.pois = pois
        self.walkedTrajectory = walkedTrajectory
        self.chunkTable = chunkTable
        self.floorConnections = floorConnections
    }
}

/// Lightweight list row metadata for the Map Library without reading `geometry.bin`.
public struct SavedMapListItem: Sendable, Identifiable, Equatable {
    public var id: UUID { mapID }
    public let mapID: UUID
    public let displayName: String
    public let createdAt: Date
    public let updatedAt: Date
    public let estimatedFloorArea: Float
    public let maxSpanMeters: Float
    public let roomCount: Int
    public let poiCount: Int
    public let anchorCount: Int
    public let chunkCount: Int

    public init(manifest: BuildingMapManifest) {
        self.mapID = manifest.mapID
        self.displayName = manifest.displayName
        self.createdAt = manifest.createdAt
        self.updatedAt = manifest.updatedAt
        self.estimatedFloorArea = manifest.estimatedFloorArea
        self.maxSpanMeters = manifest.maxSpanMeters
        self.roomCount = max(1, manifest.rooms.count)
        self.poiCount = manifest.pois.count
        self.anchorCount = manifest.anchorNodes.count
        self.chunkCount = manifest.chunkTable.count
    }
}

/// Full hydrated map bundle loaded from `BuildingMapStore`.
public struct LoadedBuildingMap: Sendable, Equatable {
    public var manifest: BuildingMapManifest
    public let chunks: [CapturedMeshChunk]
    public let planes: [CapturedFloorPlane]

    public init(manifest: BuildingMapManifest, chunks: [CapturedMeshChunk], planes: [CapturedFloorPlane]) {
        self.manifest = manifest
        self.chunks = chunks
        self.planes = planes
    }
}

/// Complete cleaned spatial bundle produced from captured scan chunks, planes, and walked trajectory.
public struct CleanedBuildingGeometry: Sendable, Equatable {
    public let floors: [FloorCluster]
    public let layeredMeshes: [MapVisualLayer: SmoothMeshBuffers]
    public let navMeshBuffers: RawMeshBuffers
    public let occlusionBuffers: RawMeshBuffers
    public let floorTriangles: [FloorTriangle]
    public let walkableSamples: [WalkableSample]
    public let totalFloorArea: Float
    public let boundsMin: SIMD3<Float>
    public let boundsMax: SIMD3<Float>
    public let maxSpanMeters: Float
    public let removedNoiseTriangles: Int
    public let rawVisualTriangleCount: Int
    public let optimizedVisualTriangleCount: Int
    public let optimizedVisualVertexCount: Int
    public let reclassifiedStairsTriangles: Int
    public let reclassifiedWindowTriangles: Int
    public let removedFarOutlierTriangles: Int
    /// Area (m²) of hole patches filled from PlaneDetection floor planes inside the scanned floor footprint.
    public let planeHoleFillArea: Float
    /// Area (m²) of PlaneDetection floor rectangles discarded because they reached beyond the scanned floor.
    public let discardedPlaneOverreachArea: Float
    /// Spurious elevation clusters (tiny / no walked support, e.g. ceiling-mounted fixtures) rejected as floors.
    public let rejectedFloorClusters: Int
    /// Walked path segments squeezing through a door / narrow gap whose cleared corridor was widened.
    public let widenedDoorwaySegments: Int

    public init(
        floors: [FloorCluster],
        layeredMeshes: [MapVisualLayer: SmoothMeshBuffers] = [:],
        navMeshBuffers: RawMeshBuffers,
        occlusionBuffers: RawMeshBuffers,
        floorTriangles: [FloorTriangle],
        walkableSamples: [WalkableSample],
        totalFloorArea: Float,
        boundsMin: SIMD3<Float> = .zero,
        boundsMax: SIMD3<Float> = .zero,
        maxSpanMeters: Float = 0,
        removedNoiseTriangles: Int = 0,
        rawVisualTriangleCount: Int = 0,
        optimizedVisualTriangleCount: Int = 0,
        optimizedVisualVertexCount: Int = 0,
        reclassifiedStairsTriangles: Int = 0,
        reclassifiedWindowTriangles: Int = 0,
        removedFarOutlierTriangles: Int = 0,
        planeHoleFillArea: Float = 0,
        discardedPlaneOverreachArea: Float = 0,
        rejectedFloorClusters: Int = 0,
        widenedDoorwaySegments: Int = 0
    ) {
        self.floors = floors
        self.layeredMeshes = layeredMeshes
        self.navMeshBuffers = navMeshBuffers
        self.occlusionBuffers = occlusionBuffers
        self.floorTriangles = floorTriangles
        self.walkableSamples = walkableSamples
        self.totalFloorArea = totalFloorArea
        self.boundsMin = boundsMin
        self.boundsMax = boundsMax
        self.maxSpanMeters = maxSpanMeters
        self.removedNoiseTriangles = removedNoiseTriangles
        self.rawVisualTriangleCount = rawVisualTriangleCount
        self.optimizedVisualTriangleCount = optimizedVisualTriangleCount
        self.optimizedVisualVertexCount = optimizedVisualVertexCount
        self.reclassifiedStairsTriangles = reclassifiedStairsTriangles
        self.reclassifiedWindowTriangles = reclassifiedWindowTriangles
        self.removedFarOutlierTriangles = removedFarOutlierTriangles
        self.planeHoleFillArea = planeHoleFillArea
        self.discardedPlaneOverreachArea = discardedPlaneOverreachArea
        self.rejectedFloorClusters = rejectedFloorClusters
        self.widenedDoorwaySegments = widenedDoorwaySegments
    }

    public var boundsCenter: SIMD3<Float> {
        (boundsMin + boundsMax) * 0.5
    }

    /// Percentage reduction in visual triangle count after decimation & deduplication (0...99).
    public var visualTriangleReductionPercent: Int {
        guard rawVisualTriangleCount > 0, optimizedVisualTriangleCount <= rawVisualTriangleCount else { return 0 }
        let ratio = 1.0 - (Double(optimizedVisualTriangleCount) / Double(rawVisualTriangleCount))
        return max(0, min(99, Int(Foundation.round(ratio * 100.0))))
    }
}

public extension SIMD3 where Scalar == Float {
    var isAllFinite: Bool {
        x.isFinite && y.isFinite && z.isFinite
    }

    func horizontalDistance(to other: SIMD3<Float>) -> Float {
        hypot(x - other.x, z - other.z)
    }
}

public extension simd_float4x4 {
    var flatColumnMajorArray: [Float] {
        [
            columns.0.x, columns.0.y, columns.0.z, columns.0.w,
            columns.1.x, columns.1.y, columns.1.z, columns.1.w,
            columns.2.x, columns.2.y, columns.2.z, columns.2.w,
            columns.3.x, columns.3.y, columns.3.z, columns.3.w
        ]
    }

    init(flatColumnMajorArray a: [Float]) {
        guard a.count == 16 else {
            self = matrix_identity_float4x4
            return
        }
        self.init(
            SIMD4(a[0], a[1], a[2], a[3]),
            SIMD4(a[4], a[5], a[6], a[7]),
            SIMD4(a[8], a[9], a[10], a[11]),
            SIMD4(a[12], a[13], a[14], a[15])
        )
    }

    var translation: SIMD3<Float> {
        SIMD3(columns.3.x, columns.3.y, columns.3.z)
    }
}
