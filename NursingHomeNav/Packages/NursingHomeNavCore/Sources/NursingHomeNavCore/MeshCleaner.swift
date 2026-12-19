import Foundation
import simd

/// Cleans captured ARKit meshes and floor planes into:
/// 1) 7 architectural semantic smooth-shaded visual layers (Floor, Wall, Door, Window, Furniture, Stairs, Ceiling),
/// 2) floating debris & far-from-trajectory glass-bleed outlier removal,
/// 3) floor planarity snapping, Taubin non-shrinking smoothing, and crease-preserving indexed vertex sharing,
/// 4) trajectory-gated safe doorway carving for NavMesh buffers + occlusion buffers + walkable samples.
public struct MeshCleaner: Sendable {
    public struct Configuration: Sendable {
        public var floorNormalMinY: Float
        public var elevationBucketSize: Float
        public var minFloorSeparationY: Float
        public var obstacleClearanceRadius: Float
        public var sampleGridStep: Float
        public var minObstacleHeightAboveFloor: Float
        public var maxObstacleHeightAboveFloor: Float
        public var excludeDoorsFromNavMesh: Bool
        public var excludeCeilingFromNavMesh: Bool
        /// Connected debris islands smaller than this area (m²) floating away from floor are removed.
        public var minFloatingComponentArea: Float
        /// Crease angle threshold in degrees for area-weighted smooth vertex normal computation.
        public var smoothNormalCreaseAngleDegrees: Float
        /// Horizontal carving radius around the user's physically walked trajectory to clear pinched doorways.
        public var trajectoryCarveRadius: Float
        /// Horizontal margin around walked trajectory within which `.door` triangles are safely carved from NavMesh.
        public var doorCarveTrajectoryMargin: Float
        /// Half-width of the floor ribbon patched beneath the walked trajectory to close LiDAR doorway holes.
        public var trajectoryFloorHalfWidth: Float
        /// Where the walked path passes a door, obstacles (except glass) are cleared and floor is patched this far
        /// either side. Must exceed the NavMesh agent radius (0.28 m, rounded up to 5 × 0.06 m cells = 0.30 m)
        /// by a comfortable margin, otherwise erosion closes the doorway. 0.48 m (≈0.36 m left) was still closed
        /// on device at a real lab door, so 0.60 m keeps a ≈0.6 m wide passage.
        public var doorwayClearHalfWidth: Float
        /// Voxel size (meters) for detailed visual layers (furniture, doors, stairs); 0 disables clustering.
        public var visualDecimationVoxelSize: Float
        /// Voxel size (meters) for broad flat structural layers (floor, wall, window, ceiling); 0 falls back to `visualDecimationVoxelSize`.
        public var visualStructuralVoxelSize: Float
        /// Horizontal cutaway height above the top floor level for trimming jagged upper wall fringes (0 disables).
        public var visualTopCutHeightAboveFloor: Float
        /// Isolated stairs components smaller than this area (m²) are reclassified as furniture/floor.
        public var minStairsComponentArea: Float
        /// Connected `.door` components larger than this area (m²) are reclassified as `.window` (glass partitions).
        public var maxSingleDoorArea: Float
        /// Connected `.door` components whose lowest edge sits higher than this above floor are reclassified as `.window`.
        public var maxDoorBottomAboveFloor: Float
        /// Max vertical offset (meters) from nearest floor level before a `.floor` triangle is reclassified/discarded.
        public var floorOutlierMaxOffset: Float
        /// Band (meters) within which visual `.floor` vertices softly snap toward the flat floor elevation.
        public var floorPlanaritySnapBand: Float
        /// Blend factor (0...1) pulling visual `.floor` vertices inside `floorPlanaritySnapBand` toward flat elevation.
        public var floorPlanaritySnapFactor: Float
        /// Number of Taubin non-shrinking smoothing iterations (0 disables).
        public var taubinSmoothingIterations: Int
        /// Horizontal distance (meters) from walked trajectory beyond which small disconnected islands are treated as glass bleed.
        public var maxOutlierDistanceFromTrajectory: Float
        /// Max area (m²) for disconnected far-from-trajectory glass-bleed islands to be pruned.
        public var maxFarOutlierComponentArea: Float
        /// Elevation peaks with less upward-facing area than this (m²) are not accepted as a floor
        /// (rejects ceiling fixtures / cabinet tops that would otherwise become a phantom "2nd floor").
        public var minFloorClusterArea: Float
        /// Cell size (meters) of the local floor height field used for multi-level floors (real steps).
        public var floorHeightCellSize: Float
        /// Morphological closing radius (meters): only holes this close to scanned floor may be filled
        /// from PlaneDetection planes. Plane rectangles never extend the floor beyond the scanned footprint.
        public var planeHoleFillRadius: Float
        /// Use the planes' real shapes where stored (P1–P3, off by default while being evaluated): stairs and
        /// whole-floor planes are merged as their shape instead of their bounding rectangle, hole fills must lie
        /// inside a shape, and areas are real areas. Planes without a shape keep the rectangle either way.
        public var usePlaneShapes: Bool = false

        public init(
            floorNormalMinY: Float = 0.85,
            elevationBucketSize: Float = 0.25,
            minFloorSeparationY: Float = 2.2,
            obstacleClearanceRadius: Float = 0.35,
            sampleGridStep: Float = 0.45,
            minObstacleHeightAboveFloor: Float = 0.18,
            maxObstacleHeightAboveFloor: Float = 1.95,
            excludeDoorsFromNavMesh: Bool = true,
            excludeCeilingFromNavMesh: Bool = true,
            minFloatingComponentArea: Float = 0.04,
            smoothNormalCreaseAngleDegrees: Float = 50.0,
            trajectoryCarveRadius: Float = 0.32,
            doorCarveTrajectoryMargin: Float = 0.85,
            trajectoryFloorHalfWidth: Float = 0.25,
            doorwayClearHalfWidth: Float = 0.60,
            visualDecimationVoxelSize: Float = 0.025,
            visualStructuralVoxelSize: Float = 0.08,
            visualTopCutHeightAboveFloor: Float = 2.35,
            minStairsComponentArea: Float = 0.35,
            maxSingleDoorArea: Float = 6.5,
            maxDoorBottomAboveFloor: Float = 0.45,
            floorOutlierMaxOffset: Float = 0.18,
            floorPlanaritySnapBand: Float = 0.08,
            floorPlanaritySnapFactor: Float = 0.85,
            taubinSmoothingIterations: Int = 2,
            maxOutlierDistanceFromTrajectory: Float = 4.5,
            maxFarOutlierComponentArea: Float = 1.2,
            minFloorClusterArea: Float = 3.0,
            floorHeightCellSize: Float = 0.25,
            planeHoleFillRadius: Float = 0.6
        ) {
            self.floorNormalMinY = floorNormalMinY
            self.elevationBucketSize = elevationBucketSize
            self.minFloorSeparationY = minFloorSeparationY
            self.obstacleClearanceRadius = obstacleClearanceRadius
            self.sampleGridStep = sampleGridStep
            self.minObstacleHeightAboveFloor = minObstacleHeightAboveFloor
            self.maxObstacleHeightAboveFloor = maxObstacleHeightAboveFloor
            self.excludeDoorsFromNavMesh = excludeDoorsFromNavMesh
            self.excludeCeilingFromNavMesh = excludeCeilingFromNavMesh
            self.minFloatingComponentArea = minFloatingComponentArea
            self.smoothNormalCreaseAngleDegrees = smoothNormalCreaseAngleDegrees
            self.trajectoryCarveRadius = trajectoryCarveRadius
            self.doorCarveTrajectoryMargin = doorCarveTrajectoryMargin
            self.trajectoryFloorHalfWidth = trajectoryFloorHalfWidth
            self.doorwayClearHalfWidth = doorwayClearHalfWidth
            self.visualDecimationVoxelSize = visualDecimationVoxelSize
            self.visualStructuralVoxelSize = visualStructuralVoxelSize
            self.visualTopCutHeightAboveFloor = visualTopCutHeightAboveFloor
            self.minStairsComponentArea = minStairsComponentArea
            self.maxSingleDoorArea = maxSingleDoorArea
            self.maxDoorBottomAboveFloor = maxDoorBottomAboveFloor
            self.floorOutlierMaxOffset = floorOutlierMaxOffset
            self.floorPlanaritySnapBand = floorPlanaritySnapBand
            self.floorPlanaritySnapFactor = floorPlanaritySnapFactor
            self.taubinSmoothingIterations = taubinSmoothingIterations
            self.maxOutlierDistanceFromTrajectory = maxOutlierDistanceFromTrajectory
            self.maxFarOutlierComponentArea = maxFarOutlierComponentArea
            self.minFloorClusterArea = minFloorClusterArea
            self.floorHeightCellSize = floorHeightCellSize
            self.planeHoleFillRadius = planeHoleFillRadius
        }
    }

    public let configuration: Configuration

    public init(configuration: Configuration = .init()) {
        self.configuration = configuration
    }

    private struct ExtractedTriangle {
        let a: SIMD3<Float>
        let b: SIMD3<Float>
        let c: SIMD3<Float>
        let normal: SIMD3<Float>
        let area: Float
        let surfaceClass: SemanticSurfaceClass
        let isPlanePatch: Bool
        let isTrajectoryRibbon: Bool
        /// Plane-backed patch filling a LiDAR hole inside the scanned floor footprint (shown visually too).
        var isHoleFill: Bool = false

        var centroid: SIMD3<Float> {
            (a + b + c) / 3.0
        }

        var minY: Float {
            min(a.y, min(b.y, c.y))
        }
    }

    private struct GridCell: Hashable {
        let x: Int
        let z: Int
    }

    private struct QuantizedPointKey: Hashable {
        let x: Int
        let y: Int
        let z: Int

        init(_ p: SIMD3<Float>, scale: Float) {
            self.x = Int(Foundation.round(p.x * scale))
            self.y = Int(Foundation.round(p.y * scale))
            self.z = Int(Foundation.round(p.z * scale))
        }
    }

    public func clean(
        chunks: [CapturedMeshChunk],
        planes: [CapturedFloorPlane],
        walkedTrajectory: [WalkedTrajectoryPoint] = [],
        rooms: [SavedRoomSummary] = []
    ) -> CleanedBuildingGeometry {
        var rawTriangles: [ExtractedTriangle] = []
        rawTriangles.reserveCapacity(chunks.reduce(0) { $0 + $1.faceCount } + planes.count * 2 + walkedTrajectory.count * 2)

        for chunk in chunks {
            let faceCount = chunk.faceCount
            guard faceCount > 0 else { continue }
            for faceIdx in 0..<faceCount {
                let rawClass = faceIdx < chunk.faceClassifications.count ? chunk.faceClassifications[faceIdx] : 0
                let surfaceClass = SemanticSurfaceClass(rawValue: rawClass) ?? .none

                let i0 = Int(chunk.triangleIndices[faceIdx * 3])
                let i1 = Int(chunk.triangleIndices[faceIdx * 3 + 1])
                let i2 = Int(chunk.triangleIndices[faceIdx * 3 + 2])
                guard chunk.vertices.indices.contains(i0),
                      chunk.vertices.indices.contains(i1),
                      chunk.vertices.indices.contains(i2) else {
                    continue
                }

                let a = chunk.vertices[i0]
                let b = chunk.vertices[i1]
                let c = chunk.vertices[i2]
                guard a.isAllFinite, b.isAllFinite, c.isAllFinite else { continue }

                let cross = simd_cross(b - a, c - a)
                let doubleArea = simd_length(cross)
                guard doubleArea > 1e-5 else { continue }
                let normal = cross / doubleArea

                rawTriangles.append(
                    ExtractedTriangle(
                        a: a,
                        b: b,
                        c: c,
                        normal: normal,
                        area: doubleArea * 0.5,
                        surfaceClass: surfaceClass,
                        isPlanePatch: false,
                        isTrajectoryRibbon: false
                    )
                )
            }
        }

        // Validate horizontal PlaneDetectionProvider floor/stairs patches
        // (guards against rotated/vertical extent planes both live and in previously saved maps).
        // PlaneAnchor extents are bounding rectangles that can reach far outside the building, so
        // floor rectangles are only merged wholesale when there is (almost) no real LiDAR floor mesh;
        // otherwise they are only used to fill holes inside the scanned floor footprint (see below).
        var validPlanes: [CapturedFloorPlane] = []
        validPlanes.reserveCapacity(planes.count)
        var floorPlaneTriangles: [ExtractedTriangle] = []
        var stairsPlaneTriangles: [ExtractedTriangle] = []
        for plane in planes {
            guard isValidHorizontalPlane(plane) else { continue }
            validPlanes.append(plane)
            let corners = plane.worldCorners
            let surfaceClass: SemanticSurfaceClass = plane.isStairs ? .stairs : .floor
            let minNormalY: Float = plane.isStairs ? 0.35 : configuration.floorNormalMinY
            if configuration.usePlaneShapes, plane.hasMesh, let xz = plane.meshXZ, let indices = plane.meshIndices {
                // P1: the real shape, flat at the plane's height.
                let y = plane.elevationY
                func vertex(_ i: UInt32) -> SIMD3<Float> { SIMD3(xz[2 * Int(i)], y, xz[2 * Int(i) + 1]) }
                var t = 0
                while t + 2 < indices.count {
                    defer { t += 3 }
                    guard indices[t..<t + 3].allSatisfy({ 2 * Int($0) + 1 < xz.count }) else { continue }
                    var shapeTriangles: [ExtractedTriangle] = []
                    appendUpwardTriangle(
                        vertex(indices[t]), vertex(indices[t + 1]), vertex(indices[t + 2]),
                        surfaceClass: surfaceClass, isPlanePatch: true, isTrajectoryRibbon: false,
                        minAbsNormalY: minNormalY, into: &shapeTriangles
                    )
                    if plane.isStairs { stairsPlaneTriangles += shapeTriangles } else { floorPlaneTriangles += shapeTriangles }
                }
                continue
            }
            for (i1, i2) in [(1, 2), (2, 3)] {
                if plane.isStairs {
                    appendUpwardTriangle(
                        corners[0], corners[i1], corners[i2],
                        surfaceClass: surfaceClass, isPlanePatch: true, isTrajectoryRibbon: false,
                        minAbsNormalY: minNormalY, into: &stairsPlaneTriangles
                    )
                } else {
                    appendUpwardTriangle(
                        corners[0], corners[i1], corners[i2],
                        surfaceClass: surfaceClass, isPlanePatch: true, isTrajectoryRibbon: false,
                        minAbsNormalY: minNormalY, into: &floorPlaneTriangles
                    )
                }
            }
        }

        let meshFloorArea: Float = rawTriangles.reduce(0) { acc, tri in
            (tri.normal.y >= configuration.floorNormalMinY &&
             (tri.surfaceClass == .floor || tri.surfaceClass == .none)) ? acc + tri.area : acc
        }
        let useWholePlaneQuads = meshFloorArea < 0.5
        rawTriangles.append(contentsOf: stairsPlaneTriangles)
        var discardedPlaneOverreachArea: Float = 0
        if useWholePlaneQuads {
            rawTriangles.append(contentsOf: floorPlaneTriangles)
        }

        // Cluster floor elevations (requiring real area + walked support) before debris pruning.
        let floorCandidates = rawTriangles.filter { tri in
            tri.normal.y >= configuration.floorNormalMinY &&
            (tri.surfaceClass == .floor || tri.surfaceClass == .none || tri.isPlanePatch)
        }
        let (floors, rejectedFloorClusters) = clusterFloors(from: floorCandidates, walkedTrajectory: walkedTrajectory)
        let primaryFloorY = floors.first?.baseElevationY ?? walkedTrajectory.first?.positionInMap.y ?? 0
        // Each triangle is judged against the storey it is on (R3), not the first storey only: on the 2nd floor
        // every door sat > 2 m "above the floor" and became a window, and small flat patches became furniture.
        let levels = FloorLevels(floors: floors, fallback: primaryFloorY)

        // Prune floating LiDAR debris + far-from-trajectory glass-bleed outlier shards (P2).
        let (denoisedTriangles, removedNoiseTriangles, removedFarOutlierTriangles) = removeFloatingDebris(
            rawTriangles,
            levels: levels,
            walkedTrajectory: walkedTrajectory
        )

        // Reclassify small isolated false-positive stairs islands (< minStairsComponentArea) to furniture/floor.
        let (stairsCleanedTriangles, reclassifiedStairsTriangles) = reclassifySmallStairsIslands(
            denoisedTriangles,
            levels: levels
        )

        // Reclassify oversized glass partitions / elevated window sills mistakenly labeled `.door` into `.window` (P0).
        let (doorWindowCleanedTriangles, reclassifiedWindowTriangles) = reclassifyOversizedDoorPartitions(
            stairsCleanedTriangles,
            levels: levels
        )

        // Local floor height field: one storey may contain real steps (e.g. a lobby 18cm lower than the corridor),
        // so floor flattening / outlier tests / trajectory ribbons follow the local floor, not one global Y.
        let heightField = FloorHeightField.build(
            from: doorWindowCleanedTriangles,
            floors: floors,
            cellSize: configuration.floorHeightCellSize,
            floorNormalMinY: configuration.floorNormalMinY
        )

        // Clean floor height-band outliers (P1): move elevated floor speckles to furniture, drop underground reflections.
        var workingTriangles = cleanFloorHeightOutliers(
            doorWindowCleanedTriangles,
            floors: floors,
            heightField: heightField
        )

        // Re-ground the walked trajectory onto the local floor (recorded Y is one global floor estimate).
        let groundedTrajectory: [WalkedTrajectoryPoint] = walkedTrajectory.map { point in
            let p = point.positionInMap
            let localY = localFloorY(at: p, floors: floors, heightField: heightField)
            guard abs(localY - p.y) <= 0.45 else { return point }
            return WalkedTrajectoryPoint(
                positionInMap: SIMD3(p.x, localY, p.z),
                floorID: point.floorID,
                roomID: point.roomID,
                headYInMap: point.headYInMap,
                capturedAt: point.capturedAt,
                isOnStairs: point.isOnStairs
            )
        }

        // Fill LiDAR holes inside the scanned floor footprint from PlaneDetection planes (never beyond it).
        var planeHoleFillArea: Float = 0
        if !useWholePlaneQuads {
            let floorOnlyPlanes = validPlanes.filter { !$0.isStairs }
            let fills = buildPlaneHoleFills(
                planes: floorOnlyPlanes,
                floorSource: workingTriangles,
                trajectory: groundedTrajectory,
                floors: floors,
                heightField: { floor in
                    // The shared field keeps one height per X, Z cell, so where storeys overlap it may hold
                    // the other storey's. One storey: it is already that storey's own.
                    floors.count == 1 ? heightField : FloorHeightField.build(
                        from: doorWindowCleanedTriangles,
                        floors: [floor],
                        cellSize: configuration.floorHeightCellSize,
                        floorNormalMinY: configuration.floorNormalMinY
                    )
                }
            )
            workingTriangles.append(contentsOf: fills)
            planeHoleFillArea = fills.reduce(0) { $0 + $1.area }
            let totalPlaneArea = floorPlaneTriangles.reduce(Float(0)) { $0 + $1.area }
            discardedPlaneOverreachArea = max(0, totalPlaneArea - planeHoleFillArea)
        }

        // Append subtle floor ribbon beneath walked trajectory so doorway thresholds never sever the floor.
        let trajectorySegments = markDoorwaySegments(
            buildTrajectorySegments(from: groundedTrajectory),
            triangles: workingTriangles
        )
        for seg in trajectorySegments {
            appendTrajectoryFloorRibbon(
                from: seg.start,
                to: seg.end,
                halfWidth: seg.isDoorway ? configuration.doorwayClearHalfWidth : configuration.trajectoryFloorHalfWidth,
                into: &workingTriangles
            )
        }
        // Per-face proximity tests below only look at segments bucketed near the face (same result as
        // scanning all segments, which was O(faces × segments) and ~65% of the whole clean).
        let segmentGrid = TrajectorySegmentGrid(
            segments: trajectorySegments,
            reach: max(
                configuration.trajectoryCarveRadius,
                configuration.doorwayClearHalfWidth,
                configuration.doorCarveTrajectoryMargin
            )
        )

        // Partition into 7 semantic visual layers + NavMesh buffers + Occlusion buffers + FloorTriangles.
        var layerBuckets: [MapVisualLayer: [ExtractedTriangle]] = [:]
        var navVertices: [SIMD3<Float>] = []
        var navIndices: [UInt32] = []
        var occVertices: [SIMD3<Float>] = []
        var occIndices: [UInt32] = []
        var floorTriangles: [FloorTriangle] = []
        var totalFloorArea: Float = 0
        var rawVisualTriangleCount = 0

        let primaryMaxY = floors.map(\.baseElevationY).max() ?? primaryFloorY
        let navCeilingCutoffY = primaryMaxY + 2.35
        let visualTopCutY: Float? = (configuration.visualTopCutHeightAboveFloor > 0 && !floors.isEmpty)
            ? (primaryMaxY + configuration.visualTopCutHeightAboveFloor)
            : nil

        // Only emit coarse PlaneDetection rectangles into the visual `.floor` layer when
        // real LiDAR floor meshes are absent/sparse (< 0.5 m²), so visual miniatures and
        // `.usdz` exports keep crisp wall-hugging floor contours while NavMesh still gets
        // validated horizontal plane hole-filling.
        let realScannedFloorArea: Float = workingTriangles.reduce(0) { acc, tri in
            guard !tri.isPlanePatch, !tri.isTrajectoryRibbon else { return acc }
            let layer = visualLayer(for: tri, levels: levels)
            return (layer == .floor && tri.normal.y >= configuration.floorNormalMinY) ? (acc + tri.area) : acc
        }
        let includePlanePatchesInVisual = (realScannedFloorArea < 0.5)

        for tri in workingTriangles {
            let layer = visualLayer(for: tri, levels: levels)

            // Exclude synthetic trajectory ribbon (and coarse plane bounding boxes when real floor exists)
            // from visual layers so 3D miniatures and exported USDZ stay crisp and wall-bounded.
            if !tri.isTrajectoryRibbon && (!tri.isPlanePatch || tri.isHoleFill || includePlanePatchesInVisual) {
                rawVisualTriangleCount += 1
                if let topCutY = visualTopCutY, layer != .ceiling && layer != .stairs {
                    let clipped = clipTriangleBelowMaxY(tri, maxY: topCutY)
                    if !clipped.isEmpty {
                        layerBuckets[layer, default: []].append(contentsOf: clipped)
                    }
                } else {
                    layerBuckets[layer, default: []].append(tri)
                }
            }

            // Build occlusion geometry (walls + floors + stairs; avoid protruding coarse plane quads).
            let includeInOcclusion = !tri.isTrajectoryRibbon &&
                (!tri.isPlanePatch || tri.isHoleFill || includePlanePatchesInVisual) &&
                (layer == .wall || layer == .floor || layer == .stairs)
            if includeInOcclusion {
                let occBase = UInt32(occVertices.count)
                occVertices.append(tri.a)
                occVertices.append(tri.b)
                occVertices.append(tri.c)
                occIndices.append(occBase)
                occIndices.append(occBase + 1)
                occIndices.append(occBase + 2)
            }

            // Build NavMesh geometry:
            // - Exclude ceilings
            // - P0 Safe door carving: when walked trajectory is present, ONLY carve `.door` faces
            //   the user actually walked near (<= doorCarveTrajectoryMargin), keeping un-traversed
            //   glass partitions & closed doors as solid obstacles.
            let shouldExcludeDoor: Bool
            if configuration.excludeDoorsFromNavMesh && tri.surfaceClass == .door {
                if trajectorySegments.isEmpty {
                    shouldExcludeDoor = true
                } else {
                    shouldExcludeDoor = isNearWalkedTrajectory(
                        tri,
                        segments: trajectorySegments,
                        grid: segmentGrid,
                        horizontalRadius: configuration.doorCarveTrajectoryMargin
                    )
                }
            } else {
                shouldExcludeDoor = false
            }

            let skipForNav: Bool
            if configuration.excludeCeilingFromNavMesh && (layer == .ceiling || (!floors.isEmpty && tri.centroid.y > navCeilingCutoffY && layer != .stairs)) {
                skipForNav = true
            } else if shouldExcludeDoor {
                skipForNav = true
            } else if layer != .stairs && !tri.isTrajectoryRibbon && !tri.isPlanePatch &&
                        isCarvedByWalkedTrajectory(
                            tri,
                            segments: trajectorySegments,
                            grid: segmentGrid,
                            // Floor-layer faces are only obstacles when clearly above the walked floor
                            // (door-head / closer junk at 1.5–1.85 m, shelf tops); real steps stay.
                            minHeightAboveWalkedFloor: layer == .floor ? 0.35 : 0.12
                        ) {
                skipForNav = true
            } else {
                skipForNav = false
            }

            if !skipForNav {
                let navBase = UInt32(navVertices.count)
                if layer == .floor && !tri.isPlanePatch && !tri.isTrajectoryRibbon {
                    // Flatten raw LiDAR floor ripples (deterministic per position -> no cracks) so the
                    // NavMesh slope limit can be strict without shredding the walkable floor.
                    navVertices.append(snapFloorPoint(tri.a, floors: floors, heightField: heightField))
                    navVertices.append(snapFloorPoint(tri.b, floors: floors, heightField: heightField))
                    navVertices.append(snapFloorPoint(tri.c, floors: floors, heightField: heightField))
                } else {
                    navVertices.append(tri.a)
                    navVertices.append(tri.b)
                    navVertices.append(tri.c)
                }
                navIndices.append(navBase)
                navIndices.append(navBase + 1)
                navIndices.append(navBase + 2)
            }

            if tri.normal.y >= configuration.floorNormalMinY &&
                (layer == .floor || layer == .stairs || tri.isTrajectoryRibbon) {
                floorTriangles.append(FloorTriangle(a: tri.a, b: tri.b, c: tri.c))
                if !tri.isPlanePatch && !tri.isTrajectoryRibbon {
                    totalFloorArea += tri.area
                }
            }
        }

        if totalFloorArea < 0.1 {
            // P3: real area where the shape is stored.
            totalFloorArea = validPlanes.reduce(0) { $0 + (configuration.usePlaneShapes ? ($1.meshArea ?? $1.area) : $1.area) }
        }

        // Decimate visual layers (8cm structural for floor/wall/window/ceiling, 2.5cm fine for furniture/door/stairs),
        // snap floor planarity, apply Taubin non-shrinking smoothing, and build crease-preserving shared indices.
        var layeredMeshes: [MapVisualLayer: SmoothMeshBuffers] = [:]
        var optimizedVisualTriangleCount = 0
        var optimizedVisualVertexCount = 0
        var boundsMin = SIMD3<Float>(repeating: Float.greatestFiniteMagnitude)
        var boundsMax = SIMD3<Float>(repeating: -Float.greatestFiniteMagnitude)
        var hasVisualBounds = false

        for layer in MapVisualLayer.allCases {
            if let bucket = layerBuckets[layer], !bucket.isEmpty {
                let pinY: Float? = (layer != .ceiling && layer != .stairs) ? visualTopCutY : nil
                let isBroadStructural = (layer == .floor || layer == .wall || layer == .window || layer == .ceiling)
                let voxelSize: Float = isBroadStructural && configuration.visualStructuralVoxelSize > 0
                    ? configuration.visualStructuralVoxelSize
                    : configuration.visualDecimationVoxelSize
                let smooth = buildSmoothMeshBuffers(
                    from: bucket,
                    layer: layer,
                    voxelSize: voxelSize,
                    topCutY: pinY,
                    floorSnap: layer == .floor
                        ? { self.snapFloorPoint($0, floors: floors, heightField: heightField) }
                        : nil
                )
                if !smooth.isEmpty {
                    layeredMeshes[layer] = smooth
                    optimizedVisualTriangleCount += smooth.triangleCount
                    optimizedVisualVertexCount += smooth.vertices.count
                    if layer != .ceiling {
                        for p in smooth.vertices {
                            boundsMin = simd_min(boundsMin, p)
                            boundsMax = simd_max(boundsMax, p)
                            hasVisualBounds = true
                        }
                    }
                }
            }
        }

        if !hasVisualBounds {
            boundsMin = .zero
            boundsMax = .zero
        }
        let spanVec = boundsMax - boundsMin
        let maxSpanMeters = max(spanVec.x, max(spanVec.y, spanVec.z))

        let walkableSamples = buildWalkableSamples(
            from: workingTriangles,
            floors: floors,
            rooms: rooms,
            heightField: heightField
        )

        return CleanedBuildingGeometry(
            floors: floors,
            layeredMeshes: layeredMeshes,
            navMeshBuffers: RawMeshBuffers(vertices: navVertices, triangleIndices: navIndices),
            occlusionBuffers: RawMeshBuffers(vertices: occVertices, triangleIndices: occIndices),
            floorTriangles: floorTriangles,
            walkableSamples: walkableSamples,
            totalFloorArea: totalFloorArea,
            boundsMin: boundsMin,
            boundsMax: boundsMax,
            maxSpanMeters: maxSpanMeters,
            removedNoiseTriangles: removedNoiseTriangles,
            rawVisualTriangleCount: rawVisualTriangleCount,
            optimizedVisualTriangleCount: optimizedVisualTriangleCount,
            optimizedVisualVertexCount: optimizedVisualVertexCount,
            reclassifiedStairsTriangles: reclassifiedStairsTriangles,
            reclassifiedWindowTriangles: reclassifiedWindowTriangles,
            removedFarOutlierTriangles: removedFarOutlierTriangles,
            planeHoleFillArea: planeHoleFillArea,
            discardedPlaneOverreachArea: discardedPlaneOverreachArea,
            rejectedFloorClusters: rejectedFloorClusters,
            widenedDoorwaySegments: trajectorySegments.filter(\.isDoorway).count
        )
    }

    /// Extracts guaranteed-on-NavMesh candidate destinations directly from baked
    /// `NavigationMeshResource.vertices` and `polygonIndices`.
    public func extractSamplesFromNavMeshPolygons(
        vertices: [SIMD3<Float>],
        polygonIndices: [[Int]],
        floors: [FloorCluster],
        rooms: [SavedRoomSummary] = [],
        dedupStep: Float? = nil
    ) -> [WalkableSample] {
        guard !vertices.isEmpty, !polygonIndices.isEmpty else { return [] }
        let step = max(0.2, dedupStep ?? configuration.sampleGridStep)
        var seen: [Int: Set<GridCell>] = [:]
        var samples: [WalkableSample] = []

        for polygon in polygonIndices {
            guard polygon.count >= 3 else { continue }
            var sum = SIMD3<Float>.zero
            var validCount: Float = 0
            for idx in polygon {
                guard vertices.indices.contains(idx) else { continue }
                let v = vertices[idx]
                guard v.isAllFinite else { continue }
                sum += v
                validCount += 1
            }
            guard validCount >= 3 else { continue }
            let centroid = sum / validCount
            let floorID = matchFloorID(forY: centroid.y, floors: floors)
            let roomID = rooms.first(where: { $0.contains(centroid) })?.id
            let cell = GridCell(
                x: Int(Foundation.floor(centroid.x / step)),
                z: Int(Foundation.floor(centroid.z / step))
            )
            if seen[floorID, default: []].insert(cell).inserted {
                samples.append(WalkableSample(floorID: floorID, position: centroid, roomID: roomID))
            }
        }
        return samples
    }

    // MARK: - Semantic Layer Assignment & Smooth Normals

    private func visualLayer(for tri: ExtractedTriangle, levels: FloorLevels) -> MapVisualLayer {
        if tri.isPlanePatch {
            return tri.surfaceClass == .stairs ? .stairs : .floor
        }
        if tri.isTrajectoryRibbon {
            return .floor
        }

        switch tri.surfaceClass {
        case .floor:
            return .floor
        case .wall:
            return .wall
        case .door:
            return .door
        case .window:
            return .window
        case .stairs:
            return .stairs
        case .ceiling:
            return .ceiling
        case .table, .seat, .bed, .cabinet, .homeAppliance, .tv, .plant:
            return .furniture
        case .none:
            let primaryFloorY = levels.base(under: tri.centroid.y)
            if tri.normal.y < -0.65 && tri.centroid.y > primaryFloorY + 1.8 {
                return .ceiling
            }
            if tri.normal.y >= configuration.floorNormalMinY && abs(tri.centroid.y - primaryFloorY) <= 0.45 {
                return .floor
            }
            if abs(tri.normal.y) < 0.35 && tri.centroid.y > primaryFloorY + 0.35 {
                return .wall
            }
            return .furniture
        }
    }

    private struct CellTriKey: Hashable {
        let a: Int
        let b: Int
        let c: Int

        init(_ i0: Int, _ i1: Int, _ i2: Int) {
            if i0 <= i1 && i0 <= i2 {
                self.a = i0; self.b = i1; self.c = i2
            } else if i1 <= i0 && i1 <= i2 {
                self.a = i1; self.b = i2; self.c = i0
            } else {
                self.a = i2; self.b = i0; self.c = i1
            }
        }
    }

    private struct ClusteredTriangle {
        let c0: Int
        let c1: Int
        let c2: Int
        let normal: SIMD3<Float>
        let area: Float
    }

    private struct UndirectedCellEdge: Hashable {
        let a: Int
        let b: Int

        init(_ u: Int, _ v: Int) {
            if u <= v {
                self.a = u; self.b = v
            } else {
                self.a = v; self.b = u
            }
        }
    }

    /// Performs voxel vertex clustering (visual decimation), floor planarity snapping,
    /// Taubin non-shrinking smoothing, and crease-preserving indexed vertex sharing so
    /// flat/smooth surfaces share one vertex index while sharp corners (>50°) remain crisp.
    private func buildSmoothMeshBuffers(
        from triangles: [ExtractedTriangle],
        layer: MapVisualLayer,
        voxelSize: Float,
        topCutY: Float? = nil,
        floorSnap: ((SIMD3<Float>) -> SIMD3<Float>)? = nil
    ) -> SmoothMeshBuffers {
        guard !triangles.isEmpty else { return SmoothMeshBuffers() }

        let quantScale: Float = voxelSize > 0
            ? (1.0 / voxelSize)
            : 1000.0

        // Stage 1: Voxel vertex clustering — accumulate centroid per spatial cell.
        var cellKeyToID: [QuantizedPointKey: Int] = [:]
        cellKeyToID.reserveCapacity(triangles.count)
        var cellSumPos: [SIMD3<Float>] = []
        var cellCounts: [Int] = []
        var cellPinTopCut: [Bool] = []
        cellSumPos.reserveCapacity(triangles.count)
        cellCounts.reserveCapacity(triangles.count)
        cellPinTopCut.reserveCapacity(triangles.count)

        func registerVertex(_ p: SIMD3<Float>) -> Int {
            let key = QuantizedPointKey(p, scale: quantScale)
            let touchesTopCut = topCutY.map { abs(p.y - $0) < 1e-3 } ?? false
            if let existing = cellKeyToID[key] {
                cellSumPos[existing] += p
                cellCounts[existing] += 1
                if touchesTopCut { cellPinTopCut[existing] = true }
                return existing
            }
            let newID = cellSumPos.count
            cellKeyToID[key] = newID
            cellSumPos.append(p)
            cellCounts.append(1)
            cellPinTopCut.append(touchesTopCut)
            return newID
        }

        // First pass: map all vertices to voxel cell IDs and accumulate centroids.
        var mappedRawIndices: [(Int, Int, Int)] = []
        mappedRawIndices.reserveCapacity(triangles.count)
        for tri in triangles {
            let c0 = registerVertex(tri.a)
            let c1 = registerVertex(tri.b)
            let c2 = registerVertex(tri.c)
            if c0 != c1 && c1 != c2 && c0 != c2 {
                mappedRawIndices.append((c0, c1, c2))
            }
        }

        let cellCount = cellSumPos.count
        var cellPositions: [SIMD3<Float>] = []
        cellPositions.reserveCapacity(cellCount)
        for i in 0..<cellCount {
            var pos = cellSumPos[i] / Float(max(1, cellCounts[i]))
            if let cutY = topCutY, cellPinTopCut[i] {
                pos.y = cutY
            }
            cellPositions.append(pos)
        }

        // P1-A: Continuous floor planarity snap toward the LOCAL floor height (keeps real steps,
        // flattens LiDAR ripples, and no longer leaves a cliff at the snap-band edge).
        if let floorSnap {
            for i in 0..<cellCount {
                cellPositions[i] = floorSnap(cellPositions[i])
            }
        }

        // Deduplicate collapsed/overlapping triangles before smoothing.
        var seenTris: Set<CellTriKey> = []
        seenTris.reserveCapacity(mappedRawIndices.count)
        var dedupedTris: [(Int, Int, Int)] = []
        dedupedTris.reserveCapacity(mappedRawIndices.count)
        for (c0, c1, c2) in mappedRawIndices {
            if seenTris.insert(CellTriKey(c0, c1, c2)).inserted {
                dedupedTris.append((c0, c1, c2))
            }
        }
        guard !dedupedTris.isEmpty else { return SmoothMeshBuffers() }

        // P1-B: Taubin non-shrinking smoothing (λ = 0.35, μ = -0.37) to remove LiDAR ripples
        // while preserving room dimensions, top-cut rim flatness, floor flatness, and doorway edges.
        if configuration.taubinSmoothingIterations > 0 && dedupedTris.count >= 4 {
            applyTaubinSmoothing(
                positions: &cellPositions,
                triangles: dedupedTris,
                pinTopCut: cellPinTopCut,
                topCutY: topCutY,
                lockY: layer == .floor,
                iterations: configuration.taubinSmoothingIterations
            )
        }

        // Compute fresh post-smoothing face normals & build per-cell incidence table.
        var clusteredTris: [ClusteredTriangle] = []
        clusteredTris.reserveCapacity(dedupedTris.count)
        var incidentByCell: [[(triIdx: Int, cornerIdx: Int)]] = Array(repeating: [], count: cellCount)

        for (c0, c1, c2) in dedupedTris {
            let pa = cellPositions[c0]
            let pb = cellPositions[c1]
            let pc = cellPositions[c2]
            let cross = simd_cross(pb - pa, pc - pa)
            let doubleArea = simd_length(cross)
            guard doubleArea > 1e-5 else { continue }
            let normal = cross / doubleArea
            let area = doubleArea * 0.5

            let triIdx = clusteredTris.count
            clusteredTris.append(ClusteredTriangle(c0: c0, c1: c1, c2: c2, normal: normal, area: area))
            incidentByCell[c0].append((triIdx, 0))
            incidentByCell[c1].append((triIdx, 1))
            incidentByCell[c2].append((triIdx, 2))
        }

        guard !clusteredTris.isEmpty else { return SmoothMeshBuffers() }

        // Stage 2: Crease-preserving indexed smooth vertex deduplication.
        let cosCrease = cos(configuration.smoothNormalCreaseAngleDegrees * .pi / 180.0)
        var outVertices: [SIMD3<Float>] = []
        var outNormals: [SIMD3<Float>] = []
        outVertices.reserveCapacity(cellCount + cellCount / 4)
        outNormals.reserveCapacity(cellCount + cellCount / 4)
        var outIndices = Array(repeating: UInt32(0), count: clusteredTris.count * 3)

        struct SmoothCluster {
            var refNormal: SIMD3<Float>
            var accumNormal: SIMD3<Float>
            var members: [(triIdx: Int, cornerIdx: Int)]
        }

        for cellID in 0..<cellCount {
            let incident = incidentByCell[cellID]
            guard !incident.isEmpty else { continue }

            var clusters: [SmoothCluster] = []
            clusters.reserveCapacity(2)

            for item in incident {
                let tri = clusteredTris[item.triIdx]
                var placed = false
                for idx in 0..<clusters.count {
                    if simd_dot(tri.normal, clusters[idx].refNormal) >= cosCrease {
                        clusters[idx].accumNormal += tri.normal * tri.area
                        let len = simd_length(clusters[idx].accumNormal)
                        if len > 1e-5 {
                            clusters[idx].refNormal = clusters[idx].accumNormal / len
                        }
                        clusters[idx].members.append(item)
                        placed = true
                        break
                    }
                }
                if !placed {
                    clusters.append(
                        SmoothCluster(
                            refNormal: tri.normal,
                            accumNormal: tri.normal * tri.area,
                            members: [item]
                        )
                    )
                }
            }

            let pos = cellPositions[cellID]
            for cluster in clusters {
                let len = simd_length(cluster.accumNormal)
                let finalNormal = len > 1e-5 ? (cluster.accumNormal / len) : cluster.refNormal
                let vertexIdx = UInt32(outVertices.count)
                outVertices.append(pos)
                outNormals.append(finalNormal)
                for member in cluster.members {
                    outIndices[member.triIdx * 3 + member.cornerIdx] = vertexIdx
                }
            }
        }

        return SmoothMeshBuffers(vertices: outVertices, normals: outNormals, triangleIndices: outIndices)
    }

    /// Two-step low-pass Taubin mesh smoother (shrink λ followed by counter-inflate μ) that eliminates
    /// high-frequency LiDAR surface ripples without shrinking walls or furniture volumes.
    private func applyTaubinSmoothing(
        positions: inout [SIMD3<Float>],
        triangles: [(Int, Int, Int)],
        pinTopCut: [Bool],
        topCutY: Float?,
        lockY: Bool,
        iterations: Int
    ) {
        let n = positions.count
        guard n > 0, iterations > 0 else { return }

        var edgeCounts: [UndirectedCellEdge: Int] = [:]
        edgeCounts.reserveCapacity(triangles.count * 2)
        var neighbors: [[Int]] = Array(repeating: [], count: n)

        func addEdge(_ u: Int, _ v: Int) {
            let e = UndirectedCellEdge(u, v)
            let prev = edgeCounts[e] ?? 0
            edgeCounts[e] = prev + 1
            if prev == 0 {
                neighbors[u].append(v)
                neighbors[v].append(u)
            }
        }

        for (a, b, c) in triangles {
            addEdge(a, b)
            addEdge(b, c)
            addEdge(c, a)
        }

        var isBoundary = Array(repeating: false, count: n)
        for (edge, count) in edgeCounts where count == 1 {
            isBoundary[edge.a] = true
            isBoundary[edge.b] = true
        }

        let lambda: Float = 0.35
        let mu: Float = -0.37
        var scratch = positions

        func smoothStep(factor: Float) {
            for i in 0..<n {
                let adj = neighbors[i]
                guard !adj.isEmpty else {
                    scratch[i] = positions[i]
                    continue
                }
                var sum = SIMD3<Float>.zero
                for nb in adj {
                    sum += positions[nb]
                }
                let avg = sum / Float(adj.count)
                let cur = positions[i]
                let weight = isBoundary[i] ? (factor * 0.25) : factor
                var next = cur + (avg - cur) * weight
                if lockY {
                    next.y = cur.y
                } else if let cutY = topCutY, pinTopCut[i] {
                    next.y = cutY
                }
                scratch[i] = next
            }
            swap(&positions, &scratch)
        }

        for _ in 0..<iterations {
            smoothStep(factor: lambda)
            smoothStep(factor: mu)
        }
    }

    /// Exact Sutherland–Hodgman horizontal plane clip (`y <= maxY`) to produce crisp architectural cutaway tops.
    private func clipTriangleBelowMaxY(_ tri: ExtractedTriangle, maxY: Float) -> [ExtractedTriangle] {
        let input = [tri.a, tri.b, tri.c]
        let allBelow = input.allSatisfy { $0.y <= maxY }
        if allBelow { return [tri] }
        let allAbove = input.allSatisfy { $0.y > maxY }
        if allAbove { return [] }

        var output: [SIMD3<Float>] = []
        output.reserveCapacity(4)

        for i in 0..<3 {
            let p0 = input[i]
            let p1 = input[(i + 1) % 3]
            let in0 = p0.y <= maxY
            let in1 = p1.y <= maxY

            if in0 && in1 {
                output.append(p1)
            } else if in0 && !in1 {
                let dy = p1.y - p0.y
                if abs(dy) > 1e-6 {
                    let t = simd_clamp((maxY - p0.y) / dy, 0, 1)
                    var hit = simd_mix(p0, p1, SIMD3<Float>(repeating: t))
                    hit.y = maxY
                    output.append(hit)
                }
            } else if !in0 && in1 {
                let dy = p1.y - p0.y
                if abs(dy) > 1e-6 {
                    let t = simd_clamp((maxY - p0.y) / dy, 0, 1)
                    var hit = simd_mix(p0, p1, SIMD3<Float>(repeating: t))
                    hit.y = maxY
                    output.append(hit)
                }
                output.append(p1)
            }
        }

        guard output.count >= 3 else { return [] }
        var clipped: [ExtractedTriangle] = []
        clipped.reserveCapacity(output.count - 2)
        for i in 1..<(output.count - 1) {
            let a = output[0]
            let b = output[i]
            let c = output[i + 1]
            let cross = simd_cross(b - a, c - a)
            let doubleArea = simd_length(cross)
            guard doubleArea > 1e-5 else { continue }
            clipped.append(
                ExtractedTriangle(
                    a: a,
                    b: b,
                    c: c,
                    normal: cross / doubleArea,
                    area: doubleArea * 0.5,
                    surfaceClass: tri.surfaceClass,
                    isPlanePatch: tri.isPlanePatch,
                    isTrajectoryRibbon: tri.isTrajectoryRibbon,
                    isHoleFill: tri.isHoleFill
                )
            )
        }
        return clipped
    }

    /// Reclassifies isolated small false-positive `.stairs` patches (e.g. cardboard boxes / baseboards)
    /// into `.floor` or `.table` (furniture) so spurious orange speckles don't clutter single-floor maps.
    private func reclassifySmallStairsIslands(
        _ triangles: [ExtractedTriangle],
        levels: FloorLevels
    ) -> (triangles: [ExtractedTriangle], reclassifiedCount: Int) {
        guard configuration.minStairsComponentArea > 0 else {
            return (triangles, 0)
        }

        var stairsIndices: [Int] = []
        for idx in 0..<triangles.count {
            if triangles[idx].surfaceClass == .stairs && !triangles[idx].isPlanePatch {
                stairsIndices.append(idx)
            }
        }
        guard !stairsIndices.isEmpty else {
            return (triangles, 0)
        }

        let m = stairsIndices.count
        var parent = Array(0..<m)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r {
                parent[r] = parent[parent[r]]
                r = parent[r]
            }
            return r
        }
        func union(_ a: Int, _ b: Int) {
            let ra = find(a)
            let rb = find(b)
            if ra != rb { parent[rb] = ra }
        }

        let scale: Float = 25.0 // 4cm adjacency
        var firstLocalForVertex: [QuantizedPointKey: Int] = [:]
        firstLocalForVertex.reserveCapacity(m * 2)

        for localIdx in 0..<m {
            let tri = triangles[stairsIndices[localIdx]]
            for p in [tri.a, tri.b, tri.c] {
                let key = QuantizedPointKey(p, scale: scale)
                if let existing = firstLocalForVertex[key] {
                    union(localIdx, existing)
                } else {
                    firstLocalForVertex[key] = localIdx
                }
            }
        }

        var componentArea: [Int: Float] = [:]
        for localIdx in 0..<m {
            let root = find(localIdx)
            componentArea[root, default: 0] += triangles[stairsIndices[localIdx]].area
        }

        var updated = triangles
        var reclassified = 0
        for localIdx in 0..<m {
            let root = find(localIdx)
            let area = componentArea[root] ?? 0
            if area < configuration.minStairsComponentArea {
                let globalIdx = stairsIndices[localIdx]
                let tri = updated[globalIdx]
                let newClass: SemanticSurfaceClass =
                    (tri.normal.y >= configuration.floorNormalMinY && abs(tri.centroid.y - levels.base(under: tri.centroid.y)) <= 0.35)
                    ? .floor
                    : .table
                updated[globalIdx] = ExtractedTriangle(
                    a: tri.a,
                    b: tri.b,
                    c: tri.c,
                    normal: tri.normal,
                    area: tri.area,
                    surfaceClass: newClass,
                    isPlanePatch: tri.isPlanePatch,
                    isTrajectoryRibbon: tri.isTrajectoryRibbon
                )
                reclassified += 1
            }
        }

        return (updated, reclassified)
    }

    /// Reclassifies oversized glass partitions (`area > maxSingleDoorArea`) or elevated window panels
    /// (`minY > storey floor + maxDoorBottomAboveFloor`) mistakenly labeled `.door` into `.window`.
    private func reclassifyOversizedDoorPartitions(
        _ triangles: [ExtractedTriangle],
        levels: FloorLevels
    ) -> (triangles: [ExtractedTriangle], reclassifiedCount: Int) {
        guard configuration.maxSingleDoorArea > 0 else {
            return (triangles, 0)
        }

        var doorIndices: [Int] = []
        for idx in 0..<triangles.count {
            if triangles[idx].surfaceClass == .door && !triangles[idx].isPlanePatch {
                doorIndices.append(idx)
            }
        }
        guard !doorIndices.isEmpty else {
            return (triangles, 0)
        }

        let m = doorIndices.count
        var parent = Array(0..<m)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r {
                parent[r] = parent[parent[r]]
                r = parent[r]
            }
            return r
        }
        func union(_ a: Int, _ b: Int) {
            let ra = find(a)
            let rb = find(b)
            if ra != rb { parent[rb] = ra }
        }

        let scale: Float = 25.0 // 4cm adjacency
        var firstLocalForVertex: [QuantizedPointKey: Int] = [:]
        firstLocalForVertex.reserveCapacity(m * 2)

        for localIdx in 0..<m {
            let tri = triangles[doorIndices[localIdx]]
            for p in [tri.a, tri.b, tri.c] {
                let key = QuantizedPointKey(p, scale: scale)
                if let existing = firstLocalForVertex[key] {
                    union(localIdx, existing)
                } else {
                    firstLocalForVertex[key] = localIdx
                }
            }
        }

        var componentArea: [Int: Float] = [:]
        var componentMinY: [Int: Float] = [:]
        for localIdx in 0..<m {
            let root = find(localIdx)
            let tri = triangles[doorIndices[localIdx]]
            componentArea[root, default: 0] += tri.area
            componentMinY[root] = min(componentMinY[root] ?? Float.greatestFiniteMagnitude, tri.minY)
        }

        var updated = triangles
        var reclassified = 0
        for localIdx in 0..<m {
            let root = find(localIdx)
            let area = componentArea[root] ?? 0
            let minY = componentMinY[root] ?? levels.fallback
            let isOversizedPartition = area > configuration.maxSingleDoorArea
            let isElevatedWindow = (minY - levels.base(under: minY)) > configuration.maxDoorBottomAboveFloor
            if isOversizedPartition || isElevatedWindow {
                let globalIdx = doorIndices[localIdx]
                let tri = updated[globalIdx]
                updated[globalIdx] = ExtractedTriangle(
                    a: tri.a,
                    b: tri.b,
                    c: tri.c,
                    normal: tri.normal,
                    area: tri.area,
                    surfaceClass: .window,
                    isPlanePatch: tri.isPlanePatch,
                    isTrajectoryRibbon: tri.isTrajectoryRibbon
                )
                reclassified += 1
            }
        }

        return (updated, reclassified)
    }

    /// Cleans `.floor` height-band outliers (P1): moves elevated objects misclassified as `.floor`
    /// (`> baseY + floorOutlierMaxOffset`) to `.table` (furniture) and drops underground glass reflection artifacts.
    private func cleanFloorHeightOutliers(
        _ triangles: [ExtractedTriangle],
        floors: [FloorCluster],
        heightField: FloorHeightField
    ) -> [ExtractedTriangle] {
        guard !floors.isEmpty, configuration.floorOutlierMaxOffset > 0 else {
            return triangles
        }
        let maxOffset = configuration.floorOutlierMaxOffset
        var result: [ExtractedTriangle] = []
        result.reserveCapacity(triangles.count)

        for tri in triangles {
            guard tri.surfaceClass == .floor, !tri.isPlanePatch, !tri.isTrajectoryRibbon else {
                result.append(tri)
                continue
            }
            let c = tri.centroid
            let delta = c.y - localFloorY(at: c, floors: floors, heightField: heightField)
            if delta < -maxOffset {
                // Drop underground reflection artifact below the real floor.
                continue
            } else if delta > maxOffset {
                // Reclassify elevated box/furniture top mistakenly labeled as floor.
                result.append(
                    ExtractedTriangle(
                        a: tri.a,
                        b: tri.b,
                        c: tri.c,
                        normal: tri.normal,
                        area: tri.area,
                        surfaceClass: .table,
                        isPlanePatch: false,
                        isTrajectoryRibbon: false
                    )
                )
            } else {
                result.append(tri)
            }
        }
        return result
    }

    // MARK: - Floating Debris & Glass-Bleed Outlier Pruning (Union-Find)

    private func removeFloatingDebris(
        _ triangles: [ExtractedTriangle],
        levels: FloorLevels,
        walkedTrajectory: [WalkedTrajectoryPoint]
    ) -> (kept: [ExtractedTriangle], removedNoiseCount: Int, removedFarOutlierCount: Int) {
        let count = triangles.count
        guard count > 0,
              configuration.minFloatingComponentArea > 0 || configuration.maxFarOutlierComponentArea > 0 else {
            return (triangles, 0, 0)
        }

        var parent = Array(0..<count)
        func find(_ x: Int) -> Int {
            var r = x
            while parent[r] != r {
                parent[r] = parent[parent[r]]
                r = parent[r]
            }
            return r
        }
        func union(_ a: Int, _ b: Int) {
            let ra = find(a)
            let rb = find(b)
            if ra != rb { parent[rb] = ra }
        }

        // Quantize vertices to 4cm to connect touching triangles even across MeshAnchor boundaries.
        let scale: Float = 25.0
        var firstTriForVertex: [QuantizedPointKey: Int] = [:]
        firstTriForVertex.reserveCapacity(count * 2)

        for idx in 0..<count {
            let tri = triangles[idx]
            for p in [tri.a, tri.b, tri.c] {
                let key = QuantizedPointKey(p, scale: scale)
                if let existing = firstTriForVertex[key] {
                    union(idx, existing)
                } else {
                    firstTriForVertex[key] = idx
                }
            }
        }

        var componentArea: [Int: Float] = [:]
        var componentTouchesFloor: [Int: Bool] = [:]
        var componentMinXZ: [Int: SIMD2<Float>] = [:]
        var componentMaxXZ: [Int: SIMD2<Float>] = [:]

        for idx in 0..<count {
            let root = find(idx)
            let tri = triangles[idx]
            componentArea[root, default: 0] += tri.area
            if tri.isPlanePatch || tri.minY <= levels.base(under: tri.minY) + 0.30 || tri.surfaceClass == .floor {
                componentTouchesFloor[root] = true
            }
            let c = tri.centroid
            let xz = SIMD2(c.x, c.z)
            if let curMin = componentMinXZ[root], let curMax = componentMaxXZ[root] {
                componentMinXZ[root] = simd_min(curMin, xz)
                componentMaxXZ[root] = simd_max(curMax, xz)
            } else {
                componentMinXZ[root] = xz
                componentMaxXZ[root] = xz
            }
        }

        // P2: Identify small disconnected components far beyond walked trajectory (glass-bleed shards).
        var farOutlierRoots: Set<Int> = []
        if !walkedTrajectory.isEmpty,
           configuration.maxOutlierDistanceFromTrajectory > 0,
           configuration.maxFarOutlierComponentArea > 0 {
            let maxDistSq = configuration.maxOutlierDistanceFromTrajectory * configuration.maxOutlierDistanceFromTrajectory
            let trajXZ = walkedTrajectory.map { SIMD2($0.positionInMap.x, $0.positionInMap.z) }

            for (root, area) in componentArea where area < configuration.maxFarOutlierComponentArea {
                guard let boxMin = componentMinXZ[root], let boxMax = componentMaxXZ[root] else { continue }
                var minDistSq = Float.greatestFiniteMagnitude
                for tp in trajXZ {
                    let clamped = simd_clamp(tp, boxMin, boxMax)
                    let d = tp - clamped
                    let dSq = d.x * d.x + d.y * d.y
                    if dSq < minDistSq {
                        minDistSq = dSq
                        if minDistSq <= maxDistSq { break }
                    }
                }
                if minDistSq > maxDistSq {
                    farOutlierRoots.insert(root)
                }
            }
        }

        var kept: [ExtractedTriangle] = []
        kept.reserveCapacity(count)
        var removedNoise = 0
        var removedFarOutliers = 0

        for idx in 0..<count {
            let root = find(idx)
            let area = componentArea[root] ?? 0
            let grounded = componentTouchesFloor[root] ?? false
            if !grounded && area < configuration.minFloatingComponentArea {
                removedNoise += 1
            } else if farOutlierRoots.contains(root) {
                removedFarOutliers += 1
            } else {
                kept.append(triangles[idx])
            }
        }

        return (kept, removedNoise, removedFarOutliers)
    }

    // MARK: - Walked Trajectory Doorway Carving & Floor Ribbon

    private struct TrajectorySegment {
        let start: SIMD3<Float>
        let end: SIMD3<Float>
        /// The walked path passes a door or squeezes through a gap here, so the cleared corridor is widened.
        var isDoorway: Bool = false
        /// Obstacles sit close on *both* sides of the walked path (a physical gap the user fit through).
        /// Only here is glass-labelled geometry cleared too: open door leaves next to glass partitions are
        /// often relabelled as window, while a glass wall along an open corridor never has both sides close.
        var isPinch: Bool = false
    }

    /// Flags walked segments that squeeze through a narrow passage: a door face within
    /// `doorCarveTrajectoryMargin`, or obstacle faces (door frames, bloated jambs, furniture) within
    /// `doorwayClearHalfWidth` on *both* sides of the path. Door labels alone are unreliable — frames are
    /// often classified as wall, and door faces next to glass get relabelled as window.
    private func markDoorwaySegments(
        _ segments: [TrajectorySegment],
        triangles: [ExtractedTriangle]
    ) -> [TrajectorySegment] {
        guard !segments.isEmpty else { return segments }
        let cell: Float = 0.5
        var doorGrid: [GridCell: [SIMD3<Float>]] = [:]
        var obstacleGrid: [GridCell: [SIMD3<Float>]] = [:]
        for tri in triangles where !tri.isPlanePatch && !tri.isTrajectoryRibbon {
            let c = tri.centroid
            let key = GridCell(x: Int((c.x / cell).rounded(.down)), z: Int((c.z / cell).rounded(.down)))
            if tri.surfaceClass == .door {
                doorGrid[key, default: []].append(c)
            }
            if abs(tri.normal.y) < 0.5 && tri.surfaceClass != .ceiling && tri.surfaceClass != .floor {
                obstacleGrid[key, default: []].append(c)
            }
        }
        let doorMarginSq = configuration.doorCarveTrajectoryMargin * configuration.doorCarveTrajectoryMargin
        let pinch = configuration.doorwayClearHalfWidth
        let pinchSq = pinch * pinch
        let reachCells = Int((max(configuration.doorCarveTrajectoryMargin, pinch) / cell).rounded(.up)) + 2

        return segments.map { seg in
            var out = seg
            let lowY = min(seg.start.y, seg.end.y) + 0.12
            let highY = max(seg.start.y, seg.end.y) + 1.85
            let dir = SIMD2(seg.end.x - seg.start.x, seg.end.z - seg.start.z)
            let mid = (seg.start + seg.end) / 2
            let cx = Int((mid.x / cell).rounded(.down)), cz = Int((mid.z / cell).rounded(.down))
            var left = 0, right = 0
            var nearDoor = false
            search: for dx in -reachCells...reachCells {
                for dz in -reachCells...reachCells {
                    let key = GridCell(x: cx + dx, z: cz + dz)
                    if !nearDoor {
                        for c in doorGrid[key] ?? [] where c.y >= lowY - 0.07 && c.y <= highY + 0.35 {
                            if horizontalDistanceSquaredToSegment(point: c, a: seg.start, b: seg.end) <= doorMarginSq {
                                nearDoor = true
                                break
                            }
                        }
                    }
                    for c in obstacleGrid[key] ?? [] where c.y >= lowY && c.y <= highY {
                        guard horizontalDistanceSquaredToSegment(point: c, a: seg.start, b: seg.end) <= pinchSq else { continue }
                        let side = dir.x * (c.z - seg.start.z) - dir.y * (c.x - seg.start.x)
                        if side > 0 { left += 1 } else if side < 0 { right += 1 }
                        if left >= 3 && right >= 3 {
                            out.isPinch = true
                            if nearDoor { break search }
                        }
                    }
                }
            }
            out.isDoorway = nearDoor || out.isPinch
            return out
        }
    }

    private func buildTrajectorySegments(from trajectory: [WalkedTrajectoryPoint]) -> [TrajectorySegment] {
        guard trajectory.count >= 2 else { return [] }
        var segments: [TrajectorySegment] = []
        segments.reserveCapacity(trajectory.count - 1)
        for i in 0..<(trajectory.count - 1) {
            let a = trajectory[i].positionInMap
            let b = trajectory[i + 1].positionInMap
            let dist = simd_distance(a, b)
            if dist >= 0.05 && dist <= 1.5 {
                segments.append(TrajectorySegment(start: a, end: b))
            }
        }
        return segments
    }

    /// XZ bucket grid over trajectory segments: each segment is listed in every cell its horizontal
    /// bounding box, grown by `reach`, overlaps. Any point within `reach` (horizontally) of a segment lies
    /// in that grown box, so the segments listed for the point's cell are a superset of those it can match.
    private struct TrajectorySegmentGrid {
        private let cellSize: Float
        private let reach: Float
        private var buckets: [GridCell: [Int32]] = [:]

        init(segments: [TrajectorySegment], reach: Float, cellSize: Float = 1.0) {
            self.cellSize = cellSize
            self.reach = reach
            for (index, seg) in segments.enumerated() {
                let minX = min(seg.start.x, seg.end.x) - reach, maxX = max(seg.start.x, seg.end.x) + reach
                let minZ = min(seg.start.z, seg.end.z) - reach, maxZ = max(seg.start.z, seg.end.z) + reach
                for x in cell(minX)...cell(maxX) {
                    for z in cell(minZ)...cell(maxZ) {
                        buckets[GridCell(x: x, z: z), default: []].append(Int32(index))
                    }
                }
            }
        }

        /// Indices (ascending) of segments that may lie within `radius <= reach` of `p` horizontally.
        func candidates(near p: SIMD3<Float>, radius: Float) -> [Int32] {
            precondition(radius <= reach, "query radius exceeds the grid reach")
            return buckets[GridCell(x: cell(p.x), z: cell(p.z))] ?? []
        }

        private func cell(_ v: Float) -> Int {
            Int((v / cellSize).rounded(.down))
        }
    }

    private func isNearWalkedTrajectory(
        _ tri: ExtractedTriangle,
        segments: [TrajectorySegment],
        grid: TrajectorySegmentGrid,
        horizontalRadius: Float
    ) -> Bool {
        guard !segments.isEmpty, horizontalRadius > 0 else { return false }
        let c = tri.centroid
        let radiusSq = horizontalRadius * horizontalRadius
        for index in grid.candidates(near: c, radius: horizontalRadius) {
            let seg = segments[Int(index)]
            let minSegY = min(seg.start.y, seg.end.y) - 0.35
            let maxSegY = max(seg.start.y, seg.end.y) + 2.40
            guard c.y >= minSegY && c.y <= maxSegY else { continue }
            if horizontalDistanceSquaredToSegment(point: c, a: seg.start, b: seg.end) <= radiusSq {
                return true
            }
        }
        return false
    }

    private func isCarvedByWalkedTrajectory(
        _ tri: ExtractedTriangle,
        segments: [TrajectorySegment],
        grid: TrajectorySegmentGrid,
        minHeightAboveWalkedFloor: Float = 0.12
    ) -> Bool {
        guard !segments.isEmpty else { return false }
        let c = tri.centroid
        let baseRadiusSq = configuration.trajectoryCarveRadius * configuration.trajectoryCarveRadius
        // Glass only gets the widened clearance where the path squeezes between obstacles on both sides
        // (see `TrajectorySegment.isPinch`); walking along a glass wall must never open a route through it.
        let isGlass = tri.surfaceClass == .window
        let wideRadiusSq = configuration.doorwayClearHalfWidth * configuration.doorwayClearHalfWidth
        let maxRadius = max(configuration.trajectoryCarveRadius, configuration.doorwayClearHalfWidth)

        for index in grid.candidates(near: c, radius: maxRadius) {
            let seg = segments[Int(index)]
            let minSegY = min(seg.start.y, seg.end.y) + minHeightAboveWalkedFloor
            // The user physically walked under anything here; clear up to 2.40 m (the visual top cut) so
            // door headers near the NavMesh agent height cannot close a doorway. RealityKit's bake still
            // closed a doorway under a header 2.0–2.3 m above the floor, so the margin is generous.
            let maxSegY = max(seg.start.y, seg.end.y) + 2.40
            guard c.y >= minSegY && c.y <= maxSegY else { continue }

            let dSq = horizontalDistanceSquaredToSegment(point: c, a: seg.start, b: seg.end)
            let widened = isGlass ? seg.isPinch : seg.isDoorway
            if dSq <= (widened ? wideRadiusSq : baseRadiusSq) {
                return true
            }
        }
        return false
    }

    private func horizontalDistanceSquaredToSegment(
        point p: SIMD3<Float>,
        a: SIMD3<Float>,
        b: SIMD3<Float>
    ) -> Float {
        let px = p.x - a.x
        let pz = p.z - a.z
        let vx = b.x - a.x
        let vz = b.z - a.z
        let lenSq = vx * vx + vz * vz
        if lenSq < 1e-6 {
            return px * px + pz * pz
        }
        let t = simd_clamp((px * vx + pz * vz) / lenSq, 0, 1)
        let dx = px - vx * t
        let dz = pz - vz * t
        return dx * dx + dz * dz
    }

    private func appendTrajectoryFloorRibbon(
        from a: SIMD3<Float>,
        to b: SIMD3<Float>,
        halfWidth: Float,
        into list: inout [ExtractedTriangle]
    ) {
        let dx = b.x - a.x
        let dz = b.z - a.z
        let horizLen = hypot(dx, dz)
        guard horizLen > 0.05 else { return }
        let right = SIMD3<Float>(-dz / horizLen, 0, dx / horizLen) * halfWidth
        let c0 = a - right
        let c1 = b - right
        let c2 = b + right
        let c3 = a + right
        appendUpwardTriangle(c0, c1, c2, surfaceClass: .floor, isPlanePatch: false, isTrajectoryRibbon: true, into: &list)
        appendUpwardTriangle(c0, c2, c3, surfaceClass: .floor, isPlanePatch: false, isTrajectoryRibbon: true, into: &list)
    }

    /// Rejects malformed or vertically-oriented `CapturedFloorPlane` records (e.g. from older saved maps
    /// where `PlaneAnchor.Geometry.Extent` axes stood a floor plane upright).
    private func isValidHorizontalPlane(_ plane: CapturedFloorPlane) -> Bool {
        let corners = plane.worldCorners
        guard corners.count == 4, corners.allSatisfy(\.isAllFinite) else { return false }
        guard plane.width.isFinite, plane.depth.isFinite, plane.width > 0.05, plane.depth > 0.05 else {
            return false
        }
        if !plane.isStairs {
            var minY = Float.greatestFiniteMagnitude
            var maxY = -Float.greatestFiniteMagnitude
            for c in corners {
                minY = min(minY, c.y)
                maxY = max(maxY, c.y)
            }
            // A genuine horizontal floor quad should have virtually zero Y thickness.
            guard (maxY - minY) <= 0.25 else { return false }
        }

        let cross1 = simd_cross(corners[1] - corners[0], corners[2] - corners[0])
        let len1 = simd_length(cross1)
        let cross2 = simd_cross(corners[2] - corners[0], corners[3] - corners[0])
        let len2 = simd_length(cross2)
        guard len1 > 1e-5 || len2 > 1e-5 else { return false }

        let minNormalY: Float = plane.isStairs ? 0.35 : configuration.floorNormalMinY
        let ny1 = len1 > 1e-5 ? abs(cross1.y) / len1 : 0
        let ny2 = len2 > 1e-5 ? abs(cross2.y) / len2 : 0
        return max(ny1, ny2) >= minNormalY
    }

    private func appendUpwardTriangle(
        _ a: SIMD3<Float>,
        _ b: SIMD3<Float>,
        _ c: SIMD3<Float>,
        surfaceClass: SemanticSurfaceClass,
        isPlanePatch: Bool,
        isTrajectoryRibbon: Bool,
        isHoleFill: Bool = false,
        minAbsNormalY: Float? = nil,
        into list: inout [ExtractedTriangle]
    ) {
        var cross = simd_cross(b - a, c - a)
        let doubleArea = simd_length(cross)
        guard doubleArea > 1e-5 else { return }
        if let minAbsNormalY, (abs(cross.y) / doubleArea) < minAbsNormalY {
            return
        }
        if cross.y < 0 {
            cross = -cross
            list.append(
                ExtractedTriangle(
                    a: a,
                    b: c,
                    c: b,
                    normal: cross / doubleArea,
                    area: doubleArea * 0.5,
                    surfaceClass: surfaceClass,
                    isPlanePatch: isPlanePatch,
                    isTrajectoryRibbon: isTrajectoryRibbon,
                    isHoleFill: isHoleFill
                )
            )
        } else {
            list.append(
                ExtractedTriangle(
                    a: a,
                    b: b,
                    c: c,
                    normal: cross / doubleArea,
                    area: doubleArea * 0.5,
                    surfaceClass: surfaceClass,
                    isPlanePatch: isPlanePatch,
                    isTrajectoryRibbon: isTrajectoryRibbon,
                    isHoleFill: isHoleFill
                )
            )
        }
    }

    // MARK: - Local Floor Height Field (real steps inside one storey)

    /// Robust local floor elevation grid: area-weighted median per cell, then a 5×5 neighbourhood median,
    /// so isolated box tops mislabeled as floor are out-voted while real steps (several cells wide) survive.
    private struct FloorHeightField {
        let cellSize: Float
        let heights: [GridCell: Float]

        var isEmpty: Bool { heights.isEmpty }

        static func build(
            from triangles: [ExtractedTriangle],
            floors: [FloorCluster],
            cellSize: Float,
            floorNormalMinY: Float
        ) -> FloorHeightField {
            let size = max(cellSize, 0.05)
            guard !floors.isEmpty else { return FloorHeightField(cellSize: size, heights: [:]) }

            var samples: [GridCell: [(y: Float, w: Float)]] = [:]
            for tri in triangles {
                guard !tri.isPlanePatch, !tri.isTrajectoryRibbon,
                      tri.normal.y >= floorNormalMinY,
                      tri.surfaceClass == .floor || tri.surfaceClass == .none else { continue }
                let cy = tri.centroid.y
                guard floors.contains(where: { abs($0.baseElevationY - cy) <= 0.45 }) else { continue }
                MeshCleaner.forEachCoveredCell(tri, cellSize: size) { cell, y, w in
                    samples[cell, default: []].append((y, w))
                }
            }

            var raw: [GridCell: Float] = [:]
            raw.reserveCapacity(samples.count)
            for (cell, list) in samples {
                raw[cell] = weightedMedian(list)
            }

            var smoothed: [GridCell: Float] = [:]
            smoothed.reserveCapacity(raw.count)
            var window: [Float] = []
            window.reserveCapacity(25)
            for cell in raw.keys {
                window.removeAll(keepingCapacity: true)
                for dx in -2...2 {
                    for dz in -2...2 {
                        if let v = raw[GridCell(x: cell.x + dx, z: cell.z + dz)] {
                            window.append(v)
                        }
                    }
                }
                window.sort()
                smoothed[cell] = window[window.count / 2]
            }
            return FloorHeightField(cellSize: size, heights: smoothed)
        }

        private static func weightedMedian(_ list: [(y: Float, w: Float)]) -> Float {
            if list.count == 1 { return list[0].y }
            let sorted = list.sorted { $0.y < $1.y }
            let total = sorted.reduce(Float(0)) { $0 + $1.w }
            var acc: Float = 0
            for item in sorted {
                acc += item.w
                if acc >= total * 0.5 { return item.y }
            }
            return sorted[sorted.count / 2].y
        }

        /// Local floor height at `p` from the nearest populated cell within `maxRings` cells, or nil.
        /// Only X, Z are looked up: built from several storeys, this may be the height of another one than `p`'s.
        func height(near p: SIMD3<Float>, maxRings: Int = 4) -> Float? {
            guard !heights.isEmpty else { return nil }
            let cx = Int(Foundation.floor(p.x / cellSize))
            let cz = Int(Foundation.floor(p.z / cellSize))
            if let h = heights[GridCell(x: cx, z: cz)] { return h }
            guard maxRings > 0 else { return nil }
            for ring in 1...maxRings {
                var best: Float?
                var bestDistSq = Int.max
                for dx in -ring...ring {
                    for dz in -ring...ring where abs(dx) == ring || abs(dz) == ring {
                        if let h = heights[GridCell(x: cx + dx, z: cz + dz)] {
                            let d = dx * dx + dz * dz
                            if d < bestDistSq {
                                bestDistSq = d
                                best = h
                            }
                        }
                    }
                }
                if let best { return best }
            }
            return nil
        }
    }

    /// Visits grid cells whose centres fall inside the triangle's XZ footprint (or the centroid cell for
    /// triangles smaller than a cell), reporting the interpolated surface height and a sample weight.
    private static func forEachCoveredCell(
        _ tri: ExtractedTriangle,
        cellSize: Float,
        _ body: (GridCell, Float, Float) -> Void
    ) {
        let a = tri.a, b = tri.b, c = tri.c
        let minX = min(a.x, min(b.x, c.x)), maxX = max(a.x, max(b.x, c.x))
        let minZ = min(a.z, min(b.z, c.z)), maxZ = max(a.z, max(b.z, c.z))
        let x0 = Int(Foundation.floor(minX / cellSize)), x1 = Int(Foundation.floor(maxX / cellSize))
        let z0 = Int(Foundation.floor(minZ / cellSize)), z1 = Int(Foundation.floor(maxZ / cellSize))
        let centroid = tri.centroid
        let centroidCell = GridCell(
            x: Int(Foundation.floor(centroid.x / cellSize)),
            z: Int(Foundation.floor(centroid.z / cellSize))
        )
        if (x0 == x1 && z0 == z1) || (x1 - x0 + 1) * (z1 - z0 + 1) > 250_000 {
            body(centroidCell, centroid.y, tri.area)
            return
        }
        let v0x = b.x - a.x, v0z = b.z - a.z
        let v1x = c.x - a.x, v1z = c.z - a.z
        let det = v0x * v1z - v1x * v0z
        guard abs(det) > 1e-9 else {
            body(centroidCell, centroid.y, tri.area)
            return
        }
        let cellArea = cellSize * cellSize
        var hit = false
        for ix in x0...x1 {
            for iz in z0...z1 {
                let px = (Float(ix) + 0.5) * cellSize - a.x
                let pz = (Float(iz) + 0.5) * cellSize - a.z
                let u = (px * v1z - v1x * pz) / det
                let v = (v0x * pz - px * v0z) / det
                if u >= -1e-4 && v >= -1e-4 && u + v <= 1 + 1e-4 {
                    let y = a.y + u * (b.y - a.y) + v * (c.y - a.y)
                    body(GridCell(x: ix, z: iz), y, cellArea)
                    hit = true
                }
            }
        }
        if !hit {
            body(centroidCell, centroid.y, tri.area)
        }
    }

    /// Local floor elevation under `p`: the height field when it agrees with a floor cluster (±0.45m),
    /// otherwise the nearest floor cluster's base elevation.
    private func localFloorY(at p: SIMD3<Float>, floors: [FloorCluster], heightField: FloorHeightField) -> Float {
        let base = floors.min(by: { abs($0.baseElevationY - p.y) < abs($1.baseElevationY - p.y) })?.baseElevationY
        if let h = heightField.height(near: p) {
            guard let base else { return h }
            return abs(h - base) <= 0.45 ? h : base
        }
        return base ?? p.y
    }

    /// Pulls a floor vertex toward the local floor height with a continuous (piecewise-linear) response:
    /// offsets inside `floorPlanaritySnapBand` shrink by `floorPlanaritySnapFactor`, offsets beyond
    /// `2 × band` stay untouched, and the range in between blends linearly — no cliff at the band edge.
    private func snapFloorPoint(_ p: SIMD3<Float>, floors: [FloorCluster], heightField: FloorHeightField) -> SIMD3<Float> {
        guard !floors.isEmpty else { return p }
        let target = localFloorY(at: p, floors: floors, heightField: heightField)
        let d = p.y - target
        guard abs(d) <= 0.45 else { return p }
        return SIMD3(p.x, target + compressFloorOffset(d), p.z)
    }

    private func compressFloorOffset(_ d: Float) -> Float {
        let band = configuration.floorPlanaritySnapBand
        let factor = simd_clamp(configuration.floorPlanaritySnapFactor, 0, 1)
        guard band > 0, factor > 0 else { return d }
        let outlierCap = configuration.floorOutlierMaxOffset > 0 ? configuration.floorOutlierMaxOffset : band * 2
        let upper = max(band * 1.25, min(outlierCap, band * 2))
        let magnitude = abs(d)
        let kept: Float
        if magnitude <= band {
            kept = magnitude * (1 - factor)
        } else if magnitude >= upper {
            kept = magnitude
        } else {
            let k0 = band * (1 - factor)
            kept = k0 + (magnitude - band) * (upper - k0) / (upper - band)
        }
        return d < 0 ? -kept : kept
    }

    /// Floor heights of the storeys, to judge a triangle against the storey it is on.
    struct FloorLevels {
        /// Storey floor heights, ascending.
        let bases: [Float]
        /// Used without storeys.
        let fallback: Float

        init(floors: [FloorCluster], fallback: Float) {
            bases = floors.map(\.baseElevationY).sorted()
            self.fallback = fallback
        }

        /// Floor of the storey a point at height `y` belongs to: the highest storey floor at most 0.45 m above
        /// it (a little below a floor still counts as that floor), else the lowest one. One storey: always it.
        func base(under y: Float) -> Float {
            guard let lowest = bases.first else { return fallback }
            return bases.last { $0 <= y + 0.45 } ?? lowest
        }
    }

    // MARK: - Plane-backed Hole Filling (never beyond the scanned footprint)

    /// Fills LiDAR floor holes (under benches, dark carpet, doorway thresholds) with flat patches, but only
    /// where (1) the hole lies inside the morphological closing of the scanned floor + walked path, and
    /// (2) a PlaneDetection floor plane at the same local height covers it. Plane rectangles that reach
    /// outside the building are thereby ignored instead of becoming phantom walkable floor.
    private func buildPlaneHoleFills(
        planes: [CapturedFloorPlane],
        floorSource: [ExtractedTriangle],
        trajectory: [WalkedTrajectoryPoint],
        floors: [FloorCluster],
        heightField: (FloorCluster) -> FloorHeightField
    ) -> [ExtractedTriangle] {
        guard !planes.isEmpty, !floors.isEmpty, configuration.planeHoleFillRadius > 0 else { return [] }
        // One storey at a time (R3): storeys overlap in X, Z, so the 2nd floor's footprint must not close holes
        // of the 1st (or the other way round), and each patch takes its height from its own storey's floor.
        var fills: [ExtractedTriangle] = []
        for floor in floors {
            fills += buildPlaneHoleFills(
                planes: planes, floorSource: floorSource, trajectory: trajectory,
                floor: floor, floors: floors, heightField: heightField(floor)
            )
        }
        return fills
    }

    private func buildPlaneHoleFills(
        planes: [CapturedFloorPlane],
        floorSource: [ExtractedTriangle],
        trajectory: [WalkedTrajectoryPoint],
        floor: FloorCluster,
        floors: [FloorCluster],
        heightField: FloorHeightField
    ) -> [ExtractedTriangle] {
        let cell: Float = 0.2
        let nearest = { (y: Float) in floors.min { abs($0.baseElevationY - y) < abs($1.baseElevationY - y) }?.id }

        var occupied = Set<GridCell>()
        for tri in floorSource {
            guard !tri.isPlanePatch, !tri.isTrajectoryRibbon,
                  tri.normal.y >= configuration.floorNormalMinY,
                  tri.surfaceClass == .floor || tri.surfaceClass == .none else { continue }
            let cy = tri.centroid.y
            guard abs(floor.baseElevationY - cy) <= 0.45, nearest(cy) == floor.id else { continue }
            MeshCleaner.forEachCoveredCell(tri, cellSize: cell) { c, _, _ in
                occupied.insert(c)
            }
        }
        for point in trajectory where point.isOnStairs != true {
            let p = point.positionInMap
            guard nearest(p.y) == floor.id else { continue }
            occupied.insert(GridCell(x: Int(Foundation.floor(p.x / cell)), z: Int(Foundation.floor(p.z / cell))))
        }
        guard !occupied.isEmpty else { return [] }

        let r = max(1, Int(Foundation.ceil(configuration.planeHoleFillRadius / cell)))
        var disk: [(dx: Int, dz: Int)] = []
        for dx in -r...r {
            for dz in -r...r where dx * dx + dz * dz <= r * r {
                disk.append((dx, dz))
            }
        }
        var dilated = Set<GridCell>()
        dilated.reserveCapacity(occupied.count * 2)
        for c in occupied {
            for o in disk {
                dilated.insert(GridCell(x: c.x + o.dx, z: c.z + o.dz))
            }
        }

        let quads: [(corners: [SIMD2<Float>], y: Float, plane: CapturedFloorPlane)] = planes.map { plane in
            let cs = plane.worldCorners
            let meanY = cs.reduce(Float(0)) { $0 + $1.y } / Float(max(1, cs.count))
            return (cs.map { SIMD2($0.x, $0.z) }, meanY, plane)
        }
        // P2: inside the plane's real shape where stored, else inside its rectangle.
        func covers(_ q: (corners: [SIMD2<Float>], y: Float, plane: CapturedFloorPlane), _ xz: SIMD2<Float>) -> Bool {
            guard pointInConvexPolygon(xz, q.corners) else { return false }
            return configuration.usePlaneShapes ? (q.plane.containsXZ(xz) ?? true) : true
        }

        var fills: [ExtractedTriangle] = []
        for c in dilated where !occupied.contains(c) {
            // Morphological closing = erosion of the dilation: keeps holes/notches, never grows outward.
            var isClosed = true
            for o in disk where !dilated.contains(GridCell(x: c.x + o.dx, z: c.z + o.dz)) {
                isClosed = false
                break
            }
            guard isClosed else { continue }

            let cx = (Float(c.x) + 0.5) * cell
            let cz = (Float(c.z) + 0.5) * cell
            let probe = SIMD3<Float>(cx, floor.baseElevationY, cz)
            guard let h = heightField.height(near: probe) else { continue }
            let xz = SIMD2(cx, cz)
            guard quads.contains(where: { abs($0.y - h) <= 0.10 && covers($0, xz) }) else {
                continue
            }

            let x0 = Float(c.x) * cell, x1 = x0 + cell
            let z0 = Float(c.z) * cell, z1 = z0 + cell
            let p00 = SIMD3(x0, h, z0), p10 = SIMD3(x1, h, z0)
            let p11 = SIMD3(x1, h, z1), p01 = SIMD3(x0, h, z1)
            appendUpwardTriangle(p00, p10, p11, surfaceClass: .floor, isPlanePatch: true,
                                 isTrajectoryRibbon: false, isHoleFill: true, into: &fills)
            appendUpwardTriangle(p00, p11, p01, surfaceClass: .floor, isPlanePatch: true,
                                 isTrajectoryRibbon: false, isHoleFill: true, into: &fills)
        }
        return fills
    }

    private func pointInConvexPolygon(_ p: SIMD2<Float>, _ poly: [SIMD2<Float>]) -> Bool {
        guard poly.count >= 3 else { return false }
        var sign: Float = 0
        for i in 0..<poly.count {
            let a = poly[i]
            let b = poly[(i + 1) % poly.count]
            let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)
            if abs(cross) < 1e-6 { continue }
            if sign == 0 {
                sign = cross
            } else if (cross > 0) != (sign > 0) {
                return false
            }
        }
        return true
    }

    // MARK: - Floor Clustering & Walkable Samples

    private func clusterFloors(
        from floorTriangles: [ExtractedTriangle],
        walkedTrajectory: [WalkedTrajectoryPoint]
    ) -> (floors: [FloorCluster], rejected: Int) {
        guard !floorTriangles.isEmpty else { return ([], 0) }
        let bucketSize = max(0.05, configuration.elevationBucketSize)
        var histogram: [Int: (weightedY: Float, area: Float)] = [:]

        for tri in floorTriangles {
            let y = tri.centroid.y
            let bucket = Int(Foundation.floor(y / bucketSize))
            let current = histogram[bucket] ?? (0, 0)
            histogram[bucket] = (current.weightedY + y * tri.area, current.area + tri.area)
        }

        let sortedBuckets = histogram
            .map { (bucket: $0.key, meanY: $0.value.weightedY / max(1e-5, $0.value.area), area: $0.value.area) }
            .sorted { $0.area > $1.area }

        var peaks: [(meanY: Float, area: Float)] = []
        for candidate in sortedBuckets {
            if let existingIdx = peaks.firstIndex(where: { abs($0.meanY - candidate.meanY) < configuration.minFloorSeparationY }) {
                let existing = peaks[existingIdx]
                if abs(existing.meanY - candidate.meanY) <= 0.45 {
                    let combinedArea = existing.area + candidate.area
                    let weightedY = (existing.meanY * existing.area + candidate.meanY * candidate.area) / combinedArea
                    peaks[existingIdx] = (weightedY, combinedArea)
                }
            } else if candidate.area >= 0.5 || peaks.isEmpty {
                peaks.append((candidate.meanY, candidate.area))
            }
        }

        // Reject spurious peaks: too little area (ceiling fixtures, cabinet tops) or, when a walked
        // trajectory exists, no walked sample anywhere near that elevation.
        let allPeaks = peaks
        peaks = peaks.filter { $0.area >= configuration.minFloorClusterArea }
        if !walkedTrajectory.isEmpty {
            let supported = peaks.filter { peak in
                walkedTrajectory.contains { abs($0.positionInMap.y - peak.meanY) <= 0.6 }
            }
            if !supported.isEmpty { peaks = supported }
        }
        if peaks.isEmpty, let largest = allPeaks.max(by: { $0.area < $1.area }) {
            peaks = [largest]
        }
        let rejected = allPeaks.count - peaks.count

        peaks.sort { $0.meanY < $1.meanY }
        let clusters = peaks.enumerated().map { index, peak in
            let floorNumber = index + 1
            return FloorCluster(
                id: floorNumber,
                label: "\(floorNumber)楼",
                baseElevationY: peak.meanY,
                minY: peak.meanY - 0.85,
                maxY: peak.meanY + 2.15,
                estimatedArea: peak.area
            )
        }
        return (clusters, rejected)
    }

    private func buildWalkableSamples(
        from triangles: [ExtractedTriangle],
        floors: [FloorCluster],
        rooms: [SavedRoomSummary],
        heightField: FloorHeightField
    ) -> [WalkableSample] {
        guard !floors.isEmpty else { return [] }
        let obstacleCellSize: Float = 0.15
        let clearanceCells = max(1, Int(Foundation.ceil(configuration.obstacleClearanceRadius / obstacleCellSize)))
        let sampleStep = max(0.2, configuration.sampleGridStep)

        var obstacleCellsByFloor: [Int: Set<GridCell>] = [:]
        for tri in triangles {
            let centroid = tri.centroid
            guard let floorCluster = floors.first(where: {
                centroid.y >= $0.baseElevationY + configuration.minObstacleHeightAboveFloor &&
                centroid.y <= $0.baseElevationY + configuration.maxObstacleHeightAboveFloor
            }) else { continue }

            let isObstacle = tri.normal.y < 0.72 || tri.surfaceClass.isStaticObstacleClass
            guard isObstacle else { continue }

            for point in [tri.a, tri.b, tri.c, centroid] {
                let cell = GridCell(
                    x: Int(Foundation.floor(point.x / obstacleCellSize)),
                    z: Int(Foundation.floor(point.z / obstacleCellSize))
                )
                obstacleCellsByFloor[floorCluster.id, default: []].insert(cell)
            }
        }

        var sampledCellsByFloor: [Int: Set<GridCell>] = [:]
        var results: [WalkableSample] = []

        for tri in triangles {
            guard tri.normal.y >= configuration.floorNormalMinY,
                  tri.surfaceClass == .floor || tri.surfaceClass == .none || tri.isPlanePatch else {
                continue
            }
            let centroid = tri.centroid
            guard let floorCluster = floors.first(where: { abs(centroid.y - $0.baseElevationY) <= 0.45 }) else {
                continue
            }

            let obsCell = GridCell(
                x: Int(Foundation.floor(centroid.x / obstacleCellSize)),
                z: Int(Foundation.floor(centroid.z / obstacleCellSize))
            )
            if isNearObstacle(obsCell, obstacles: obstacleCellsByFloor[floorCluster.id] ?? [], radiusCells: clearanceCells) {
                continue
            }

            let sampleCell = GridCell(
                x: Int(Foundation.floor(centroid.x / sampleStep)),
                z: Int(Foundation.floor(centroid.z / sampleStep))
            )
            if sampledCellsByFloor[floorCluster.id, default: []].insert(sampleCell).inserted {
                let groundY = localFloorY(at: centroid, floors: [floorCluster], heightField: heightField)
                let pos = SIMD3(centroid.x, groundY, centroid.z)
                let roomID = rooms.first(where: { $0.contains(pos) })?.id
                results.append(WalkableSample(floorID: floorCluster.id, position: pos, roomID: roomID))
            }
        }

        return results
    }

    private func isNearObstacle(_ center: GridCell, obstacles: Set<GridCell>, radiusCells: Int) -> Bool {
        guard !obstacles.isEmpty else { return false }
        let radiusSq = radiusCells * radiusCells
        for dx in -radiusCells...radiusCells {
            for dz in -radiusCells...radiusCells {
                if dx * dx + dz * dz > radiusSq { continue }
                if obstacles.contains(GridCell(x: center.x + dx, z: center.z + dz)) {
                    return true
                }
            }
        }
        return false
    }

    private func matchFloorID(forY y: Float, floors: [FloorCluster]) -> Int {
        floors.min(by: { abs($0.baseElevationY - y) < abs($1.baseElevationY - y) })?.id ?? 1
    }
}
