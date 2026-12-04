import Foundation
import simd

/// Cleans captured ARKit meshes and floor planes into:
/// 1) 6 semantic smooth-shaded visual layers (RoomPlan-style inspection & export),
/// 2) floating debris removal via connected-component area filtering,
/// 3) doorway-carved NavMesh buffers + occlusion buffers + walkable samples.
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
        /// Half-width of the floor ribbon patched beneath the walked trajectory to close LiDAR doorway holes.
        public var trajectoryFloorHalfWidth: Float
        /// Voxel size (meters) for detailed visual layers (furniture, doors/windows, stairs); 0 disables clustering.
        public var visualDecimationVoxelSize: Float
        /// Voxel size (meters) for broad flat structural layers (floor, wall, ceiling); 0 falls back to `visualDecimationVoxelSize`.
        public var visualStructuralVoxelSize: Float
        /// Horizontal cutaway height above the top floor level for trimming jagged upper wall fringes (0 disables).
        public var visualTopCutHeightAboveFloor: Float
        /// Isolated stairs components smaller than this area (m²) are reclassified as furniture/floor.
        public var minStairsComponentArea: Float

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
            trajectoryFloorHalfWidth: Float = 0.25,
            visualDecimationVoxelSize: Float = 0.025,
            visualStructuralVoxelSize: Float = 0.08,
            visualTopCutHeightAboveFloor: Float = 2.35,
            minStairsComponentArea: Float = 0.35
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
            self.trajectoryFloorHalfWidth = trajectoryFloorHalfWidth
            self.visualDecimationVoxelSize = visualDecimationVoxelSize
            self.visualStructuralVoxelSize = visualStructuralVoxelSize
            self.visualTopCutHeightAboveFloor = visualTopCutHeightAboveFloor
            self.minStairsComponentArea = minStairsComponentArea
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

        // Merge strictly validated horizontal PlaneDetectionProvider floor/stairs patches
        // (guards against rotated/vertical extent planes both live and in previously saved maps).
        var validPlanes: [CapturedFloorPlane] = []
        validPlanes.reserveCapacity(planes.count)
        for plane in planes {
            guard isValidHorizontalPlane(plane) else { continue }
            validPlanes.append(plane)
            let corners = plane.worldCorners
            let surfaceClass: SemanticSurfaceClass = plane.isStairs ? .stairs : .floor
            let minNormalY: Float = plane.isStairs ? 0.35 : configuration.floorNormalMinY
            appendUpwardTriangle(
                corners[0], corners[1], corners[2],
                surfaceClass: surfaceClass,
                isPlanePatch: true,
                isTrajectoryRibbon: false,
                minAbsNormalY: minNormalY,
                into: &rawTriangles
            )
            appendUpwardTriangle(
                corners[0], corners[2], corners[3],
                surfaceClass: surfaceClass,
                isPlanePatch: true,
                isTrajectoryRibbon: false,
                minAbsNormalY: minNormalY,
                into: &rawTriangles
            )
        }

        // Cluster primary floor elevation before floating debris pruning & trajectory floor patching.
        let floorCandidates = rawTriangles.filter { tri in
            tri.normal.y >= configuration.floorNormalMinY &&
            (tri.surfaceClass == .floor || tri.surfaceClass == .none || tri.isPlanePatch)
        }
        let floors = clusterFloors(from: floorCandidates)
        let primaryFloorY = floors.first?.baseElevationY ?? walkedTrajectory.first?.positionInMap.y ?? 0

        // Prune small disconnected floating LiDAR debris chunks (area < minFloatingComponentArea).
        let (denoisedTriangles, removedNoiseTriangles) = removeFloatingDebris(
            rawTriangles,
            primaryFloorY: primaryFloorY
        )

        // Reclassify small isolated false-positive stairs islands (< minStairsComponentArea) to furniture/floor.
        let (reclassifiedTriangles, reclassifiedStairsTriangles) = reclassifySmallStairsIslands(
            denoisedTriangles,
            primaryFloorY: primaryFloorY
        )

        var workingTriangles = reclassifiedTriangles

        // Append subtle floor ribbon beneath walked trajectory so doorway thresholds never sever the floor.
        let trajectorySegments = buildTrajectorySegments(from: walkedTrajectory)
        for seg in trajectorySegments {
            appendTrajectoryFloorRibbon(from: seg.start, to: seg.end, into: &workingTriangles)
        }

        // Partition into 6 semantic visual layers + NavMesh buffers + Occlusion buffers + FloorTriangles.
        var layerBuckets: [MapVisualLayer: [ExtractedTriangle]] = [:]
        var navVertices: [SIMD3<Float>] = []
        var navIndices: [UInt32] = []
        var occVertices: [SIMD3<Float>] = []
        var occIndices: [UInt32] = []
        var floorTriangles: [FloorTriangle] = []
        var totalFloorArea: Float = 0
        var rawVisualTriangleCount = 0

        var boundsMin = SIMD3<Float>(repeating: Float.greatestFiniteMagnitude)
        var boundsMax = SIMD3<Float>(repeating: -Float.greatestFiniteMagnitude)
        var hasVisualBounds = false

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
            let layer = visualLayer(for: tri, primaryFloorY: primaryFloorY)
            return (layer == .floor && tri.normal.y >= configuration.floorNormalMinY) ? (acc + tri.area) : acc
        }
        let includePlanePatchesInVisual = (realScannedFloorArea < 0.5)

        for tri in workingTriangles {
            let layer = visualLayer(for: tri, primaryFloorY: primaryFloorY)

            // Exclude synthetic trajectory ribbon (and coarse plane bounding boxes when real floor exists)
            // from visual layers so 3D miniatures and exported USDZ stay crisp and wall-bounded.
            if !tri.isTrajectoryRibbon && (!tri.isPlanePatch || includePlanePatchesInVisual) {
                rawVisualTriangleCount += 1
                if let topCutY = visualTopCutY, layer != .ceiling && layer != .stairs {
                    let clipped = clipTriangleBelowMaxY(tri, maxY: topCutY)
                    if !clipped.isEmpty {
                        layerBuckets[layer, default: []].append(contentsOf: clipped)
                        for cTri in clipped {
                            for p in [cTri.a, cTri.b, cTri.c] {
                                boundsMin = simd_min(boundsMin, p)
                                boundsMax = simd_max(boundsMax, p)
                                hasVisualBounds = true
                            }
                        }
                    }
                } else {
                    layerBuckets[layer, default: []].append(tri)
                    if layer != .ceiling {
                        for p in [tri.a, tri.b, tri.c] {
                            boundsMin = simd_min(boundsMin, p)
                            boundsMax = simd_max(boundsMax, p)
                            hasVisualBounds = true
                        }
                    }
                }
            }

            // Build occlusion geometry (walls + floors + stairs; avoid protruding coarse plane quads).
            let includeInOcclusion = !tri.isTrajectoryRibbon &&
                (!tri.isPlanePatch || includePlanePatchesInVisual) &&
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

            // Build NavMesh geometry (exclude ceilings/doors + carve doorway obstacles intruding on walked trajectory).
            let skipForNav: Bool
            if configuration.excludeCeilingFromNavMesh && (layer == .ceiling || (!floors.isEmpty && tri.centroid.y > navCeilingCutoffY && layer != .stairs)) {
                skipForNav = true
            } else if configuration.excludeDoorsFromNavMesh && tri.surfaceClass == .door {
                skipForNav = true
            } else if layer != .floor && layer != .stairs && !tri.isTrajectoryRibbon &&
                        isCarvedByWalkedTrajectory(tri, segments: trajectorySegments) {
                skipForNav = true
            } else {
                skipForNav = false
            }

            if !skipForNav {
                let navBase = UInt32(navVertices.count)
                navVertices.append(tri.a)
                navVertices.append(tri.b)
                navVertices.append(tri.c)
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
            totalFloorArea = validPlanes.reduce(0) { $0 + $1.area }
        }

        // Decimate visual layers (structural 8cm for flat floor/wall/ceiling, fine 2.5cm for furniture/doors/stairs)
        // + crease-preserving indexed vertex sharing.
        var layeredMeshes: [MapVisualLayer: SmoothMeshBuffers] = [:]
        var optimizedVisualTriangleCount = 0
        var optimizedVisualVertexCount = 0
        for layer in MapVisualLayer.allCases {
            if let bucket = layerBuckets[layer], !bucket.isEmpty {
                let pinY: Float? = (layer != .ceiling && layer != .stairs) ? visualTopCutY : nil
                let isBroadStructural = (layer == .floor || layer == .wall || layer == .ceiling)
                let voxelSize: Float = isBroadStructural && configuration.visualStructuralVoxelSize > 0
                    ? configuration.visualStructuralVoxelSize
                    : configuration.visualDecimationVoxelSize
                let smooth = buildSmoothMeshBuffers(from: bucket, voxelSize: voxelSize, topCutY: pinY)
                if !smooth.isEmpty {
                    layeredMeshes[layer] = smooth
                    optimizedVisualTriangleCount += smooth.triangleCount
                    optimizedVisualVertexCount += smooth.vertices.count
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
            rooms: rooms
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
            reclassifiedStairsTriangles: reclassifiedStairsTriangles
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

    private func visualLayer(for tri: ExtractedTriangle, primaryFloorY: Float) -> MapVisualLayer {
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
        case .door, .window:
            return .doorWindow
        case .stairs:
            return .stairs
        case .ceiling:
            return .ceiling
        case .table, .seat, .bed, .cabinet, .homeAppliance, .tv, .plant:
            return .furniture
        case .none:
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

    /// Performs voxel vertex clustering (visual decimation) followed by crease-preserving
    /// indexed smooth vertex deduplication so flat/smooth surfaces share one vertex index while
    /// sharp corners (>50°) remain crisp.
    private func buildSmoothMeshBuffers(
        from triangles: [ExtractedTriangle],
        voxelSize: Float,
        topCutY: Float? = nil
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

        // Second pass: deduplicate collapsed/overlapping triangles & compute fresh normals.
        var seenTris: Set<CellTriKey> = []
        seenTris.reserveCapacity(mappedRawIndices.count)
        var clusteredTris: [ClusteredTriangle] = []
        clusteredTris.reserveCapacity(mappedRawIndices.count)

        var incidentByCell: [[(triIdx: Int, cornerIdx: Int)]] = Array(repeating: [], count: cellCount)

        for (c0, c1, c2) in mappedRawIndices {
            let triKey = CellTriKey(c0, c1, c2)
            guard seenTris.insert(triKey).inserted else { continue }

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
                    isTrajectoryRibbon: tri.isTrajectoryRibbon
                )
            )
        }
        return clipped
    }

    /// Reclassifies isolated small false-positive `.stairs` patches (e.g. cardboard boxes / baseboards)
    /// into `.floor` or `.table` (furniture) so spurious orange speckles don't clutter single-floor maps.
    private func reclassifySmallStairsIslands(
        _ triangles: [ExtractedTriangle],
        primaryFloorY: Float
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
                    (tri.normal.y >= configuration.floorNormalMinY && abs(tri.centroid.y - primaryFloorY) <= 0.35)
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

    // MARK: - Floating Debris Pruning (Connected Components via Union-Find)

    private func removeFloatingDebris(
        _ triangles: [ExtractedTriangle],
        primaryFloorY: Float
    ) -> (kept: [ExtractedTriangle], removedCount: Int) {
        let count = triangles.count
        guard count > 0, configuration.minFloatingComponentArea > 0 else {
            return (triangles, 0)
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

        for idx in 0..<count {
            let root = find(idx)
            let tri = triangles[idx]
            componentArea[root, default: 0] += tri.area
            if tri.isPlanePatch || tri.minY <= primaryFloorY + 0.30 || tri.surfaceClass == .floor {
                componentTouchesFloor[root] = true
            }
        }

        var kept: [ExtractedTriangle] = []
        kept.reserveCapacity(count)
        var removed = 0

        for idx in 0..<count {
            let root = find(idx)
            let area = componentArea[root] ?? 0
            let grounded = componentTouchesFloor[root] ?? false
            if !grounded && area < configuration.minFloatingComponentArea {
                removed += 1
            } else {
                kept.append(triangles[idx])
            }
        }

        return (kept, removed)
    }

    // MARK: - Walked Trajectory Doorway Carving & Floor Ribbon

    private struct TrajectorySegment {
        let start: SIMD3<Float>
        let end: SIMD3<Float>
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

    private func isCarvedByWalkedTrajectory(
        _ tri: ExtractedTriangle,
        segments: [TrajectorySegment]
    ) -> Bool {
        guard !segments.isEmpty else { return false }
        let c = tri.centroid
        let radiusSq = configuration.trajectoryCarveRadius * configuration.trajectoryCarveRadius

        for seg in segments {
            let minSegY = min(seg.start.y, seg.end.y) + 0.12
            let maxSegY = max(seg.start.y, seg.end.y) + 1.85
            guard c.y >= minSegY && c.y <= maxSegY else { continue }

            let dSq = horizontalDistanceSquaredToSegment(point: c, a: seg.start, b: seg.end)
            if dSq <= radiusSq {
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
        into list: inout [ExtractedTriangle]
    ) {
        let dx = b.x - a.x
        let dz = b.z - a.z
        let horizLen = hypot(dx, dz)
        guard horizLen > 0.05 else { return }
        let right = SIMD3<Float>(-dz / horizLen, 0, dx / horizLen) * configuration.trajectoryFloorHalfWidth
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
                    isTrajectoryRibbon: isTrajectoryRibbon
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
                    isTrajectoryRibbon: isTrajectoryRibbon
                )
            )
        }
    }

    // MARK: - Floor Clustering & Walkable Samples

    private func clusterFloors(from floorTriangles: [ExtractedTriangle]) -> [FloorCluster] {
        guard !floorTriangles.isEmpty else { return [] }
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

        peaks.sort { $0.meanY < $1.meanY }
        return peaks.enumerated().map { index, peak in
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
    }

    private func buildWalkableSamples(
        from triangles: [ExtractedTriangle],
        floors: [FloorCluster],
        rooms: [SavedRoomSummary]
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
                let pos = SIMD3(centroid.x, floorCluster.baseElevationY, centroid.z)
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
