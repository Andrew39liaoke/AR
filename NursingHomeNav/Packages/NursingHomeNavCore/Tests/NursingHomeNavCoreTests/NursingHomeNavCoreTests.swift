import Foundation
import simd
import Testing
@testable import NursingHomeNavCore

struct MeshCleanerTests {
    @Test("Cleans ceiling/door for NavMesh, builds 6 smooth semantic layers, prunes floating debris, and carves doorways")
    func cleansLayersDebrisAndDoorways() {
        let vertices: [SIMD3<Float>] = [
            // Floor (0..3): 10m x 10m at y = 0
            SIMD3(0, 0, 0), SIMD3(0, 0, 10), SIMD3(10, 0, 10), SIMD3(10, 0, 0),
            // Ceiling (4..7) at y = 2.8 facing down
            SIMD3(0, 2.8, 0), SIMD3(10, 2.8, 0), SIMD3(10, 2.8, 10), SIMD3(0, 2.8, 10),
            // Wall along x = 0 (8..11)
            SIMD3(0, 0, 0), SIMD3(0, 2.5, 0), SIMD3(0, 2.5, 10), SIMD3(0, 0, 10),
            // Door across x = 5 (12..15)
            SIMD3(5, 0, 4), SIMD3(5, 2.0, 4), SIMD3(5, 2.0, 5), SIMD3(5, 0, 5),
            // Floating tiny LiDAR noise triangle at y = 1.5, area ~0.005 m² (16..18)
            SIMD3(3.0, 1.5, 3.0), SIMD3(3.1, 1.5, 3.0), SIMD3(3.0, 1.6, 3.0),
            // Bloated doorframe obstacle misclassified as wall right on walked path (19..22)
            SIMD3(5.0, 0.2, 4.3), SIMD3(5.0, 1.6, 4.3), SIMD3(5.0, 1.6, 4.7), SIMD3(5.0, 0.2, 4.7)
        ]
        let indices: [UInt32] = [
            0, 1, 2, 0, 2, 3,          // floor (2)
            4, 5, 6, 4, 6, 7,          // ceiling (2)
            8, 9, 10, 8, 10, 11,       // wall (2)
            12, 13, 14, 12, 14, 15,    // door (2)
            16, 17, 18,                // floating tiny debris (1)
            19, 20, 21, 19, 21, 22     // doorframe bloat right in walked doorway (2)
        ]
        let classifications: [UInt8] = [
            SemanticSurfaceClass.floor.rawValue, SemanticSurfaceClass.floor.rawValue,
            SemanticSurfaceClass.ceiling.rawValue, SemanticSurfaceClass.ceiling.rawValue,
            SemanticSurfaceClass.wall.rawValue, SemanticSurfaceClass.wall.rawValue,
            SemanticSurfaceClass.door.rawValue, SemanticSurfaceClass.door.rawValue,
            SemanticSurfaceClass.none.rawValue,
            SemanticSurfaceClass.wall.rawValue, SemanticSurfaceClass.wall.rawValue
        ]

        let chunk = CapturedMeshChunk(
            id: UUID(),
            vertices: vertices,
            triangleIndices: indices,
            faceClassifications: classifications
        )
        let plane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [
                SIMD3(10, 0.01, 0), SIMD3(10, 0.01, 4), SIMD3(12, 0.01, 4), SIMD3(12, 0.01, 0)
            ],
            elevationY: 0.01,
            width: 2,
            depth: 4,
            isStairs: false
        )
        // User physically walked straight through x=4.0 -> x=6.0 along z=4.5
        let walkedTrajectory = [
            WalkedTrajectoryPoint(positionInMap: SIMD3(4.0, 0, 4.5)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(5.0, 0, 4.5)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(6.0, 0, 4.5))
        ]

        let cleaned = MeshCleaner().clean(
            chunks: [chunk],
            planes: [plane],
            walkedTrajectory: walkedTrajectory
        )

        #expect(cleaned.removedNoiseTriangles == 1)
        #expect(cleaned.floors.count == 1)
        #expect(abs(cleaned.floors[0].baseElevationY - 0.0) < 0.05)

        // Visual semantic layers preserved cleanly with indexed smooth normals and 2.35m top-cut.
        // Coarse PlaneDetection quads stay out of the visual floor layer when real floor mesh exists
        // (while still participating in NavMesh hole-filling).
        #expect((cleaned.layeredMeshes[.floor]?.triangleCount ?? 0) == 2)      // 2 real scanned floor
        #expect((cleaned.layeredMeshes[.floor]?.vertices.count ?? 0) == 4)     // 4 shared indexed vertices (not 6!)
        // Main 2.5m wall clipped flat at 2.35m (3 tris) + 2 doorframe tris = 5 visual wall triangles.
        #expect((cleaned.layeredMeshes[.wall]?.triangleCount ?? 0) == 5)
        #expect((cleaned.layeredMeshes[.wall]?.vertices.allSatisfy { $0.y <= 2.351 }) == true)
        #expect((cleaned.layeredMeshes[.door]?.triangleCount ?? 0) == 2)       // 2 door faces visually kept
        #expect((cleaned.layeredMeshes[.ceiling]?.triangleCount ?? 0) == 2)

        // Every smooth vertex normal must be normalized and every index must be in bounds.
        if let floorMesh = cleaned.layeredMeshes[.floor] {
            #expect(floorMesh.normals.count == floorMesh.vertices.count)
            #expect(floorMesh.normals.allSatisfy { abs(simd_length($0) - 1.0) < 1e-3 })
            #expect(floorMesh.triangleIndices.allSatisfy { Int($0) < floorMesh.vertices.count })
        }

        // NavMesh buffers: ceiling (2), door (2), and walked-doorframe bloat (2) are all carved/excluded.
        // The plane rectangle lies entirely OUTSIDE the scanned floor (x 10..12), so it must not become
        // phantom walkable floor: 2 main floor + 2 main wall + 4 walked floor ribbon = 8 triangles remain.
        #expect(cleaned.navMeshBuffers.triangleCount == 8)
        #expect(cleaned.planeHoleFillArea == 0)
        #expect(cleaned.navMeshBuffers.vertices.allSatisfy { $0.x <= 10.01 })
    }

    @Test("Decimates dense 1cm mesh via 2.5cm clustering, shares smooth indices, preserves 90° creases, clips wall tops, and reclassifies tiny false stairs")
    func decimatesIndexesClipsAndCleansStairs() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []

        // 1. Dense 1m x 1m floor subdivided into 100 x 100 = 20,000 tiny 1cm triangles at y = 0.
        let steps = 100
        let cell: Float = 0.01
        for iz in 0...steps {
            for ix in 0...steps {
                vertices.append(SIMD3(Float(ix) * cell, 0, Float(iz) * cell))
            }
        }
        let stride = steps + 1
        for iz in 0..<steps {
            for ix in 0..<steps {
                let i0 = UInt32(iz * stride + ix)
                let i1 = UInt32((iz + 1) * stride + ix)
                let i2 = UInt32((iz + 1) * stride + (ix + 1))
                let i3 = UInt32(iz * stride + (ix + 1))
                indices.append(contentsOf: [i0, i1, i2, i0, i2, i3])
                classes.append(SemanticSurfaceClass.floor.rawValue)
                classes.append(SemanticSurfaceClass.floor.rawValue)
            }
        }

        // 2. Jagged 3.2m tall wall (should be flat-clipped cleanly at 2.35m) with a 90° corner.
        let wBase = UInt32(vertices.count)
        vertices.append(contentsOf: [
            SIMD3(0, 0, 0), SIMD3(0, 3.2, 0), SIMD3(0, 3.2, 1), SIMD3(0, 0, 1),
            SIMD3(1, 0, 0), SIMD3(1, 3.2, 0)
        ])
        indices.append(contentsOf: [
            wBase, wBase + 1, wBase + 2, wBase, wBase + 2, wBase + 3,       // wall along X=0 (normal +X)
            wBase, wBase + 4, wBase + 5, wBase, wBase + 5, wBase + 1        // perpendicular wall along Z=0 (normal +Z)
        ])
        classes.append(contentsOf: Array(repeating: SemanticSurfaceClass.wall.rawValue, count: 4))

        // 3. Grounded tiny false-positive stairs patch (0.25m x 0.25m cardboard box edge -> area 0.0625 m² < 0.35 m²).
        let sBase = UInt32(vertices.count)
        vertices.append(contentsOf: [
            SIMD3(0.5, 0.05, 0.5), SIMD3(0.5, 0.30, 0.5), SIMD3(0.75, 0.30, 0.5), SIMD3(0.75, 0.05, 0.5)
        ])
        indices.append(contentsOf: [sBase, sBase + 1, sBase + 2, sBase, sBase + 2, sBase + 3])
        classes.append(contentsOf: [SemanticSurfaceClass.stairs.rawValue, SemanticSurfaceClass.stairs.rawValue])

        let chunk = CapturedMeshChunk(
            id: UUID(),
            vertices: vertices,
            triangleIndices: indices,
            faceClassifications: classes
        )
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [])

        // Dense 20,000 floor triangles decimate significantly & share vertices via indexing.
        let floorMesh = cleaned.layeredMeshes[.floor]
        #expect(floorMesh != nil)
        #expect((floorMesh?.triangleCount ?? 20000) < 6000)
        #expect((floorMesh?.vertices.count ?? 999999) < (floorMesh?.triangleIndices.count ?? 0) / 2)
        #expect(cleaned.visualTriangleReductionPercent >= 65)

        // Wall top clipped flat at 2.35m and corner vertices split across 90° crease.
        let wallMesh = cleaned.layeredMeshes[.wall]
        #expect(wallMesh != nil)
        #expect(wallMesh?.vertices.allSatisfy { $0.y <= 2.351 } == true)
        #expect(cleaned.boundsMax.y <= 2.351)

        // Tiny false stairs patch was reclassified out of `.stairs` into `.furniture`.
        #expect(cleaned.reclassifiedStairsTriangles == 2)
        #expect(cleaned.layeredMeshes[.stairs] == nil)
        #expect((cleaned.layeredMeshes[.furniture]?.triangleCount ?? 0) >= 2)

        // Underlying NavMesh still preserves full un-decimated floor triangles (>= 20,000).
        #expect(cleaned.navMeshBuffers.triangleCount >= 20000)
    }

    @Test("Splits doors from oversized glass partitions, exports translucent Window material, and only carves traversed doors from NavMesh")
    func separatesDoorsFromGlassAndCarvesOnlyTraversedDoors() {
        let vertices: [SIMD3<Float>] = [
            // Floor 10m x 10m at y=0 (0..3)
            SIMD3(0, 0, 0), SIMD3(0, 0, 10), SIMD3(10, 0, 10), SIMD3(10, 0, 0),
            // Door A (traversed by walked trajectory at x=5, z=4..5, area=2m²) (4..7)
            SIMD3(5, 0, 4), SIMD3(5, 2.0, 4), SIMD3(5, 2.0, 5), SIMD3(5, 0, 5),
            // Door B (un-traversed closed door at x=8, z=1..2, area=2m²) (8..11)
            SIMD3(8, 0, 1), SIMD3(8, 2.0, 1), SIMD3(8, 2.0, 2), SIMD3(8, 0, 2),
            // Oversized glass partition misclassified as .door (5m x 2.2m = 11m² > 6.5m²) at x=9.5 (12..15)
            SIMD3(9.5, 0, 2), SIMD3(9.5, 2.2, 2), SIMD3(9.5, 2.2, 7), SIMD3(9.5, 0, 7),
            // Elevated window panel misclassified as .door (bottom at y=0.9m > 0.45m) (16..19)
            SIMD3(2, 0.9, 0), SIMD3(2, 2.0, 0), SIMD3(4, 2.0, 0), SIMD3(4, 0.9, 0)
        ]
        let indices: [UInt32] = [
            0, 1, 2, 0, 2, 3,
            4, 5, 6, 4, 6, 7,
            8, 9, 10, 8, 10, 11,
            12, 13, 14, 12, 14, 15,
            16, 17, 18, 16, 18, 19
        ]
        let classes: [UInt8] = [
            SemanticSurfaceClass.floor.rawValue, SemanticSurfaceClass.floor.rawValue,
            SemanticSurfaceClass.door.rawValue, SemanticSurfaceClass.door.rawValue,
            SemanticSurfaceClass.door.rawValue, SemanticSurfaceClass.door.rawValue,
            SemanticSurfaceClass.door.rawValue, SemanticSurfaceClass.door.rawValue,
            SemanticSurfaceClass.door.rawValue, SemanticSurfaceClass.door.rawValue
        ]
        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        // User walked ONLY through Door A (x=4 -> x=6 at z=4.5).
        let trajectory = [
            WalkedTrajectoryPoint(positionInMap: SIMD3(4.0, 0, 4.5)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(5.0, 0, 4.5)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(6.0, 0, 4.5))
        ]

        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [], walkedTrajectory: trajectory)

        // Door A + Door B stay in `.door` (4 tris); oversized partition + elevated window move to `.window` (4 tris).
        #expect(cleaned.reclassifiedWindowTriangles == 4)
        #expect((cleaned.layeredMeshes[.door]?.triangleCount ?? 0) == 4)
        #expect((cleaned.layeredMeshes[.window]?.triangleCount ?? 0) == 4)

        // NavMesh: 2 floor + 4 walked floor ribbon + 2 un-traversed Door B + 2 glass partition + 2 window = 12 tris.
        // Only traversed Door A (2 tris) was safely carved!
        #expect(cleaned.navMeshBuffers.triangleCount == 12)

        // Exported USDA must emit semi-transparent Mat_Window with opacity 0.42.
        let usda = MapModelExporter().buildUSDA(mapName: "GlassCheck", cleaned: cleaned, pois: [])
        #expect(usda.contains("def Material \"Mat_Window\""))
        #expect(usda.contains("float inputs:opacity = 0.42"))
        #expect(usda.contains("def Mesh \"Door\""))
        #expect(usda.contains("def Mesh \"Window\""))
    }

    @Test("Cleans floor height outliers, snaps floor ripples flat, applies Taubin smoothing, and prunes far glass-bleed shards")
    func cleansFloorOutliersFlattensSmoothsAndPrunesFarBleed() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []

        // 1. 4m x 4m floor with ±4cm LiDAR ripples around y=0 (10x10 grid = 200 tris).
        let grid = 10
        let step: Float = 0.4
        for iz in 0...grid {
            for ix in 0...grid {
                let ripple: Float = ((ix + iz) % 2 == 0) ? 0.04 : -0.04
                vertices.append(SIMD3(Float(ix) * step, ripple, Float(iz) * step))
            }
        }
        let row = grid + 1
        for iz in 0..<grid {
            for ix in 0..<grid {
                let i0 = UInt32(iz * row + ix)
                let i1 = UInt32((iz + 1) * row + ix)
                let i2 = UInt32((iz + 1) * row + (ix + 1))
                let i3 = UInt32(iz * row + (ix + 1))
                indices.append(contentsOf: [i0, i1, i2, i0, i2, i3])
                classes.append(SemanticSurfaceClass.floor.rawValue)
                classes.append(SemanticSurfaceClass.floor.rawValue)
            }
        }

        // 2. Elevated +0.38m floor outlier (should move to .furniture) & underground -0.28m reflection (dropped).
        let oBase = UInt32(vertices.count)
        vertices.append(contentsOf: [
            SIMD3(1.0, 0.38, 1.0), SIMD3(1.0, 0.38, 1.5), SIMD3(1.5, 0.38, 1.5), SIMD3(1.5, 0.38, 1.0),
            SIMD3(2.0, -0.28, 2.0), SIMD3(2.0, -0.28, 2.5), SIMD3(2.5, -0.28, 2.5), SIMD3(2.5, -0.28, 2.0)
        ])
        indices.append(contentsOf: [
            oBase, oBase + 1, oBase + 2, oBase, oBase + 2, oBase + 3,
            oBase + 4, oBase + 5, oBase + 6, oBase + 4, oBase + 6, oBase + 7
        ])
        classes.append(contentsOf: Array(repeating: SemanticSurfaceClass.floor.rawValue, count: 4))

        // 3. Disconnected far glass-bleed shard at x=11.0 (area 0.5m² < 1.2m², > 4.5m from trajectory).
        let gBase = UInt32(vertices.count)
        vertices.append(contentsOf: [
            SIMD3(11.0, 0.0, 1.0), SIMD3(11.0, 1.0, 1.0), SIMD3(11.0, 1.0, 1.5), SIMD3(11.0, 0.0, 1.5)
        ])
        indices.append(contentsOf: [gBase, gBase + 1, gBase + 2, gBase, gBase + 2, gBase + 3])
        classes.append(contentsOf: [SemanticSurfaceClass.wall.rawValue, SemanticSurfaceClass.wall.rawValue])

        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        let trajectory = [
            WalkedTrajectoryPoint(positionInMap: SIMD3(1.0, 0, 2.0)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(2.0, 0, 2.0)),
            WalkedTrajectoryPoint(positionInMap: SIMD3(3.0, 0, 2.0))
        ]

        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [], walkedTrajectory: trajectory)

        // Floor ripples (±4cm) snapped flat to within ±1cm; underground reflection dropped; elevated patch moved to furniture.
        let floorVerts = cleaned.layeredMeshes[.floor]?.vertices ?? []
        #expect(!floorVerts.isEmpty)
        let maxAbsFloorY = floorVerts.map { abs($0.y) }.max() ?? 1.0
        #expect(maxAbsFloorY < 0.015)
        #expect(cleaned.boundsMin.y >= -0.05)
        #expect((cleaned.layeredMeshes[.furniture]?.triangleCount ?? 0) == 2)

        // Far glass-bleed shard at x=11.0 was pruned.
        #expect(cleaned.removedFarOutlierTriangles == 2)
        #expect(cleaned.boundsMax.x <= 4.5)
    }

    @Test("Rejects rogue vertical PlaneAnchor slabs so saved maps and USDZ exports stay clean")
    func rejectsVerticalPlaneSlabs() {
        let floorChunk = CapturedMeshChunk(
            id: UUID(),
            vertices: [
                SIMD3(-4, 0, -4), SIMD3(-4, 0, 4), SIMD3(4, 0, 4), SIMD3(4, 0, -4),
                SIMD3(-4, 0, -4), SIMD3(-4, 2.8, -4), SIMD3(-4, 2.8, 4), SIMD3(-4, 0, 4)
            ],
            triangleIndices: [0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
            faceClassifications: [
                SemanticSurfaceClass.floor.rawValue, SemanticSurfaceClass.floor.rawValue,
                SemanticSurfaceClass.wall.rawValue, SemanticSurfaceClass.wall.rawValue
            ]
        )
        // Reproduces the real-device vertical green slab (9.84m x 19.95m standing vertically along Y).
        let rogueVerticalPlane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [
                SIMD3(-0.25, -4.93,  9.97),
                SIMD3(-0.55, -4.93, -9.97),
                SIMD3(-0.55,  4.91, -9.97),
                SIMD3(-0.25,  4.91,  9.97)
            ],
            elevationY: -0.01,
            width: 9.84,
            depth: 19.95,
            isStairs: false
        )

        let cleaned = MeshCleaner().clean(chunks: [floorChunk], planes: [rogueVerticalPlane])
        #expect((cleaned.layeredMeshes[.floor]?.triangleCount ?? 0) == 2)
        #expect(cleaned.navMeshBuffers.triangleCount == 4) // 2 floor + 2 wall; vertical plane completely rejected
        #expect(cleaned.boundsMin.y >= -0.05)
        #expect(cleaned.boundsMax.y <= 2.85)
        #expect(cleaned.boundsMax.z <= 4.05)

        // When no real LiDAR floor mesh exists, a valid horizontal plane acts as visual fallback,
        // whereas a vertical plane is still rejected.
        let validHorizontalPlane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [
                SIMD3(0, 0, 0), SIMD3(0, 0, 3), SIMD3(3, 0, 3), SIMD3(3, 0, 0)
            ],
            elevationY: 0,
            width: 3,
            depth: 3,
            isStairs: false
        )
        let fallbackCleaned = MeshCleaner().clean(
            chunks: [],
            planes: [rogueVerticalPlane, validHorizontalPlane]
        )
        #expect((fallbackCleaned.layeredMeshes[.floor]?.triangleCount ?? 0) == 2)
        #expect(fallbackCleaned.boundsMax.y <= 0.05)
        #expect(fallbackCleaned.boundsMin.y >= -0.05)
    }

    /// Appends a flat floor grid (spacing `step`) covering [x0,x1]×[z0,z1] at height `y`,
    /// skipping cells whose centre lies inside the optional rectangular `hole`.
    private static func appendFloorGrid(
        x0: Float, x1: Float, z0: Float, z1: Float, y: Float, step: Float = 0.2,
        hole: (minX: Float, maxX: Float, minZ: Float, maxZ: Float)? = nil,
        vertices: inout [SIMD3<Float>], indices: inout [UInt32], classes: inout [UInt8]
    ) {
        let nx = Int(((x1 - x0) / step).rounded())
        let nz = Int(((z1 - z0) / step).rounded())
        for iz in 0..<nz {
            for ix in 0..<nx {
                let ax = x0 + Float(ix) * step, az = z0 + Float(iz) * step
                let cx = ax + step / 2, cz = az + step / 2
                if let hole, cx > hole.minX, cx < hole.maxX, cz > hole.minZ, cz < hole.maxZ { continue }
                let base = UInt32(vertices.count)
                vertices.append(contentsOf: [
                    SIMD3(ax, y, az), SIMD3(ax, y, az + step), SIMD3(ax + step, y, az + step), SIMD3(ax + step, y, az)
                ])
                indices.append(contentsOf: [base, base + 1, base + 2, base, base + 2, base + 3])
                classes.append(contentsOf: [SemanticSurfaceClass.floor.rawValue, SemanticSurfaceClass.floor.rawValue])
            }
        }
    }

    @Test("PlaneDetection rectangles only fill holes inside the scanned floor and never extend it outward")
    func planeRectanglesOnlyFillInteriorHoles() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        // 6m x 6m scanned floor with a 0.8m x 0.8m LiDAR hole in the middle (e.g. under a bench).
        Self.appendFloorGrid(
            x0: 0, x1: 6, z0: 0, z1: 6, y: 0,
            hole: (2.6, 3.4, 2.6, 3.4),
            vertices: &vertices, indices: &indices, classes: &classes
        )
        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        // Real-device style oversized PlaneAnchor bounding rectangle (26m x 26m) reaching far outside the building.
        let hugePlane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [SIMD3(-10, 0.01, -10), SIMD3(-10, 0.01, 16), SIMD3(16, 0.01, 16), SIMD3(16, 0.01, -10)],
            elevationY: 0.01,
            width: 26,
            depth: 26,
            isStairs: false
        )
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [hugePlane])

        // The interior hole (0.64 m²) is filled; the 600+ m² outside the building is discarded.
        #expect(cleaned.planeHoleFillArea > 0.4)
        #expect(cleaned.planeHoleFillArea < 1.2)
        #expect(cleaned.discardedPlaneOverreachArea > 600)
        let navXs = cleaned.navMeshBuffers.vertices.map(\.x)
        let navZs = cleaned.navMeshBuffers.vertices.map(\.z)
        #expect((navXs.min() ?? -99) >= -0.01 && (navXs.max() ?? 99) <= 6.01)
        #expect((navZs.min() ?? -99) >= -0.01 && (navZs.max() ?? 99) <= 6.01)
        // Hole fill is also shown in the visual floor so the miniature has no hole there.
        let visualFloor = cleaned.layeredMeshes[.floor]?.vertices ?? []
        #expect(visualFloor.contains { abs($0.x - 3) < 0.2 && abs($0.z - 3) < 0.2 })
    }

    @Test("A floor hole is patched on its own storey where two storeys overlap", arguments: [Float(0), 4])
    func fillsHolesOnTheirOwnStorey(holedY: Float) {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        // Two 6m x 6m storeys on top of each other; only one has a 0.8m x 0.8m hole.
        for y in [Float(0), 4] {
            Self.appendFloorGrid(
                x0: 0, x1: 6, z0: 0, z1: 6, y: y,
                hole: y == holedY ? (2.6, 3.4, 2.6, 3.4) : nil,
                vertices: &vertices, indices: &indices, classes: &classes
            )
        }
        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        let planes = [Float(0), 4].map { y in
            CapturedFloorPlane(
                id: UUID(),
                worldCorners: [SIMD3(0, y, 0), SIMD3(0, y, 6), SIMD3(6, y, 6), SIMD3(6, y, 0)],
                elevationY: y, width: 6, depth: 6, isStairs: false
            )
        }
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: planes)
        #expect(cleaned.floors.count == 2)

        // Area of navigation mesh input in the hole's square, on one storey: covered exactly once on both.
        let nav = cleaned.navMeshBuffers
        func areaInSquare(_ y: Float) -> Float {
            (0..<nav.triangleCount).reduce(0) { sum, t in
                let p = (0..<3).map { nav.vertices[Int(nav.triangleIndices[t * 3 + $0])] }
                let c = (p[0] + p[1] + p[2]) / 3
                guard abs(c.y - y) < 0.2, (2.6...3.4).contains(c.x), (2.6...3.4).contains(c.z) else { return sum }
                return sum + simd_length(simd_cross(p[1] - p[0], p[2] - p[0])) / 2
            }
        }
        #expect(abs(areaInSquare(0) - 0.64) < 0.01)
        #expect(abs(areaInSquare(4) - 0.64) < 0.01)
    }

    @Test("Keeps a real 18cm step flat on both levels and rejects a phantom ceiling-fixture '2nd floor'")
    func keepsRealStepAndRejectsPhantomFloor() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        // Corridor at y = 0 (z 0..4) and a lobby one real step lower at y = -0.18 (z 4..10).
        Self.appendFloorGrid(x0: 0, x1: 6, z0: 0, z1: 4, y: 0, vertices: &vertices, indices: &indices, classes: &classes)
        Self.appendFloorGrid(x0: 0, x1: 6, z0: 4, z1: 10, y: -0.18, vertices: &vertices, indices: &indices, classes: &classes)
        // 1.2 m² upward-facing ceiling fixture top at 3.5m (previously became a phantom "2楼").
        let fBase = UInt32(vertices.count)
        vertices.append(contentsOf: [SIMD3(2, 3.5, 6), SIMD3(2, 3.5, 7.2), SIMD3(3, 3.5, 7.2), SIMD3(3, 3.5, 6)])
        indices.append(contentsOf: [fBase, fBase + 1, fBase + 2, fBase, fBase + 2, fBase + 3])
        classes.append(contentsOf: [SemanticSurfaceClass.none.rawValue, SemanticSurfaceClass.none.rawValue])
        // 3.2m wall so the 2.35m top cut is observable.
        let wBase = UInt32(vertices.count)
        vertices.append(contentsOf: [SIMD3(0, 0, 0), SIMD3(0, 3.2, 0), SIMD3(0, 3.2, 4), SIMD3(0, 0, 4)])
        indices.append(contentsOf: [wBase, wBase + 1, wBase + 2, wBase, wBase + 2, wBase + 3])
        classes.append(contentsOf: [SemanticSurfaceClass.wall.rawValue, SemanticSurfaceClass.wall.rawValue])

        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        // Recorded trajectory Y is one global floor estimate (y = 0) even inside the lower lobby.
        var trajectory: [WalkedTrajectoryPoint] = []
        for z in stride(from: Float(0.5), through: 9.5, by: 0.4) {
            trajectory.append(WalkedTrajectoryPoint(positionInMap: SIMD3(3, 0, z)))
        }
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [], walkedTrajectory: trajectory)

        // Phantom high cluster rejected -> single floor; wall top cut works again; nothing walkable up high.
        #expect(cleaned.floors.count == 1)
        #expect(cleaned.rejectedFloorClusters >= 1)
        #expect((cleaned.layeredMeshes[.wall]?.vertices.map(\.y).max() ?? 9) < 2.4)
        let nav = cleaned.navMeshBuffers
        var highNavTriangles = 0
        for t in 0..<nav.triangleCount {
            let cy = (nav.vertices[Int(nav.triangleIndices[t * 3])].y +
                      nav.vertices[Int(nav.triangleIndices[t * 3 + 1])].y +
                      nav.vertices[Int(nav.triangleIndices[t * 3 + 2])].y) / 3
            if cy > 3.0 { highNavTriangles += 1 }
        }
        #expect(highNavTriangles == 0) // ceiling-fixture top no longer enters the NavMesh as a floor
        #expect(cleaned.walkableSamples.allSatisfy { $0.position.y < 0.05 })

        // Both levels stay flat at their own height (no global snapping across the step).
        let floorVerts = cleaned.layeredMeshes[.floor]?.vertices ?? []
        let upper = floorVerts.filter { $0.z < 3.6 }
        let lower = floorVerts.filter { $0.z > 4.4 }
        #expect(!upper.isEmpty && !lower.isEmpty)
        #expect(upper.allSatisfy { abs($0.y - 0) < 0.02 })
        #expect(lower.allSatisfy { abs($0.y + 0.18) < 0.02 })

        // Walkable samples in the lobby sit on the lobby floor, not 18cm above it.
        let lobbySamples = cleaned.walkableSamples.filter { $0.position.z > 5 }
        #expect(!lobbySamples.isEmpty)
        #expect(lobbySamples.allSatisfy { abs($0.position.y + 0.18) < 0.03 })
    }

    @Test("Floor flattening is continuous: no cliff where ripples cross the snap band edge")
    func floorSnapHasNoBandEdgeCliff() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        // 4m x 4m floor around y = 0 plus a smooth 0..12cm bump ramp along x in a 1m strip (z 1.5..2.5).
        Self.appendFloorGrid(x0: 0, x1: 4, z0: 0, z1: 4, y: 0, step: 0.1,
                             hole: (0, 4, 1.5, 2.5), vertices: &vertices, indices: &indices, classes: &classes)
        for i in 0..<40 {
            for j in 0..<10 {
                let xa = Float(i) * 0.1, xb = xa + 0.1
                let za = 1.5 + Float(j) * 0.1, zb = za + 0.1
                let ya = 0.12 * xa / 4, yb = 0.12 * xb / 4
                let base = UInt32(vertices.count)
                vertices.append(contentsOf: [SIMD3(xa, ya, za), SIMD3(xa, ya, zb), SIMD3(xb, yb, zb), SIMD3(xb, yb, za)])
                indices.append(contentsOf: [base, base + 1, base + 2, base, base + 2, base + 3])
                classes.append(contentsOf: [SemanticSurfaceClass.floor.rawValue, SemanticSurfaceClass.floor.rawValue])
            }
        }
        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [])
        guard let floor = cleaned.layeredMeshes[.floor] else {
            Issue.record("missing floor layer")
            return
        }
        // Along the ramp, snapped heights must stay monotonic in x (no step back down past the band edge).
        let ramp = floor.vertices.filter { $0.z > 1.7 && $0.z < 2.3 }.sorted { $0.x < $1.x }
        #expect(ramp.count > 10)
        guard ramp.count > 1 else { return }
        var maxDrop: Float = 0
        for i in 1..<ramp.count where ramp[i].x - ramp[i - 1].x > 0.01 {
            maxDrop = max(maxDrop, ramp[i - 1].y - ramp[i].y)
        }
        #expect(maxDrop < 0.01)
        // No floor triangle may become a near-vertical "cliff".
        var steep = 0
        for t in 0..<floor.triangleCount {
            let a = floor.vertices[Int(floor.triangleIndices[t * 3])]
            let b = floor.vertices[Int(floor.triangleIndices[t * 3 + 1])]
            let c = floor.vertices[Int(floor.triangleIndices[t * 3 + 2])]
            let nrm = simd_normalize(simd_cross(b - a, c - a))
            if abs(nrm.y) < 0.7 { steep += 1 }
        }
        #expect(steep == 0)
    }

    @Test("Extracts deduplicated walkable samples directly from baked NavMesh polygons")
    func extractsSamplesFromNavMeshPolygons() {
        let vertices: [SIMD3<Float>] = [
            SIMD3(0, 0, 0), SIMD3(0, 0, 2), SIMD3(2, 0, 2), SIMD3(2, 0, 0),
            SIMD3(4, 3.5, 0), SIMD3(4, 3.5, 2), SIMD3(6, 3.5, 2), SIMD3(6, 3.5, 0)
        ]
        let polygons = [[0, 1, 2, 3], [4, 5, 6, 7]]
        let floors = [
            FloorCluster(id: 1, label: "1楼", baseElevationY: 0.0, minY: -0.8, maxY: 2.1, estimatedArea: 20),
            FloorCluster(id: 2, label: "2楼", baseElevationY: 3.5, minY: 2.7, maxY: 5.6, estimatedArea: 20)
        ]

        let samples = MeshCleaner().extractSamplesFromNavMeshPolygons(
            vertices: vertices,
            polygonIndices: polygons,
            floors: floors
        )
        #expect(samples.count == 2)
        #expect(samples.contains { $0.floorID == 1 && abs($0.position.x - 1.0) < 0.01 })
        #expect(samples.contains { $0.floorID == 2 && abs($0.position.x - 5.0) < 0.01 })
    }
}

struct NavMeshConnectivityAnalyzerTests {
    @Test("Confirms multi-room POIs connected through shared doorway polygons")
    func verifiesConnectedMultiRoomPOIs() {
        // Room A [0..4, 0..4], Doorway bridge [4..5, 1.5..2.5], Room B [5..9, 0..4]
        let vertices: [SIMD3<Float>] = [
            SIMD3(0, 0, 0), SIMD3(0, 0, 4), SIMD3(4, 0, 4), SIMD3(4, 0, 2.5), SIMD3(4, 0, 1.5), SIMD3(4, 0, 0),
            SIMD3(5, 0, 1.5), SIMD3(5, 0, 2.5),
            SIMD3(5, 0, 0), SIMD3(5, 0, 4), SIMD3(9, 0, 4), SIMD3(9, 0, 0)
        ]
        let polygons: [[Int]] = [
            [0, 1, 2, 3, 4, 5],  // Room A
            [4, 3, 7, 6],        // Doorway bridge sharing edge (4, 3) with Room A & (6, 7) with Room B
            [8, 6, 7, 9, 10, 11] // Room B
        ]
        let pois = [
            NamedPOI(name: "房间 1", category: .room, positionInMap: SIMD3(2, 0, 2)),
            NamedPOI(name: "走廊门洞", category: .corridor, positionInMap: SIMD3(4.5, 0, 2)),
            NamedPOI(name: "护理站 1", category: .nurseStation, positionInMap: SIMD3(7, 0, 2))
        ]

        let report = NavMeshConnectivityAnalyzer().analyze(vertices: vertices, polygonIndices: polygons, pois: pois)
        #expect(report.isHealthy == true)
        #expect(report.islandCount == 1)
        #expect(report.connectedPOICount == 3)
        #expect(report.unreachablePOINames.isEmpty)
        #expect(report.offMeshPOINames.isEmpty)
    }

    @Test("Flags isolated room POIs and off-mesh POIs when a doorway is pinched shut")
    func detectsDisconnectedDoorwayAndOffMeshPOI() {
        let vertices: [SIMD3<Float>] = [
            // Island 1: Room A [0..4, 0..4]
            SIMD3(0, 0, 0), SIMD3(0, 0, 4), SIMD3(4, 0, 4), SIMD3(4, 0, 0),
            // Island 2: Room B [6..10, 0..4] (no doorway bridge connecting to Room A!)
            SIMD3(6, 0, 0), SIMD3(6, 0, 4), SIMD3(10, 0, 4), SIMD3(10, 0, 0)
        ]
        let polygons = [[0, 1, 2, 3], [4, 5, 6, 7]]
        let pois = [
            NamedPOI(name: "房间 1", category: .room, positionInMap: SIMD3(1.5, 0, 2)),
            NamedPOI(name: "护理站", category: .nurseStation, positionInMap: SIMD3(2.5, 0, 2)),
            NamedPOI(name: "孤立病房 208", category: .room, positionInMap: SIMD3(8, 0, 2)),
            NamedPOI(name: "未扫阳台", category: .custom, positionInMap: SIMD3(20, 0, 20))
        ]

        let report = NavMeshConnectivityAnalyzer().analyze(vertices: vertices, polygonIndices: polygons, pois: pois)
        #expect(report.isHealthy == false)
        #expect(report.islandCount == 2)
        #expect(report.connectedPOICount == 2)
        #expect(report.unreachablePOINames == ["孤立病房 208"])
        #expect(report.offMeshPOINames == ["未扫阳台"])
    }
}

struct BuildingMapStoreTests {
    @Test("Saves, lists, reloads losslessly, updates POIs in-place, and deletes maps")
    func roundTripMultiMapPersistence() throws {
        let tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("NursingHomeNavStoreTests_\(UUID().uuidString)", isDirectory: true)
        defer { try? FileManager.default.removeItem(at: tempDir) }

        let store = BuildingMapStore(baseDirectory: tempDir)
        let chunk = CapturedMeshChunk(
            id: UUID(),
            vertices: [SIMD3(0, 0, 0), SIMD3(0, 0, 4), SIMD3(4, 0, 4)],
            triangleIndices: [0, 1, 2],
            faceClassifications: [SemanticSurfaceClass.floor.rawValue],
            approximateFloorArea: 8.0
        )
        let plane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [SIMD3(0, 0, 0), SIMD3(0, 0, 2), SIMD3(2, 0, 2), SIMD3(2, 0, 0)],
            elevationY: 0,
            width: 2,
            depth: 2
        )
        let poi1 = NamedPOI(name: "护理站 1", category: .nurseStation, positionInMap: SIMD3(1.5, 0, 2.0))
        let anchor = AnchorNode(worldAnchorID: UUID(), matrix: matrix_identity_float4x4, floorID: 1, kind: .origin)
        let manifest = BuildingMapManifest(
            displayName: "测试养老院1层",
            estimatedFloorArea: 42.5,
            maxSpanMeters: 12.0,
            boundsMin: SIMD3(0, 0, 0),
            boundsMax: SIMD3(12, 2.8, 8),
            floors: [FloorCluster(id: 1, label: "1楼", baseElevationY: 0, minY: -0.8, maxY: 2.1, estimatedArea: 42.5)],
            rooms: [],
            anchorNodes: [anchor],
            pois: [poi1],
            walkedTrajectory: [WalkedTrajectoryPoint(positionInMap: SIMD3(1, 0, 1))]
        )

        let saved = try store.save(manifest: manifest, chunks: [chunk], planes: [plane])
        let listed = store.listSavedMaps()
        #expect(listed.count == 1)
        #expect(listed[0].displayName == "测试养老院1层")
        #expect(listed[0].poiCount == 1)

        let loaded = try store.load(mapID: saved.mapID)
        #expect(loaded.chunks.count == 1)
        #expect(loaded.chunks[0].vertices == chunk.vertices)
        #expect(loaded.chunks[0].triangleIndices == chunk.triangleIndices)
        #expect(loaded.chunks[0].faceClassifications == chunk.faceClassifications)
        #expect(loaded.planes.count == 1)

        // Update POIs & rename without rewriting geometry.bin
        let poi2 = NamedPOI(name: "208 房间", category: .room, positionInMap: SIMD3(3.0, 0, 1.0))
        let updated = try store.updateManifest(mapID: saved.mapID) { m in
            m.displayName = "康乐养老院西区"
            m.pois.append(poi2)
        }
        #expect(updated.pois.count == 2)
        #expect(updated.displayName == "康乐养老院西区")

        let reloaded = try store.load(mapID: saved.mapID)
        #expect(reloaded.manifest.pois.count == 2)
        #expect(reloaded.chunks[0].vertices == chunk.vertices)

        try store.delete(mapID: saved.mapID)
        #expect(store.listSavedMaps().isEmpty)
    }
}

struct AnchorChainRelocalizerTests {
    @Test("Solves worldFromMap accurately, respects hysteresis, and hard-snaps on large jumps")
    func relocalizesAndBlendsCorrectly() {
        let relocalizer = AnchorChainRelocalizer(hysteresisMeters: 1.5, hardSnapDistanceMeters: 0.5, hardSnapAngleDegrees: 10)

        // True worldFromMap = rotate +90deg around Y, translate (10, 0, -5)
        var trueWorldFromMap = simd_matrix4x4(simd_quatf(angle: .pi / 2, axis: SIMD3(0, 1, 0)))
        trueWorldFromMap.columns.3 = SIMD4(10, 0, -5, 1)

        var savedMapFromAnchorA = matrix_identity_float4x4
        savedMapFromAnchorA.columns.3 = SIMD4(2, 0, 3, 1)
        var savedMapFromAnchorB = matrix_identity_float4x4
        savedMapFromAnchorB.columns.3 = SIMD4(8, 0, 3, 1)

        let idA = UUID()
        let idB = UUID()
        let nodeA = AnchorNode(worldAnchorID: idA, matrix: savedMapFromAnchorA, floorID: 1, kind: .origin)
        let nodeB = AnchorNode(worldAnchorID: idB, matrix: savedMapFromAnchorB, floorID: 1, kind: .corridor)

        let liveA = trueWorldFromMap * savedMapFromAnchorA
        let liveB = trueWorldFromMap * savedMapFromAnchorB

        // Head near anchor A
        let match1 = relocalizer.selectBestAlignment(
            headPositionInWorld: liveA.translation + SIMD3(0.2, 1.5, 0),
            liveTrackedAnchors: [idA: liveA, idB: liveB],
            savedNodes: [nodeA, nodeB],
            currentAnchorID: nil
        )
        #expect(match1?.anchorID == idA)
        if let solved = match1?.worldFromMap {
            #expect(simd_distance(solved.translation, trueWorldFromMap.translation) < 0.001)
        }

        // Head slightly closer to B (by 0.5m < 1.5m hysteresis) -> keeps A
        let mid = (liveA.translation + liveB.translation) * 0.5 + simd_normalize(liveB.translation - liveA.translation) * 0.25
        let matchHysteresis = relocalizer.selectBestAlignment(
            headPositionInWorld: mid,
            liveTrackedAnchors: [idA: liveA, idB: liveB],
            savedNodes: [nodeA, nodeB],
            currentAnchorID: idA
        )
        #expect(matchHysteresis?.anchorID == idA)

        // Small drift blends smoothly; large jump hard-snaps
        var smallTarget = matrix_identity_float4x4
        smallTarget.columns.3 = SIMD4(0.2, 0, 0, 1)
        let smooth = relocalizer.blendTransform(current: matrix_identity_float4x4, target: smallTarget, alpha: 0.2)
        #expect(!smooth.didHardSnap)
        #expect(abs(smooth.transform.translation.x - 0.04) < 0.001)

        var bigTarget = matrix_identity_float4x4
        bigTarget.columns.3 = SIMD4(2.0, 0, 0, 1)
        let snap = relocalizer.blendTransform(current: matrix_identity_float4x4, target: bigTarget, alpha: 0.2)
        #expect(snap.didHardSnap)
        #expect(abs(snap.transform.translation.x - 2.0) < 0.001)
    }
}

struct MapModelExporterTests {
    @Test("Exports semantic OBJ+MTL and spec-compliant 64-byte-aligned USDZ containing map.usda")
    func exportsOBJAndAlignedUSDZ() throws {
        let tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("NursingHomeNavExportTests_\(UUID().uuidString)", isDirectory: true)
        defer { try? FileManager.default.removeItem(at: tempDir) }

        let floorMesh = SmoothMeshBuffers(
            vertices: [SIMD3(0, 0, 0), SIMD3(0, 0, 4), SIMD3(4, 0, 4)],
            normals: [SIMD3(0, 1, 0), SIMD3(0, 1, 0), SIMD3(0, 1, 0)],
            triangleIndices: [0, 1, 2]
        )
        let wallMesh = SmoothMeshBuffers(
            vertices: [SIMD3(0, 0, 0), SIMD3(0, 2.5, 0), SIMD3(0, 2.5, 4)],
            normals: [SIMD3(1, 0, 0), SIMD3(1, 0, 0), SIMD3(1, 0, 0)],
            triangleIndices: [0, 1, 2]
        )
        let cleaned = CleanedBuildingGeometry(
            floors: [FloorCluster(id: 1, label: "1楼", baseElevationY: 0, minY: -0.8, maxY: 2.1, estimatedArea: 8)],
            layeredMeshes: [.floor: floorMesh, .wall: wallMesh],
            navMeshBuffers: RawMeshBuffers(),
            occlusionBuffers: RawMeshBuffers(),
            floorTriangles: [],
            walkableSamples: [],
            totalFloorArea: 8,
            boundsMin: SIMD3(0, 0, 0),
            boundsMax: SIMD3(4, 2.5, 4),
            maxSpanMeters: 4
        )
        let pois = [NamedPOI(name: "护理站", category: .nurseStation, positionInMap: SIMD3(2, 0, 2))]
        let exporter = MapModelExporter()

        // 1. OBJ + MTL + POIs
        let objRes = try exporter.exportOBJ(mapName: "TestMap", cleaned: cleaned, pois: pois, toDirectory: tempDir)
        let objText = try String(contentsOf: objRes.objURL, encoding: .utf8)
        let mtlText = try String(contentsOf: objRes.mtlURL, encoding: .utf8)
        #expect(objText.contains("g Floor"))
        #expect(objText.contains("g Wall"))
        #expect(objText.contains("vn "))
        #expect(mtlText.contains("newmtl Floor"))
        #expect(FileManager.default.fileExists(atPath: objRes.poisURL.path))

        // 2. USDZ (ZIP Store + exact 64-byte payload alignment)
        let usdzURL = tempDir.appendingPathComponent("TestMap.usdz")
        try exporter.exportUSDZ(mapName: "TestMap", cleaned: cleaned, pois: pois, to: usdzURL)
        let usdzData = try Data(contentsOf: usdzURL)

        // Verify local file header signature PK\x03\x04
        #expect(usdzData.count > 64)
        #expect(usdzData[0] == 0x50 && usdzData[1] == 0x4B && usdzData[2] == 0x03 && usdzData[3] == 0x04)

        // Parse name length (offset 26) & extra length (offset 28) -> verify payload starts at multiple of 64
        let nameLen = Int(UInt16(usdzData[26]) | (UInt16(usdzData[27]) << 8))
        let extraLen = Int(UInt16(usdzData[28]) | (UInt16(usdzData[29]) << 8))
        let payloadOffset = 30 + nameLen + extraLen
        #expect(payloadOffset % 64 == 0)

        let payloadStr = String(decoding: usdzData[payloadOffset..<(payloadOffset + 200)], as: UTF8.self)
        #expect(payloadStr.hasPrefix("#usda 1.0"))
        #expect(String(decoding: usdzData, as: UTF8.self).contains("def Mesh \"Floor\""))
        #expect(String(decoding: usdzData, as: UTF8.self).contains("poiName = \"护理站\""))
    }
}

struct FloorProjectorTests {
    @Test("Projects headset eye position using downward floor triangle raycast")
    func projectsViaTriangleHit() {
        let floorTris = [
            FloorTriangle(a: SIMD3(-5, 0.1, -5), b: SIMD3(-5, 0.1, 5), c: SIMD3(5, 0.1, 5)),
            FloorTriangle(a: SIMD3(-5, 0.1, -5), b: SIMD3(5, 0.1, 5), c: SIMD3(5, 0.1, -5))
        ]
        let floors = [
            FloorCluster(id: 1, label: "1楼", baseElevationY: 0.1, minY: -0.8, maxY: 2.2, estimatedArea: 100)
        ]

        let result = FloorProjector().project(
            headPosition: SIMD3(1.2, 1.72, -0.8),
            floorTriangles: floorTris,
            floors: floors
        )
        #expect(result.usedTriangleRaycast == true)
        #expect(result.floorID == 1)
        #expect(abs(result.floorPosition.y - 0.1) < 0.01)
    }

    @Test("Falls back to floor cluster elevation when raycast hits a LiDAR hole")
    func fallsBackToFloorCluster() {
        let floors = [
            FloorCluster(id: 1, label: "1楼", baseElevationY: 0.0, minY: -0.8, maxY: 2.1, estimatedArea: 50),
            FloorCluster(id: 2, label: "2楼", baseElevationY: 3.4, minY: 2.6, maxY: 5.5, estimatedArea: 50)
        ]

        let result = FloorProjector().project(
            headPosition: SIMD3(20, 5.0, 20),
            floorTriangles: [],
            floors: floors
        )
        #expect(result.usedTriangleRaycast == false)
        #expect(result.floorID == 2)
        #expect(abs(result.floorPosition.y - 3.4) < 0.01)
    }
}

struct RandomDestinationSamplerTests {
    private struct DeterministicRNG: RandomNumberGenerator {
        var state: UInt64 = 0x1234_5678_9ABC_DEF0
        mutating func next() -> UInt64 {
            state = state &* 6364136223846793005 &+ 1442695040888963407
            return state
        }
    }

    private struct MockPathfinder: PathfindingEngineProtocol {
        let blockedXThreshold: Float
        func computePath(from start: SIMD3<Float>, to goal: SIMD3<Float>) async -> [SIMD3<Float>]? {
            if goal.x > blockedXThreshold { return nil }
            return [start, (start + goal) * 0.5, goal]
        }
    }

    @Test("Retries disconnected candidates and guarantees reachable destinations above min distance")
    func retriesUntilReachable() async {
        let candidates: [WalkableSample] = [
            WalkableSample(floorID: 1, position: SIMD3(1, 0, 0)),
            WalkableSample(floorID: 1, position: SIMD3(20, 0, 0)),
            WalkableSample(floorID: 1, position: SIMD3(25, 0, 0)),
            WalkableSample(floorID: 1, position: SIMD3(6, 0, 2)),
            WalkableSample(floorID: 1, position: SIMD3(5, 0, -4))
        ]
        let pathfinder = MockPathfinder(blockedXThreshold: 10)
        let sampler = RandomDestinationSampler(minDistanceMeters: 3.5, maxAttempts: 12)
        var rng = DeterministicRNG()

        for _ in 0..<20 {
            let selection = await sampler.pickReachableDestination(
                from: .zero,
                currentFloorID: 1,
                candidates: candidates,
                scope: .sameFloorOnly,
                pathfinder: pathfinder,
                using: &rng
            )
            #expect(selection != nil)
            if let selection {
                #expect(simd_distance(.zero, selection.sample.position) >= 3.5)
                #expect(selection.sample.position.x <= 10)
            }
        }
    }
}

struct PathPostProcessorTests {
    @Test("Resamples arrows evenly, hides passed arrows, detects off-route and arrival")
    func resamplesAndTracksProgress() {
        let processor = PathPostProcessor(
            arrowSpacing: 0.65,
            offRouteThreshold: 1.2,
            arrivalHorizontalThreshold: 0.8,
            arrivalVerticalThreshold: 0.6
        )
        let raw = [
            SIMD3<Float>(0, 0, 0),
            SIMD3<Float>(4, 0, 0),
            SIMD3<Float>(4, 0, 4)
        ]

        let route = processor.process(rawPoints: raw)
        #expect(abs(route.totalLength - 8.0) < 0.01)
        #expect(route.waypoints.count >= 10)
        #expect(route.waypoints.allSatisfy { $0.segmentKind == .flatCorridor })

        let midProgress = processor.evaluateProgress(userFloorPosition: SIMD3(2.0, 0, 0.1), along: route)
        #expect(!midProgress.isOffRoute)
        #expect(!midProgress.hasArrived)
        #expect(abs(midProgress.remainingDistance - 6.0) < 0.2)
        #expect(midProgress.activeWaypointIndex > 0)

        let offProgress = processor.evaluateProgress(userFloorPosition: SIMD3(2.0, 0, 2.0), along: route)
        #expect(offProgress.isOffRoute)

        let arrivedProgress = processor.evaluateProgress(userFloorPosition: SIMD3(4.0, 0.1, 3.6), along: route)
        #expect(arrivedProgress.hasArrived)
        #expect(arrivedProgress.remainingDistance == 0)
    }

    @Test("Classifies steep ascending segments as stairsUp")
    func classifiesStairsBySlope() {
        let processor = PathPostProcessor(arrowSpacing: 0.5, stairSlopeThreshold: 0.22)
        let raw = [
            SIMD3<Float>(0, 0, 0),
            SIMD3<Float>(2, 0, 0),
            SIMD3<Float>(5, 1.8, 0)
        ]
        let route = processor.process(rawPoints: raw)
        #expect(route.waypoints.contains { $0.segmentKind == .flatCorridor })
        #expect(route.waypoints.contains { $0.segmentKind == .stairsUp })
    }
}

struct ResumeScanDeduplicatorTests {
    private static func grid(
        x0: Float, x1: Float, z0: Float, z1: Float, y: Float, step: Float = 0.2, cls: SemanticSurfaceClass = .floor
    ) -> CapturedMeshChunk {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        let nx = Int(((x1 - x0) / step).rounded()), nz = Int(((z1 - z0) / step).rounded())
        for iz in 0..<nz {
            for ix in 0..<nx {
                let ax = x0 + Float(ix) * step, az = z0 + Float(iz) * step
                let base = UInt32(vertices.count)
                vertices += [SIMD3(ax, y, az), SIMD3(ax, y, az + step), SIMD3(ax + step, y, az + step), SIMD3(ax + step, y, az)]
                indices += [base, base + 1, base + 2, base, base + 2, base + 3]
                classes += [cls.rawValue, cls.rawValue]
            }
        }
        return CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes, approximateFloorArea: (x1 - x0) * (z1 - z0))
    }

    /// Vertical wall in the plane x = `x`, facing +X.
    private static func wall(x: Float, z0: Float, z1: Float, height: Float) -> CapturedMeshChunk {
        let v: [SIMD3<Float>] = [SIMD3(x, 0, z0), SIMD3(x, height, z0), SIMD3(x, height, z1), SIMD3(x, 0, z1)]
        // (v1 - v0) × (v2 - v0) = (0,h,0) × (0,h,dz) → +X normal
        return CapturedMeshChunk(id: UUID(), vertices: v, triangleIndices: [0, 1, 2, 0, 2, 3], faceClassifications: [1, 1])
    }

    private static func centroidsX(_ c: CapturedMeshChunk) -> [Float] {
        (0..<c.faceCount).map { f in
            (c.vertices[Int(c.triangleIndices[f * 3])].x + c.vertices[Int(c.triangleIndices[f * 3 + 1])].x + c.vertices[Int(c.triangleIndices[f * 3 + 2])].x) / 3
        }
    }

    @Test("Re-scanned floor replaces the saved copy, unseen parts and other surfaces are kept")
    func freshScanSupersedesOnlyReobservedSurfaces() throws {
        let oldWest = Self.grid(x0: 0, x1: 2, z0: 0, z1: 2, y: 0)
        let oldEast = Self.grid(x0: 2, x1: 4, z0: 0, z1: 2, y: 0)
        let oldTable = Self.grid(x0: 0.4, x1: 1.4, z0: 0.4, z1: 1.4, y: 0.75, cls: .table)
        let oldWall = Self.wall(x: 0, z0: 0, z1: 2, height: 2.4)
        // Fresh session re-scanned the west half, registered 12 cm higher (residual relocalisation offset).
        let fresh = Self.grid(x0: 0, x1: 2, z0: 0, z1: 2, y: 0.12)

        let result = ResumeScanDeduplicator().deduplicate(inherited: [oldWest, oldEast, oldTable, oldWall], fresh: [fresh])
        let byID = Dictionary(uniqueKeysWithValues: result.chunks.map { ($0.id, $0) })

        #expect(byID[oldWest.id] == nil)                       // fully re-observed → dropped
        #expect(result.removedInheritedChunks == 1)
        #expect(byID[oldTable.id]?.faceCount == oldTable.faceCount) // same normal but 0.7 m above
        #expect(byID[oldWall.id]?.faceCount == oldWall.faceCount)   // different orientation
        #expect(byID[fresh.id]?.faceCount == fresh.faceCount)

        let east = try #require(byID[oldEast.id])
        #expect(Self.centroidsX(east).allSatisfy { $0 > 2.0 })
        // Tangential tolerance is one fine voxel: the rim of the re-scanned area must not cut a slit
        // into the saved floor next to it.
        #expect(east.faceCount == oldEast.faceCount)
        #expect(east.approximateFloorArea == oldEast.approximateFloorArea)
        // Compacted chunk only keeps referenced vertices and valid indices.
        #expect(east.triangleIndices.allSatisfy { Int($0) < east.vertices.count })
        #expect(east.faceClassifications.count == east.faceCount)
        #expect(result.removedInheritedFaces + result.keptInheritedFaces
                == oldWest.faceCount + oldEast.faceCount + oldTable.faceCount + oldWall.faceCount)
    }

    @Test("A saved chunk only partly re-scanned is compacted to its unseen part")
    func partiallyCoveredChunkIsCompacted() throws {
        let old = Self.grid(x0: 0, x1: 4, z0: 0, z1: 2, y: 0)
        let fresh = Self.grid(x0: 0, x1: 2, z0: 0, z1: 2, y: -0.05)
        let result = ResumeScanDeduplicator().deduplicate(inherited: [old], fresh: [fresh])
        let kept = try #require(result.chunks.first { $0.id == old.id })
        let xs = Self.centroidsX(kept)
        #expect(xs.allSatisfy { $0 > 2.0 })
        #expect(xs.count == Self.centroidsX(old).filter { $0 > 2.0 }.count)
        #expect(kept.triangleIndices.allSatisfy { Int($0) < kept.vertices.count })
        #expect(kept.vertices.count < old.vertices.count)
        #expect(kept.faceClassifications.count == kept.faceCount)
        #expect(abs(kept.approximateFloorArea - 4) < 0.01)
    }

    @Test("Fresh surfaces farther than the tolerance do not remove saved geometry")
    func distantFreshSurfaceKeepsSavedGeometry() {
        let old = Self.grid(x0: 0, x1: 2, z0: 0, z1: 2, y: 0)
        let freshStepUp = Self.grid(x0: 0, x1: 2, z0: 0, z1: 2, y: 0.35)
        let result = ResumeScanDeduplicator().deduplicate(inherited: [old], fresh: [freshStepUp])
        #expect(result.removedInheritedFaces == 0)
        #expect(result.chunks.count == 2)

        let noFresh = ResumeScanDeduplicator().deduplicate(inherited: [old], fresh: [])
        #expect(noFresh.chunks == [old])
    }
}

struct NavMeshWalkableRegionTests {
    /// Grid of 0.5 m NavMesh quads (shared edges → one island) skipping cells whose centre is in `hole`.
    private static func gridPolys(
        x0: Float, x1: Float, z0: Float, z1: Float, y: Float,
        hole: (Float, Float, Float, Float)? = nil,
        vertices: inout [SIMD3<Float>], polys: inout [[Int]]
    ) {
        let step: Float = 0.5
        var index: [SIMD2<Int32>: Int] = [:]
        func vid(_ x: Float, _ z: Float) -> Int {
            let key = SIMD2(Int32((x * 100).rounded()), Int32((z * 100).rounded()))
            if let i = index[key] { return i }
            vertices.append(SIMD3(x, y, z))
            index[key] = vertices.count - 1
            return vertices.count - 1
        }
        var z = z0
        while z < z1 - 1e-4 {
            var x = x0
            while x < x1 - 1e-4 {
                let cx = x + step / 2, cz = z + step / 2
                if let h = hole, cx > h.0, cx < h.1, cz > h.2, cz < h.3 { x += step; continue }
                polys.append([vid(x, z), vid(x, z + step), vid(x + step, z + step), vid(x + step, z)])
                x += step
            }
            z += step
        }
    }

    /// 6×6 m lobby with a bench (hole in the floor NavMesh, walkable-looking top at 0.75 m) and a
    /// 2×2 m room at x 8–10 cut off by an unscanned doorway.
    private static func makeScene(withTrajectory: Bool = true) -> NavMeshWalkableRegion {
        var vertices: [SIMD3<Float>] = []
        var polys: [[Int]] = []
        gridPolys(x0: 0, x1: 6, z0: 0, z1: 6, y: 0, hole: (2.5, 4.0, 2.5, 3.5), vertices: &vertices, polys: &polys)
        gridPolys(x0: 2.5, x1: 4.0, z0: 2.5, z1: 3.5, y: 0.75, vertices: &vertices, polys: &polys)
        gridPolys(x0: 8, x1: 10, z0: 0, z1: 2, y: 0.02, vertices: &vertices, polys: &polys)
        let trajectory: [SIMD3<Float>] = withTrajectory
            ? stride(from: Float(0.3), through: 5.7, by: 0.35).map { SIMD3($0, 0, 1.0) }
            : []
        return NavMeshWalkableRegion(vertices: vertices, polygonIndices: polys, floorElevations: [0], trajectory: trajectory)
    }

    /// Two 6×6 m storeys 3.2 m apart, not joined inside the NavMesh (stairs left out). The 1st floor has a
    /// 2×4 m wall block in the middle (x 2–4, z 1–5) where the 2nd floor is open; both floors were walked.
    private static func makeTwoFloorScene() -> NavMeshWalkableRegion {
        var vertices: [SIMD3<Float>] = []
        var polys: [[Int]] = []
        gridPolys(x0: 0, x1: 6, z0: 0, z1: 6, y: 0, hole: (2.0, 4.0, 1.0, 5.0), vertices: &vertices, polys: &polys)
        gridPolys(x0: 0, x1: 6, z0: 0, z1: 6, y: 3.2, vertices: &vertices, polys: &polys)
        let first = stride(from: Float(0.3), through: 5.7, by: 0.35).map { SIMD3<Float>($0, 0, 0.5) }
        let second = stride(from: Float(0.3), through: 5.7, by: 0.35).map { SIMD3<Float>($0, 3.2, 3.0) }
        return NavMeshWalkableRegion(vertices: vertices, polygonIndices: polys, floorElevations: [0, 3.2], trajectory: first + second)
    }

    @Test("Multi-floor: every walked storey keeps a main island, navigation endpoints snap on both")
    func keepsMainIslandPerFloor() throws {
        let region = Self.makeTwoFloorScene()
        #expect(region.mainIslandIDs.count == 2)
        #expect(region.islands.filter { $0.kind == .main }.count == 2)
        #expect(region.isMainSupportedByTrajectory)
        #expect(abs(region.mainArea - (36 - 8 + 36)) < 0.01)
        let upstairs = try #require(region.snapForNavigation(SIMD3(3, 3.2, 3)))
        #expect(abs(upstairs.y - 3.2) < 0.01)
        let downstairs = try #require(region.snapForNavigation(SIMD3(1, 0, 3)))
        #expect(abs(downstairs.y) < 0.01)
    }

    @Test("Multi-floor: routes stay on their storey and never cut through a 1st-floor wall that is open upstairs")
    func routesPerFloorClearance() throws {
        let region = Self.makeTwoFloorScene()
        let finder = NavMeshPathfinder(region: region)
        #expect(finder.clearanceGrids.count == 2)
        // 1st floor, west to east side of the wall block: must go around it (via z < 1 or z > 5).
        let down = try #require(finder.findPath(from: SIMD3(1, 0, 3), to: SIMD3(5, 0, 3)))
        #expect(down.allSatisfy { abs($0.y) < 0.05 })
        for (a, b) in zip(down, down.dropFirst()) {
            for k in 0...20 {
                let p = a + (b - a) * (Float(k) / 20)
                #expect(!(p.x > 2.05 && p.x < 3.95 && p.z > 1.05 && p.z < 4.95), "route crosses the 1st-floor wall at \(p)")
            }
        }
        // 2nd floor, same XZ: straight across.
        let up = try #require(finder.findPath(from: SIMD3(1, 3.2, 3), to: SIMD3(5, 3.2, 3)))
        #expect(up.allSatisfy { abs($0.y - 3.2) < 0.05 })
        let upLength = zip(up, up.dropFirst()).reduce(Float(0)) { $0 + simd_distance($1.0, $1.1) }
        #expect(upLength < 4.6)
        // Storeys are not joined yet (no stair link): no route between them.
        #expect(finder.findPath(from: SIMD3(1, 0, 3), to: SIMD3(5, 3.2, 3)) == nil)
    }

    /// Stairs between the two storeys of `makeTwoFloorScene`: up -Z from (0.5, 0, 5.5) to a landing at 1.6 m,
    /// right turn (+X), up to (4.5, 3.2, 1.0).
    private static func sceneStairs() -> FloorConnection {
        var path: [SIMD3<Float>] = []
        func add(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ n: Int) {
            for k in 0..<n { path.append(simd_mix(a, b, SIMD3(repeating: Float(k) / Float(n)))) }
        }
        add(SIMD3(0.5, 0, 5.5), SIMD3(0.5, 1.6, 2.5), 8)
        add(SIMD3(0.5, 1.6, 2.5), SIMD3(0.5, 1.6, 1.0), 4)
        add(SIMD3(0.5, 1.6, 1.0), SIMD3(1.0, 1.6, 1.0), 2)
        add(SIMD3(1.0, 1.6, 1.0), SIMD3(4.5, 3.2, 1.0), 8)
        path.append(SIMD3(4.5, 3.2, 1.0))
        return FloorConnection(lowerFloorID: 1, upperFloorID: 2, bottom: path.first!, top: path.last!, path: path,
                               landings: [SIMD3(0.6, 1.6, 1.6)], turnsAtLandings: [90], traversalCount: 2)
    }

    @Test("Multi-floor: routes between storeys go via the stairs, with one stairs prompt and the landing turn")
    func routesAcrossFloorsViaStairs() throws {
        let region = Self.makeTwoFloorScene()
        let stairs = Self.sceneStairs()
        let finder = NavMeshPathfinder(region: region, connections: [stairs])
        #expect(finder.bridgeCount == 1)

        let up = try #require(finder.findRoute(from: SIMD3(1, 0, 3), to: SIMD3(5, 3.2, 3)))
        #expect(up.floorChanges.count == 1)
        let change = try #require(up.floorChanges.first)
        #expect(change.isUp && change.fromFloorID == 1 && change.toFloorID == 2 && change.connectionID == stairs.id)
        #expect(abs(up.points[change.startIndex].y) < 0.05 && abs(up.points[change.endIndex].y - 3.2) < 0.05)
        #expect(abs(up.points.first!.y) < 0.05 && abs(up.points.last!.y - 3.2) < 0.05)
        // Height never goes back down on the way up (no dip where the floor leg meets the stairs).
        for (a, b) in zip(up.points, up.points.dropFirst()) { #expect(b.y >= a.y - 0.05, "dip \(a) → \(b)") }
        #expect(finder.findPath(from: SIMD3(1, 0, 3), to: SIMD3(5, 3.2, 3)) == up.points)

        let upManeuvers = RouteManeuverBuilder().maneuvers(for: PathPostProcessor().process(rawPoints: up.points))
        #expect(upManeuvers.filter { $0.kind == .stairsUp }.count == 1)
        #expect(!upManeuvers.contains { $0.kind == .stepUp || $0.kind == .stepDown || $0.kind == .stairsDown })
        let stairsAt = try #require(upManeuvers.first { $0.kind == .stairsUp }).distanceFromStart
        #expect(upManeuvers.contains { $0.kind == .turnRight && $0.distanceFromStart > stairsAt }, "\(upManeuvers.map(\.kind))")
        // The landing turn is reported on the landing and worded for it.
        let landing = try #require(upManeuvers.first { $0.kind == .turnRight && $0.distanceFromStart > stairsAt })
        #expect(landing.onLanding && abs(landing.position.y - 1.6) < 0.05, "\(landing)")
        #expect(!upManeuvers.contains { $0.onLanding && !$0.kind.isTurn })
        let upRoute = PathPostProcessor().process(rawPoints: up.points)
        var session = NavigationSession(targetID: UUID(), targetName: "楼上", route: upRoute, maneuvers: upManeuvers, now: 0)
        let nearLanding = try #require(upRoute.point(atDistance: landing.distanceFromStart - 1.4))
        let update = session.update(userFloorPosition: nearLanding, userForward: SIMD3(0, 0, -1), now: 1)
        #expect(update.announcements.contains(.landingTurn(.turnRight)), "\(update.announcements)")
        #expect(update.instruction == "到平台后右转", "\(update.instruction)")
        let onLanding = try #require(upRoute.point(atDistance: landing.distanceFromStart - 0.3))
        // Facing where the route goes next (already turning), so no "请向右转身" hint takes over.
        let heading = upRoute.horizontalDirection(atDistance: landing.distanceFromStart + 0.5) ?? SIMD3(0, 0, -1)
        let there = session.update(userFloorPosition: onLanding, userForward: heading, now: 2)
        #expect(there.instruction == "在平台上右转", "\(there.instruction)")
        #expect(session.spokenText(for: .landingTurn(.turnRight)) == "到平台后右转")

        let down = try #require(finder.findRoute(from: SIMD3(5, 3.2, 3), to: SIMD3(1, 0, 3)))
        #expect(down.floorChanges.first.map { !$0.isUp } == true)
        let downManeuvers = RouteManeuverBuilder().maneuvers(for: PathPostProcessor().process(rawPoints: down.points))
        #expect(downManeuvers.filter { $0.kind == .stairsDown }.count == 1)
        #expect(downManeuvers.contains { $0.kind == .turnLeft }, "\(downManeuvers.map(\.kind))")

        // Same storey: no stairs even though they exist.
        let flat = try #require(finder.findRoute(from: SIMD3(1, 3.2, 3), to: SIMD3(5, 3.2, 3)))
        #expect(flat.floorChanges.isEmpty)

        // Health report: a 2nd-floor POI counts as reachable once the stairs join the floors.
        let pois = [NamedPOI(name: "楼下", category: .custom, positionInMap: SIMD3(1, 0, 3)),
                    NamedPOI(name: "楼上", category: .custom, positionInMap: SIMD3(5, 3.2, 3))]
        #expect(NavMeshConnectivityAnalyzer().analyze(region: region, pois: pois).unreachablePOINames.count == 1)
        #expect(NavMeshConnectivityAnalyzer().analyze(region: region, pois: pois, connections: [stairs]).unreachablePOINames.isEmpty)

        // On the stairs (no NavMesh): the foot follows the head down onto the stairs line.
        let foot = try #require(FloorTopology.footOnConnection(headInMap: SIMD3(0.6, 0.8 + 1.55, 4.0), connections: [stairs]))
        #expect(abs(foot.y - 0.8) < 0.1)
        #expect(FloorTopology.footOnConnection(headInMap: SIMD3(5, 1.55, 5), connections: [stairs]) == nil)
    }

    @Test("Classifies main floor, cut-off room and bench-top islands; preview and coverage ignore the bench")
    func classifiesIslands() {
        let region = Self.makeScene()
        let kinds = region.islands.map(\.kind)
        #expect(kinds.filter { $0 == .main }.count == 1)
        #expect(kinds.filter { $0 == .elevated }.count == 1)
        #expect(kinds.filter { $0 == .disconnectedFloor }.count == 1)
        #expect(region.isMainSupportedByTrajectory)
        #expect(abs(region.mainArea - (36 - 1.5)) < 0.01)
        #expect(abs(region.floorArea - (36 - 1.5 + 4)) < 0.01)     // bench top excluded
        #expect(region.polygonIndices(of: [.main]).count == 144 - 6)
        #expect(region.polygonIndices(of: [.disconnectedFloor]).count == 16)
    }

    @Test("Points beside or under a bench snap to the floor, never onto the bench top")
    func snapsToFloorNotBenchTop() throws {
        let region = Self.makeScene()
        // Standing right next to the bench centre, at floor height.
        let snap = try #require(region.nearestPoint(to: SIMD3(3.2, 0, 3.0), kinds: [.main, .disconnectedFloor]))
        #expect(snap.kind == .main)
        #expect(abs(snap.point.y) < 0.01)
        #expect(snap.horizontalDistance > 0.4 && snap.horizontalDistance < 0.55)

        let target = try #require(region.snapForNavigation(SIMD3(3.2, 0, 3.0)))
        #expect(abs(target.y) < 0.01)
        // Inside the floor polygon footprint the XZ is kept.
        let inside = try #require(region.snapForNavigation(SIMD3(1.2, 0.05, 4.4)))
        #expect(simd_distance(inside, SIMD3(1.2, 0, 4.4)) < 1e-3)
        // The cut-off room is not a valid navigation endpoint.
        #expect(region.snapForNavigation(SIMD3(9, 0, 1)) == nil)
    }

    @Test("Health report: bench-side POI counts as connected, cut-off room POI is flagged, single POI never crashes")
    func healthReportUsesMainIsland() {
        let region = Self.makeScene()
        let analyzer = NavMeshConnectivityAnalyzer()
        let report = analyzer.analyze(region: region, pois: [
            NamedPOI(name: "实验台旁", category: .room, positionInMap: SIMD3(3.2, 0, 3.0)),
            NamedPOI(name: "大厅", category: .corridor, positionInMap: SIMD3(1, 0, 1)),
            NamedPOI(name: "小房间", category: .room, positionInMap: SIMD3(9, 0, 1))
        ])
        #expect(report.connectedPOICount == 2)
        #expect(report.unreachablePOINames == ["小房间"])
        #expect(report.offMeshPOINames.isEmpty)
        #expect(report.islandCount == 2)                              // bench top not counted
        #expect(abs(report.largestIslandCoverageRatio - 34.5 / 38.5) < 0.01)

        let single = analyzer.analyze(region: region, pois: [
            NamedPOI(name: "小房间", category: .room, positionInMap: SIMD3(9, 0, 1))
        ])
        #expect(single.unreachablePOINames == ["小房间"])
        #expect(single.summaryText.contains("小房间"))
    }

    @Test("A raised platform people walked on is floor, not furniture")
    func walkedPlatformIsNotElevated() {
        var vertices: [SIMD3<Float>] = []
        var polys: [[Int]] = []
        Self.gridPolys(x0: 0, x1: 4, z0: 0, z1: 4, y: 0, vertices: &vertices, polys: &polys)
        Self.gridPolys(x0: 6, x1: 8, z0: 0, z1: 2, y: 0.5, vertices: &vertices, polys: &polys)
        let region = NavMeshWalkableRegion(
            vertices: vertices, polygonIndices: polys, floorElevations: [0],
            trajectory: [SIMD3(1, 0, 1), SIMD3(2, 0, 1), SIMD3(7, 0.5, 1)]
        )
        #expect(!region.islands.contains { $0.kind == .elevated })
    }
}

extension MeshCleanerTests {
    /// Vertical strip of 0.1 m wide quads in the plane z = `z` (x0…x1), from y0 to y1, all labelled `cls`.
    private static func appendWallStrip(
        x0: Float, x1: Float, z: Float, y0: Float = 0, y1: Float, cls: SemanticSurfaceClass,
        vertices: inout [SIMD3<Float>], indices: inout [UInt32], classes: inout [UInt8]
    ) {
        var x = x0
        while x < x1 - 1e-4 {
            var y = y0
            while y < y1 - 1e-4 {
                let base = UInt32(vertices.count)
                vertices += [SIMD3(x, y, z), SIMD3(x + 0.1, y, z), SIMD3(x + 0.1, y + 0.1, z), SIMD3(x, y + 0.1, z)]
                indices += [base, base + 1, base + 2, base, base + 2, base + 3]
                classes += [cls.rawValue, cls.rawValue]
                y += 0.1
            }
            x += 0.1
        }
    }

    /// Same as `appendWallStrip` but in the plane x = `x` (z0…z1).
    private static func appendWallStripX(
        x: Float, z0: Float, z1: Float, y1: Float, cls: SemanticSurfaceClass,
        vertices: inout [SIMD3<Float>], indices: inout [UInt32], classes: inout [UInt8]
    ) {
        var z = z0
        while z < z1 - 1e-4 {
            var y: Float = 0
            while y < y1 - 1e-4 {
                let base = UInt32(vertices.count)
                vertices += [SIMD3(x, y, z), SIMD3(x, y, z + 0.1), SIMD3(x, y + 0.1, z + 0.1), SIMD3(x, y + 0.1, z)]
                indices += [base, base + 1, base + 2, base, base + 2, base + 3]
                classes += [cls.rawValue, cls.rawValue]
                y += 0.1
            }
            z += 0.1
        }
    }

    private static func navObstacleCentroids(_ cleaned: CleanedBuildingGeometry) -> [SIMD3<Float>] {
        let nav = cleaned.navMeshBuffers
        return (0..<nav.triangleCount).compactMap { t in
            let a = nav.vertices[Int(nav.triangleIndices[t * 3])]
            let b = nav.vertices[Int(nav.triangleIndices[t * 3 + 1])]
            let c = nav.vertices[Int(nav.triangleIndices[t * 3 + 2])]
            let centroid = (a + b + c) / 3
            return centroid.y > 0.15 ? centroid : nil
        }
    }

    @Test("A 0.7 m doorway the user walked through is cleared ≥0.9 m wide (even a door leaf labelled glass), a glass wall beside an open corridor is kept")
    func walkedNarrowDoorwayIsWidenedButGlassWallKept() {
        var vertices: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var classes: [UInt8] = []
        Self.appendFloorGrid(x0: 0, x1: 6, z0: 0, z1: 6, y: 0, vertices: &vertices, indices: &indices, classes: &classes)
        // Wall across z = 3.5 with a 0.7 m gap (x 2.65…3.35); the jamb right of the gap is an open door
        // leaf that got labelled as glass.
        Self.appendWallStrip(x0: 0, x1: 2.65, z: 3.5, y1: 2.4, cls: .wall, vertices: &vertices, indices: &indices, classes: &classes)
        Self.appendWallStrip(x0: 3.35, x1: 3.75, z: 3.5, y1: 2.0, cls: .window, vertices: &vertices, indices: &indices, classes: &classes)
        Self.appendWallStrip(x0: 3.75, x1: 6, z: 3.5, y1: 2.4, cls: .wall, vertices: &vertices, indices: &indices, classes: &classes)
        // Glass wall running beside the open corridor, 0.4 m from the path (nothing on the other side).
        Self.appendWallStripX(x: 3.4, z0: 0.3, z1: 2.3, y1: 2.4, cls: .window, vertices: &vertices, indices: &indices, classes: &classes)

        let chunk = CapturedMeshChunk(id: UUID(), vertices: vertices, triangleIndices: indices, faceClassifications: classes)
        let trajectory = stride(from: Float(0.5), through: 5.5, by: 0.3).map {
            WalkedTrajectoryPoint(positionInMap: SIMD3(3.0, 0, $0))
        }
        let cleaned = MeshCleaner().clean(chunks: [chunk], planes: [], walkedTrajectory: trajectory)
        let obstacles = Self.navObstacleCentroids(cleaned)

        #expect(cleaned.widenedDoorwaySegments > 0)
        // Door line: nothing below head height left within 0.45 m of the walked line.
        let inDoorway = obstacles.filter { abs($0.z - 3.5) < 0.05 && abs($0.x - 3.0) < 0.45 && $0.y < 2.0 }
        #expect(inDoorway.isEmpty)
        // Walls beyond the widened corridor stay.
        #expect(obstacles.contains { abs($0.z - 3.5) < 0.05 && $0.x < 2.4 })
        #expect(obstacles.contains { abs($0.z - 3.5) < 0.05 && $0.x > 3.8 })
        // The corridor-side glass wall (one-sided, 0.4 m away) is untouched: every one of its 20 columns ×
        // 22 rows (above the 0.15 m filter, below the ceiling cut) is still an obstacle.
        let glassWall = obstacles.filter { abs($0.x - 3.4) < 0.01 }
        #expect(glassWall.count == 2 * 20 * 22)
    }
}

extension NavMeshWalkableRegionTests {
    @Test("User floor position snaps to the main floor even with the head right above a bench top")
    func userFloorPositionIgnoresBenchTop() throws {
        let region = Self.makeScene()
        let open = try #require(region.userFloorPosition(headInMap: SIMD3(1.2, 1.55, 1.1)))
        #expect(abs(open.y) < 1e-3 && simd_distance(open, SIMD3(1.2, 0, 1.1)) < 1e-3)
        // Over the bench (top at 0.75 m): the feet go to the floor next to it, never onto the bench.
        let bench = try #require(region.userFloorPosition(headInMap: SIMD3(3.2, 1.55, 3.0)))
        #expect(abs(bench.y) < 1e-3)
        // A wheelchair user's lower eye height still lands on the floor.
        let seated = try #require(region.userFloorPosition(headInMap: SIMD3(1, 1.2, 1)))
        #expect(abs(seated.y) < 1e-3)
        #expect(region.userFloorPosition(headInMap: SIMD3(9, 1.55, 1)) == nil) // cut-off room
    }
}

struct NavigationSessionTests {
    private static let processor = PathPostProcessor()

    /// 5 m north (−Z), then 4 m west (−X): one left turn at (0, 0, −5).
    private static func lRoute() -> ProcessedRoute {
        processor.process(rawPoints: [SIMD3(0, 0, 0), SIMD3(0, 0, -5), SIMD3(-4, 0, -5)])
    }

    private static func straightRoute(length: Float = 10) -> ProcessedRoute {
        processor.process(rawPoints: [SIMD3(0, 0, 0), SIMD3(0, 0, -length)])
    }

    @Test("Finds a left turn, merges a corner split over several nodes, and finds a step mid-segment")
    func buildsManeuvers() throws {
        let builder = RouteManeuverBuilder()
        let turns = builder.maneuvers(for: Self.lRoute())
        #expect(turns.count == 1)
        let turn = try #require(turns.first)
        #expect(turn.kind == .turnLeft)
        #expect(abs(turn.distanceFromStart - 5) < 1e-3)
        #expect(simd_distance(turn.outgoingDirection, SIMD3(-1, 0, 0)) < 1e-3)

        // The same 90° right turn cut into three small corners within 1 m → one maneuver.
        let split = Self.processor.process(rawPoints: [
            SIMD3(0, 0, 0), SIMD3(0, 0, -4.6), SIMD3(0.15, 0, -4.9), SIMD3(0.4, 0, -5), SIMD3(4, 0, -5)
        ])
        let splitTurns = builder.maneuvers(for: split)
        #expect(splitTurns.map(\.kind) == [.turnRight])

        // Gentle 20° bend is not announced.
        let bend = Self.processor.process(rawPoints: [SIMD3(0, 0, 0), SIMD3(0, 0, -5), SIMD3(-1.8, 0, -10)])
        #expect(builder.maneuvers(for: bend).isEmpty)

        // An 18 cm step at z = −3 inside one straight segment, visible only through the floor sampler.
        let steps = builder.maneuvers(for: Self.straightRoute(), floorHeight: { p -> Float? in p.z < -3 ? Float(0.18) : Float(0) })
        #expect(steps.count == 1)
        let step = try #require(steps.first)
        #expect(step.kind == .stepUp)
        #expect(abs(step.distanceFromStart - 3) < 0.2)
    }

    @Test("Progress along the route lowers the remaining distance and the instruction counts down to the turn")
    func progressAndInstructions() {
        let route = Self.lRoute()
        var session = NavigationSession(targetID: UUID(), targetName: "活动室", route: route, maneuvers: RouteManeuverBuilder().maneuvers(for: route), now: 0)
        let start = session.update(userFloorPosition: SIMD3(0, 0, -0.5), userForward: SIMD3(0, 0, -1), now: 0.1)
        #expect(abs(start.remainingDistance - 8.5) < 0.05)
        #expect(start.instruction == "5 米后左转" || start.instruction == "4 米后左转")
        #expect(start.announcements.isEmpty)

        let near = session.update(userFloorPosition: SIMD3(0, 0, -3), userForward: SIMD3(0, 0, -1), now: 1)
        #expect(near.remainingDistance < start.remainingDistance)
        #expect(near.instruction == "2 米后左转")
        #expect(near.announcements == [.maneuver(.turnLeft)])
        #expect(session.spokenText(for: .maneuver(.turnLeft)) == "前方左转")

        // The prompt is spoken once only.
        let again = session.update(userFloorPosition: SIMD3(0, 0, -3.2), userForward: SIMD3(0, 0, -1), now: 1.1)
        #expect(again.announcements.isEmpty)

        // After the turn, within 3 m of the goal.
        let approach = session.update(userFloorPosition: SIMD3(-1.5, 0, -5), userForward: SIMD3(-1, 0, 0), now: 3)
        #expect(approach.isApproaching)
        #expect(approach.instruction == "目的地就在前方")
        #expect(approach.announcements == [.approaching])
    }

    @Test("Reroutes only after 2 s off route and at most every 3 s; a failed attempt is rate-limited too")
    func debouncedReroute() {
        var session = NavigationSession(targetID: UUID(), targetName: "A", route: Self.straightRoute(), maneuvers: [], now: 0)
        let off = SIMD3<Float>(1.6, 0, -4)
        #expect(!session.update(userFloorPosition: off, now: 5.0).needsReroute)
        #expect(!session.update(userFloorPosition: off, now: 6.5).needsReroute)
        // Stepping back onto the route resets the timer.
        #expect(!session.update(userFloorPosition: SIMD3(0.2, 0, -4), now: 6.8).needsReroute)
        #expect(!session.update(userFloorPosition: off, now: 7.0).needsReroute)
        #expect(!session.update(userFloorPosition: off, now: 8.5).needsReroute)
        #expect(session.update(userFloorPosition: off, now: 9.1).needsReroute)

        session.markRerouteAttempted(now: 9.1)
        #expect(!session.update(userFloorPosition: off, now: 9.2).needsReroute)
        #expect(!session.update(userFloorPosition: off, now: 11.5).needsReroute) // 2.3 s off route but < 3 s since attempt
        #expect(session.update(userFloorPosition: off, now: 12.2).needsReroute)

        let newRoute = Self.processor.process(rawPoints: [off, SIMD3(0, 0, -10)])
        session.replaceRoute(newRoute, maneuvers: [], now: 12.3)
        #expect(session.rerouteCount == 1)
        #expect(!session.update(userFloorPosition: off, now: 12.4).needsReroute)
    }

    @Test("Arrival needs a 0.6 s dwell within 0.5 m; walking past the goal does not count")
    func debouncedArrival() {
        var session = NavigationSession(targetID: UUID(), targetName: "护士站", route: Self.straightRoute(length: 6), maneuvers: [], now: 0)
        let goal = SIMD3<Float>(0, 0, -6)
        #expect(!session.update(userFloorPosition: goal + SIMD3(0.5, 0, 0), now: 1.0).hasArrived)
        // Leaves the arrival zone before the dwell completes.
        #expect(!session.update(userFloorPosition: goal + SIMD3(0, 0, -1.6), now: 1.3).hasArrived)
        #expect(!session.update(userFloorPosition: goal + SIMD3(0.5, 0, 0), now: 1.4).hasArrived)
        let arrived = session.update(userFloorPosition: goal + SIMD3(0.5, 0, 0), now: 2.1)
        #expect(arrived.hasArrived)
        #expect(arrived.announcements == [.arrived])
        #expect(arrived.instruction == "已到达 护士站")
        #expect(session.spokenText(for: .arrived) == "已到达护士站")
        // Arrival is final and announced once.
        let after = session.update(userFloorPosition: SIMD3(0, 0, 0), now: 3)
        #expect(after.hasArrived && after.announcements.isEmpty)
    }

    @Test("Stopping 0.8 m short counts only after a 2.5 s wait; 1 m away never does")
    func stoppedShortArrival() {
        var session = NavigationSession(targetID: UUID(), targetName: "102 房", route: Self.straightRoute(length: 6), maneuvers: [], now: 0)
        let goal = SIMD3<Float>(0, 0, -6)
        let short = goal + SIMD3(0, 0, 0.8)
        #expect(!session.update(userFloorPosition: short, now: 1.0).hasArrived)
        #expect(!session.update(userFloorPosition: short, now: 2.0).hasArrived) // old 1 m rule would have arrived here
        #expect(!session.update(userFloorPosition: short, now: 3.4).hasArrived)
        #expect(session.update(userFloorPosition: short, now: 3.6).hasArrived)

        var far = NavigationSession(targetID: UUID(), targetName: "102 房", route: Self.straightRoute(length: 6), maneuvers: [], now: 0)
        for t in stride(from: 1.0, through: 10.0, by: 0.5) {
            #expect(!far.update(userFloorPosition: goal + SIMD3(0, 0, 1.0), now: t).hasArrived)
        }
    }

    @Test("Last 2 m: straight-line distance and direction relative to the user's facing, announced once")
    func finalApproach() throws {
        var session = NavigationSession(targetID: UUID(), targetName: "102 房", route: Self.straightRoute(length: 6), maneuvers: [], now: 0)
        let goal = SIMD3<Float>(0, 0, -6)
        let mid = session.update(userFloorPosition: SIMD3(0, 0, -2), userForward: SIMD3(0, 0, -1), now: 1)
        #expect(mid.finalApproach == nil)

        let ahead = session.update(userFloorPosition: goal + SIMD3(0, 0, 1.5), userForward: SIMD3(0, 0, -1), now: 2)
        let fa = try #require(ahead.finalApproach)
        #expect(abs(fa.distance - 1.5) < 1e-3)
        #expect(fa.directionText == "正前方")
        #expect(ahead.instruction == "目的地在正前方 1.5 米")
        #expect(ahead.announcements == [.finalApproach("正前方")])
        #expect(session.spokenText(for: .finalApproach("正前方")) == "目的地就在正前方")

        // Facing north with the door 1 m to the east → right side; no second announcement.
        let right = session.update(userFloorPosition: goal + SIMD3(-1, 0, 0), userForward: SIMD3(0, 0, -1), now: 3)
        #expect(right.finalApproach?.directionText == "右侧")
        #expect(right.announcements.isEmpty)
        // Walked past it: behind.
        let behind = session.update(userFloorPosition: goal + SIMD3(0, 0, -1.2), userForward: SIMD3(0, 0, -1), now: 4)
        #expect(behind.instruction == "目的地在身后，请转身")
    }

    @Test("Facing away from the route asks the user to turn around, with hysteresis")
    func turnAroundHint() {
        var session = NavigationSession(targetID: UUID(), targetName: "A", route: Self.straightRoute(), maneuvers: [], now: 0)
        let p = SIMD3<Float>(0, 0, -0.2)
        let back = session.update(userFloorPosition: p, userForward: SIMD3(0.2, 0, 1), now: 0.1)
        #expect(back.turnAroundHint != 0)
        #expect(back.instruction.hasPrefix("请向"))
        // 60° off: still inside the hysteresis band, keep the hint.
        let partial = session.update(userFloorPosition: p, userForward: SIMD3(sin(Float.pi / 3), 0, -cos(Float.pi / 3)), now: 0.2)
        #expect(partial.turnAroundHint != 0)
        let aligned = session.update(userFloorPosition: p, userForward: SIMD3(0, 0, -1), now: 0.3)
        #expect(aligned.turnAroundHint == 0)
        #expect(aligned.instruction == "直行 10 米")
    }
}

extension NavMeshWalkableRegionTests {
    /// Samples every 5 cm along a polyline (XZ).
    private static func samples(_ path: [SIMD3<Float>]) -> [SIMD3<Float>] {
        var out: [SIMD3<Float>] = []
        for i in 0..<(path.count - 1) {
            let a = path[i], b = path[i + 1]
            let n = max(1, Int(simd_distance(a, b) / 0.05))
            for k in 0...n { out.append(a + (b - a) * (Float(k) / Float(n))) }
        }
        return out
    }

    @Test("Pathfinder goes around a bench with corner clearance, straight in the open, nil to a cut-off room")
    func pathfinderAvoidsObstacles() throws {
        let region = Self.makeScene()
        let finder = NavMeshPathfinder(region: region)

        let around = try #require(finder.findPath(from: SIMD3(1.2, 0, 3.1), to: SIMD3(5.4, 0, 3.0)))
        #expect(around.count >= 3) // must bend around the bench
        for p in Self.samples(around) {
            let insideBench = p.x > 2.5 && p.x < 4.0 && p.z > 2.5 && p.z < 3.5
            #expect(!insideBench, "path crosses the bench at \(p)")
            #expect(abs(p.y) < 0.05, "path left the floor at \(p)")
        }
        // Corners keep extra distance from the bench corners (portal inset 0.175 m on 0.5 m portals).
        let benchCorners: [SIMD2<Float>] = [SIMD2(2.5, 2.5), SIMD2(4, 2.5), SIMD2(2.5, 3.5), SIMD2(4, 3.5)]
        for p in around.dropFirst().dropLast() {
            let d = benchCorners.map { simd_distance($0, SIMD2(p.x, p.z)) }.min() ?? 0
            #expect(d > 0.15, "corner \(p) hugs the bench")
        }

        let open = try #require(finder.findPath(from: SIMD3(0.8, 0, 1.1), to: SIMD3(5.2, 0, 1.3)))
        #expect(open.count == 2)

        #expect(finder.findPath(from: SIMD3(1, 0, 1), to: SIMD3(9, 0, 1)) == nil)
    }

    @Test("Pathfinder stays inside an L-shaped corridor and turns once")
    func pathfinderFollowsLCorridor() throws {
        var vertices: [SIMD3<Float>] = []
        var polys: [[Int]] = []
        Self.gridPolys(x0: 0, x1: 4, z0: 0, z1: 1, y: 0, vertices: &vertices, polys: &polys)
        Self.gridPolys(x0: 3, x1: 4, z0: 1, z1: 6, y: 0, vertices: &vertices, polys: &polys)
        let region = NavMeshWalkableRegion(vertices: vertices, polygonIndices: polys, floorElevations: [0])
        let path = try #require(NavMeshPathfinder(region: region).findPath(from: SIMD3(0.4, 0, 0.6), to: SIMD3(3.6, 0, 5.6)))
        for p in Self.samples(path) {
            let inside = (p.x >= -1e-3 && p.x <= 4.001 && p.z >= -1e-3 && p.z <= 1.001) || (p.x >= 2.999 && p.x <= 4.001 && p.z >= -1e-3 && p.z <= 6.001)
            #expect(inside, "path leaves the corridor at \(p)")
        }
        #expect((3...6).contains(path.count), "\(path)") // the inner corner may be rounded by a few waypoints
        // Centred in the 1 m wide corridor: along the long legs the route keeps ≥ 0.35 m from both walls.
        for p in Self.samples(path) where p.x < 2.5 {
            #expect(p.z > 0.35 && p.z < 0.65, "not centred at \(p)")
        }
        for p in Self.samples(path) where p.z > 1.5 && p.z < 5.5 {
            #expect(p.x > 3.35 && p.x < 3.65, "not centred at \(p)")
        }
        let maneuvers = RouteManeuverBuilder().maneuvers(for: PathPostProcessor().process(rawPoints: path))
        #expect(maneuvers.count == 1 && maneuvers.first?.kind.isTurn == true)
    }

    @Test("Polygon A* gives the goal polygon h = 0, so a side branch is not expanded first")
    func polygonAStarDoesNotOvercountGoalLeg() throws {
        // Three 2 m squares in a row (P0 | P1 | P2) plus a dead-end P3 hanging off P1:
        //   z 0 ┌────┬────┬────┐
        //       │ P0 │ P1 │ P2 │   start (1, 1) in P0, goal (5, 1) in P2
        //   z 2 └────┼────┼────┘
        //            │ P3 │
        //   z 4      └────┘
        // P2 is reached with g = 4 and must be popped at f = 4, before P3 (f ≈ 4.65). Counting the last leg
        // twice (f = 5) made A* expand P3 first.
        let vertices: [SIMD3<Float>] = [
            SIMD3(0, 0, 0), SIMD3(2, 0, 0), SIMD3(4, 0, 0), SIMD3(6, 0, 0),
            SIMD3(0, 0, 2), SIMD3(2, 0, 2), SIMD3(4, 0, 2), SIMD3(6, 0, 2),
            SIMD3(2, 0, 4), SIMD3(4, 0, 4),
        ]
        let polys: [[Int]] = [[0, 4, 5, 1], [1, 5, 6, 2], [2, 6, 7, 3], [5, 8, 9, 6]]
        let region = NavMeshWalkableRegion(vertices: vertices, polygonIndices: polys, floorElevations: [0])
        let finder = NavMeshPathfinder(region: region)
        let start = SIMD3<Float>(1, 0, 1), goal = SIMD3<Float>(5, 0, 1)
        let s = try #require(region.nearestPoint(to: start, kinds: [.main], maxHorizontalDistance: 0.1, maxVerticalDistance: 0.1))
        let g = try #require(region.nearestPoint(to: goal, kinds: [.main], maxHorizontalDistance: 0.1, maxVerticalDistance: 0.1))
        let side = try #require(region.nearestPoint(to: SIMD3(3, 0, 3), kinds: [.main], maxHorizontalDistance: 0.1, maxVerticalDistance: 0.1))

        let corridor = try #require(finder.polygonCorridor(from: s.polygon, startPoint: s.point, to: g.polygon, goalPoint: g.point))
        #expect(corridor.polygons.count == 3 && corridor.polygons.first == s.polygon && corridor.polygons.last == g.polygon)
        #expect(!corridor.polygons.contains(side.polygon))
        #expect(corridor.portals.count == 2)
        #expect(corridor.expandedPolygons == 2, "expanded \(corridor.expandedPolygons) polygons; only P0 and P1 are needed")
    }
}

@Suite("Relocalization progress")
struct RelocalizationProgressTests {
    @Test("Searching → move hint after 8 s; converging bar follows the floor error; aligned is full")
    func stages() {
        let start = RelocalizationProgress.evaluate(elapsed: 2, trackedAnchors: 0, totalAnchors: 23, floorOffset: nil, isAligned: false)
        #expect(start.stage == .searching && start.voiceKey == nil)
        let stuck = RelocalizationProgress.evaluate(elapsed: 12, trackedAnchors: 0, totalAnchors: 23, floorOffset: nil, isAligned: false)
        #expect(stuck.voiceKey == "searchingMove" && stuck.hint.contains("走廊"))
        #expect(stuck.fraction > start.fraction && stuck.fraction <= 0.3)

        // Device log 12-06: anchors back with the floor 0.67 m off, then corrected.
        let far = RelocalizationProgress.evaluate(elapsed: 20, trackedAnchors: 9, totalAnchors: 23, floorOffset: -0.67, isAligned: false)
        let near = RelocalizationProgress.evaluate(elapsed: 40, trackedAnchors: 9, totalAnchors: 23, floorOffset: 0.4, isAligned: false)
        #expect(far.stage == .converging && far.voiceKey == "converging")
        #expect(far.hint.contains("0.7"))
        #expect(far.fraction >= 0.4 && near.fraction > far.fraction && near.fraction < 0.96)
        #expect(RelocalizationProgress.spokenText(for: "converging") != nil)

        let done = RelocalizationProgress.evaluate(elapsed: 41, trackedAnchors: 9, totalAnchors: 23, floorOffset: 0.05, isAligned: true)
        #expect(done.stage == .aligned && done.fraction == 1)
    }
}

@Suite("Route waypoint planner")
struct RouteWaypointPlannerTests {
    private static let processor = PathPostProcessor()
    private static let builder = RouteManeuverBuilder()
    private static let planner = RouteWaypointPlanner()

    private static func plan(_ points: [SIMD3<Float>]) -> (ProcessedRoute, [RouteMarker]) {
        let route = processor.process(rawPoints: points)
        return (route, planner.markers(for: route, maneuvers: builder.maneuvers(for: route)))
    }

    @Test("A turn gets plain beacons before and after it and the turn sign exactly on the corner")
    func turnBeforeAndAfter() {
        let (_, markers) = Self.plan([SIMD3(0, 0, 0), SIMD3(0, 0, -5), SIMD3(-4, 0, -5)])
        #expect(markers.map(\.role) == [.beforeTurn, .turn(.turnLeft), .afterTurn])
        #expect(abs(markers[0].distanceFromStart - 2.5) < 1e-3)
        #expect(abs(markers[1].distanceFromStart - 5) < 1e-3)
        #expect(simd_distance(markers[1].position, SIMD3(0, 0, -5)) < 1e-3)
        #expect(abs(markers[2].distanceFromStart - 6.5) < 1e-3)
        #expect(markers[1].visibleUntil > 5) // turn sign stays until the user is past the corner
    }

    @Test("Long straight stretches always have a beacon within 6 m")
    func fillsLongStraights() {
        let (straight, plain) = Self.plan([SIMD3(0, 0, 0), SIMD3(0, 0, -20)])
        #expect(plain.count == 3)
        #expect(plain.allSatisfy { $0.role == .straight })
        Self.expectGaps(plain, total: straight.totalLength)

        let (longL, markers) = Self.plan([SIMD3(0, 0, 0), SIMD3(0, 0, -15), SIMD3(-12, 0, -15)])
        #expect(markers.filter { $0.turnKind != nil }.count == 1)
        #expect(markers.contains { $0.role == .afterTurn })
        Self.expectGaps(markers, total: longL.totalLength)
        #expect(markers.allSatisfy { $0.distanceFromStart <= longL.totalLength - 1.5 })
    }

    @Test("Consecutive turns keep both turn signs and do not stack beacons")
    func sBend() {
        let (_, markers) = Self.plan([SIMD3(0, 0, 0), SIMD3(0, 0, -5), SIMD3(-1.5, 0, -5), SIMD3(-1.5, 0, -10)])
        #expect(markers.compactMap(\.turnKind) == [.turnLeft, .turnRight])
        for (a, b) in zip(markers, markers.dropFirst()) {
            #expect(b.distanceFromStart - a.distanceFromStart >= 0.5)
        }
        // The second turn sign sits after the first corner, not before it.
        #expect(markers.filter { $0.turnKind != nil }[1].distanceFromStart > 5)
    }

    @Test("A kink right before the destination gets no sign and leaves no 'turn ahead' beacon")
    func noOrphanBeforeTurnAtDestination() {
        // 12 m straight, then a 0.3 m dog-leg into the destination (device route 12-06: slightLeft@42.4 of 42.5 m).
        let (route, markers) = Self.plan([SIMD3(0, 0, 0), SIMD3(0, 0, -12), SIMD3(-0.3, 0, -12.3)])
        #expect(markers.allSatisfy { $0.turnKind == nil })
        #expect(!markers.contains { $0.role == .beforeTurn })
        Self.expectGaps(markers, total: route.totalLength - 1.5)
    }

    private static func expectGaps(_ markers: [RouteMarker], total: Float) {
        let stops = [Float(0)] + markers.map(\.distanceFromStart) + [total]
        for (a, b) in zip(stops, stops.dropFirst()) {
            #expect(b - a <= 6.01, "gap \(a)…\(b)")
        }
    }
}

@Suite("Navigation run log")
struct NavigationRunLogTests {
    private static func recorder() -> NavigationRunRecorder {
        NavigationRunRecorder(
            mapID: UUID(), mapName: "测试", targetID: UUID(), targetName: "活动室",
            targetPosition: SIMD3(0, 0, -10), startPosition: SIMD3(0, 0, 0),
            route: [SIMD3(0, 0, 0), SIMD3(0, 0, -10)], routeLength: 10,
            relocalizeSeconds: 4.2, reusedAlignment: false, startedAt: Date(timeIntervalSince1970: 0)
        )
    }

    @Test("Prompts: speech with cut-off / muted flags, HUD changes only, head height in the trace; old logs still read")
    func prompts() throws {
        var r = Self.recorder()
        r.recordPhase(t: 0, phase: "inspectingRealScale")
        r.recordSpeech(t: 0.1, text: "开始导航", along: 0, interruptedPrevious: false)
        r.recordHUD(t: 0.2, text: "直行 10 米", along: 0.1)
        r.recordHUD(t: 0.3, text: "直行 10 米", along: 0.2)   // unchanged: not kept
        r.recordHUD(t: 1.4, text: "这一段还有五级", along: 1.2)
        r.recordSpeech(t: 1.5, text: "到平台后右转，下一段十二级", along: 1.3, interruptedPrevious: true)
        r.recordSpeech(t: 1.6, text: "最后一级", along: 1.4, interruptedPrevious: false, muted: true)
        r.recordSample(t: 2, position: SIMD3(0, 0.3, -1), lateral: 0.1, along: 1, headY: 1.85)
        let log = r.log
        #expect(log.phaseEvents?.first?.phase == "inspectingRealScale")
        let prompts = try #require(log.prompts)
        #expect(prompts.map(\.kind) == [.speech, .hud, .hud, .speech, .speech])
        #expect(prompts.map(\.text) == ["开始导航", "直行 10 米", "这一段还有五级", "到平台后右转，下一段十二级", "最后一级"])
        #expect(prompts[3].interruptedPrevious == true && prompts[0].interruptedPrevious == nil)
        #expect(prompts[4].muted == true && prompts[3].muted == nil)
        #expect(log.trace.last?.headY == 1.85)
        let decoded = try JSONDecoder().decode(NavigationRunLog.self, from: JSONEncoder().encode(log))
        #expect(decoded == log)
        // A log written before prompts / head height existed still decodes.
        var old = try JSONSerialization.jsonObject(with: JSONEncoder().encode(log)) as! [String: Any]
        old["prompts"] = nil
        old["trace"] = (old["trace"] as! [[String: Any]]).map { var p = $0; p["headY"] = nil; return p }
        let legacy = try JSONDecoder().decode(NavigationRunLog.self, from: JSONSerialization.data(withJSONObject: old))
        #expect(legacy.prompts == nil && legacy.trace.last?.headY == nil)
    }

    @Test("Accumulates distance, off-route time, tracking gaps, reroutes and arrival")
    func accumulates() {
        var r = Self.recorder()
        for k in 0...20 {
            let t = Double(k) * 0.1
            r.recordSample(t: t, position: SIMD3(0, 0, -Float(k) * 0.1), lateral: k >= 10 ? 1.5 : 0.2)
        }
        r.recordTrackingLost(t: 2.1)
        r.recordTrackingLost(t: 2.5) // still the same gap
        r.recordSample(t: 3.1, position: SIMD3(0, 0, -2.1), lateral: 0.3)
        r.recordReroute(t: 3.2, position: SIMD3(0, 0, -2.1), newRouteLength: 8)
        // A 5 m alignment snap must not count as walked distance.
        r.recordSample(t: 3.3, position: SIMD3(5, 0, -2.1), lateral: 0.3)
        r.recordArrival(t: 9, distanceToTarget: 0.8)
        r.finish(outcome: .cancelled, t: 10, at: Date(timeIntervalSince1970: 10))

        let log = r.log
        #expect(abs(log.walkedDistance - 2.1) < 1e-3)
        #expect(abs(log.offRouteSeconds - 1.1) < 1e-4)  // samples 10…20, 0.1 s each
        #expect(log.trackingGaps.count == 1 && abs(log.trackingGaps[0].duration - 1.0) < 1e-6)
        #expect(log.reroutes.count == 1)
        #expect(log.maxLateral == 1.5)
        #expect(log.trace.count >= 5) // every 0.25 s
        #expect(log.outcome == .arrived) // arrival was detected before the user ended it
        #expect(log.durationSeconds == 10)
    }

    @Test("Ground truth error and alignment events")
    func groundTruthAndAlignment() {
        var r = Self.recorder()
        r.recordGroundTruth(position: SIMD3(0.3, 0.5, -9.6))
        #expect(abs((r.log.groundTruthError ?? 0) - 0.5) < 1e-4)

        let a = matrix_identity_float4x4
        var b = matrix_identity_float4x4
        b.columns.3 = SIMD4(0.05, 0, 0, 1)
        r.recordAlignment(t: 1, anchorSwitched: false, current: a, target: b) // small, same anchor → ignored
        r.recordAlignment(t: 2, anchorSwitched: true, current: a, target: b)
        b.columns.3 = SIMD4(0.4, 0, 0, 1)
        r.recordAlignment(t: 3, anchorSwitched: false, current: a, target: b)
        r.recordAlignment(t: 3.5, anchorSwitched: false, current: a, target: b) // throttled
        #expect(r.log.alignmentEvents.map(\.anchorSwitched) == [true, false])
        #expect(abs(r.log.alignmentEvents[1].translationOffset - 0.4) < 1e-4)
    }

    @Test("Summary, store round trip and bundle export")
    func summaryAndStore() throws {
        var arrived = Self.recorder()
        arrived.recordArrival(t: 20, distanceToTarget: 0.9)
        arrived.recordGroundTruth(position: SIMD3(0, 0, -9.7))
        arrived.finish(outcome: .cancelled, t: 25)
        var cancelled = Self.recorder()
        cancelled.recordReroute(t: 1, position: .zero, newRouteLength: 9)
        cancelled.finish(outcome: .cancelled, t: 5)
        var clock = StartClock()
        clock.mark("path")
        clock.mark("arrows")
        cancelled.recordStart(clock.steps)

        let summary = NavigationRunSummary(runs: [arrived.log, cancelled.log])
        #expect(summary.runCount == 2 && summary.arrivedCount == 1)
        #expect(summary.arrivalRate == 0.5)
        #expect(abs((summary.medianGroundTruthError ?? 0) - 0.3) < 1e-4)
        #expect(summary.reroutesPerRun == 0.5)
        #expect(abs((summary.medianRelocalizeSeconds ?? 0) - 4.2) < 1e-9)

        let root = FileManager.default.temporaryDirectory.appendingPathComponent("navlog-\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: root) }
        let store = NavigationLogStore(rootURL: root)
        try store.save(arrived.log)
        try store.save(cancelled.log)
        try store.save(cancelled.log) // overwrite, not duplicate
        #expect(store.loadAll().count == 2)
        #expect(store.loadAll(mapID: arrived.log.mapID).count == 1)
        let steps = store.loadAll(mapID: cancelled.log.mapID).first?.startSteps
        #expect(steps?.map(\.name) == ["path", "arrows"] && steps?.allSatisfy { $0.milliseconds >= 0 } == true)
        let bundle = try store.exportBundle(to: root.appendingPathComponent("export/all.json"))
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601
        #expect(try decoder.decode([NavigationRunLog].self, from: Data(contentsOf: bundle)).count == 2)
        store.deleteAll()
        #expect(store.loadAll().isEmpty)
    }
}

@Suite("POI management model")
struct POIManagementTests {
    @Test("Old manifests decode; entrance overrides the navigation target")
    func decodesLegacyPOI() throws {
        let legacy = """
        {"id":"\(UUID().uuidString)","name":"活动室","category":"activityRoom","floorID":1,
         "positionInMap":[1,0,2],"note":"","createdAt":0}
        """
        var poi = try JSONDecoder().decode(NamedPOI.self, from: Data(legacy.utf8))
        #expect(poi.entrancePositionInMap == nil && !poi.isFavorite)
        #expect(poi.navigationTarget == SIMD3(1, 0, 2))
        poi.entrancePositionInMap = SIMD3(3, 0, 2)
        let roundTrip = try JSONDecoder().decode(NamedPOI.self, from: JSONEncoder().encode(poi))
        #expect(roundTrip.navigationTarget == SIMD3(3, 0, 2))
    }

    @Test("Destination list order and duplicate names")
    func ordering() {
        let pois = [
            NamedPOI(name: "房间 10", category: .room, positionInMap: .zero),
            NamedPOI(name: "房间 2", category: .room, positionInMap: .zero),
            NamedPOI(name: "活动室", category: .activityRoom, positionInMap: .zero),
            NamedPOI(name: "卫生间", category: .restroom, positionInMap: .zero, isFavorite: true),
            NamedPOI(name: "房间 2", category: .room, positionInMap: .zero)
        ]
        #expect(pois.sortedForDestinationList.map(\.name) == ["卫生间", "房间 2", "房间 2", "房间 10", "活动室"])
        #expect(pois.duplicateNames == ["房间 2"])
    }
}

@Suite("Multi-anchor alignment fit")
struct MultiAnchorAlignmentTests {
    private static func transform(yawDegrees: Float, translation: SIMD3<Float>) -> simd_float4x4 {
        var m = simd_float4x4(simd_quatf(angle: yawDegrees * .pi / 180, axis: SIMD3(0, 1, 0)))
        m.columns.3 = SIMD4(translation, 1)
        return m
    }

    private static func pose(_ p: SIMD3<Float>, yawDegrees: Float = 0) -> simd_float4x4 {
        transform(yawDegrees: yawDegrees, translation: p)
    }

    @Test("Recovers yaw + translation from anchor positions even when each anchor's orientation is off")
    func recoversTransform() throws {
        let truth = Self.transform(yawDegrees: 37, translation: SIMD3(-0.8, 0.5, -2.4))
        let mapPositions: [SIMD3<Float>] = [SIMD3(0, 0, 0), SIMD3(5, 0, 0.3), SIMD3(9.5, 0, 4), SIMD3(2, 0, 6)]
        var nodes: [AnchorNode] = []
        var live: [UUID: simd_float4x4] = [:]
        for (i, p) in mapPositions.enumerated() {
            let id = UUID()
            nodes.append(AnchorNode(worldAnchorID: id, matrix: Self.pose(p)))
            let w = truth * SIMD4(p, 1)
            // Each anchor re-localized with a 2.5° orientation error (alternating sign) and 2 cm position noise.
            live[id] = Self.pose(SIMD3(w.x + 0.02 * Float(i % 2), w.y, w.z), yawDegrees: 37 + (i % 2 == 0 ? 2.5 : -2.5))
        }
        let relocalizer = AnchorChainRelocalizer()
        let head = truth * SIMD4(SIMD3<Float>(4, 1.6, 2), 1)
        let fit = try #require(relocalizer.fitWorldFromMap(
            headPositionInWorld: SIMD3(head.x, head.y, head.z), liveTrackedAnchors: live, savedNodes: nodes
        ))
        // A point 10 m from the anchors lands within a few cm; the single-anchor solve is off by > 30 cm.
        let far = SIMD4<Float>(14, 0, 9, 1)
        let expected = truth * far
        #expect(simd_distance(fit * far, expected) < 0.06)
        let single = relocalizer.solveWorldFromMap(liveAnchorPose: live[nodes[0].worldAnchorID]!, savedMapFromAnchor: nodes[0].matrix)
        #expect(simd_distance(single * far, expected) > 0.3)
    }

    @Test("Drops a wrongly re-localized anchor; needs spread")
    func outlierAndSpread() throws {
        let truth = Self.transform(yawDegrees: -20, translation: SIMD3(3, 0, 1))
        let mapPositions: [SIMD3<Float>] = [SIMD3(0, 0, 0), SIMD3(6, 0, 0), SIMD3(6, 0, 6), SIMD3(0, 0, 6)]
        var nodes: [AnchorNode] = []
        var live: [UUID: simd_float4x4] = [:]
        for (i, p) in mapPositions.enumerated() {
            let id = UUID()
            nodes.append(AnchorNode(worldAnchorID: id, matrix: Self.pose(p)))
            var w = truth * SIMD4(p, 1)
            if i == 3 { w.x += 2.0 } // re-localized 2 m off
            live[id] = Self.pose(SIMD3(w.x, w.y, w.z))
        }
        let relocalizer = AnchorChainRelocalizer()
        let fit = try #require(relocalizer.fitWorldFromMap(headPositionInWorld: SIMD3(3, 1.6, 3), liveTrackedAnchors: live, savedNodes: nodes))
        let probe = SIMD4<Float>(3, 0, 3, 1)
        #expect(simd_distance(fit * probe, truth * probe) < 0.05)

        // Two anchors 1 m apart do not pin the rotation: no fit.
        let close = [nodes[0], AnchorNode(worldAnchorID: UUID(), matrix: Self.pose(SIMD3(1, 0, 0)))]
        var closeLive: [UUID: simd_float4x4] = [close[0].worldAnchorID: live[nodes[0].worldAnchorID]!]
        let w1 = truth * SIMD4<Float>(1, 0, 0, 1)
        closeLive[close[1].worldAnchorID] = Self.pose(SIMD3(w1.x, w1.y, w1.z))
        #expect(relocalizer.fitWorldFromMap(headPositionInWorld: .zero, liveTrackedAnchors: closeLive, savedNodes: close) == nil)
    }

    @Test("Rejects an anchor frame that puts the floor 0.6 m low (device log 12-06), accepts the corrected one")
    func verticalPlausibility() {
        let mapFloorY: Float = -1.589
        // Before ARKit converged: worldFromMap t.y = 0.95, head at 1.55 → mapped floor at -0.64, head 2.19 above it.
        let bad = Self.transform(yawDegrees: -111.2, translation: SIMD3(0.27, 0.95, -2.56))
        let badCheck = AnchorChainRelocalizer.verticalPlausibility(
            worldFromMap: bad, headInWorld: SIMD3(-0.21, 1.55, 0.43), mapFloorY: mapFloorY
        )
        #expect(!badCheck.isPlausible)
        #expect(abs(badCheck.floorHeightInWorld + 0.64) < 0.02)

        // After it corrected itself: floor at -0.03.
        let good = Self.transform(yawDegrees: -79.3, translation: SIMD3(-1.10, 1.56, -2.41))
        #expect(AnchorChainRelocalizer.verticalPlausibility(
            worldFromMap: good, headInWorld: SIMD3(-3.15, 1.56, 12.56), mapFloorY: mapFloorY
        ).isPlausible)
        // Crouching (head 1.19 m) with the same alignment is still fine.
        #expect(AnchorChainRelocalizer.verticalPlausibility(
            worldFromMap: good, headInWorld: SIMD3(0.05, 1.19, 0.15), mapFloorY: mapFloorY
        ).isPlausible)
    }

    @Test("Two-floor map: accepts starting on either floor and walking upstairs, still rejects the 0.6 m-low frame")
    func verticalPlausibilityMultiFloor() {
        let floors: [Float] = [-1.6, 1.6]   // storeys 3.2 m apart in map space
        // Session started on the 1st floor: map floor 1 lands on world y = 0.
        let fromFirst = Self.transform(yawDegrees: 30, translation: SIMD3(2, 1.6, -1))
        let onFirst = AnchorChainRelocalizer.verticalPlausibility(worldFromMap: fromFirst, headInWorld: SIMD3(0, 1.55, 0), mapFloorYs: floors)
        #expect(onFirst.isPlausible)
        #expect(onFirst.headFloorIndex == 0)
        // Same session, user walked up to the 2nd floor (head 3.2 m higher in world).
        let walkedUp = AnchorChainRelocalizer.verticalPlausibility(worldFromMap: fromFirst, headInWorld: SIMD3(4, 4.75, 3), mapFloorYs: floors)
        #expect(walkedUp.isPlausible)
        #expect(walkedUp.headFloorIndex == 1)
        #expect(abs(walkedUp.headAboveFloor - 1.55) < 1e-3)
        #expect(abs(walkedUp.floorHeightInWorld) < 1e-3)

        // Session started on the 2nd floor: map floor 2 lands on world y = 0.
        let fromSecond = Self.transform(yawDegrees: -60, translation: SIMD3(0, -1.6, 0))
        let onSecond = AnchorChainRelocalizer.verticalPlausibility(worldFromMap: fromSecond, headInWorld: SIMD3(1, 1.6, 1), mapFloorYs: floors)
        #expect(onSecond.isPlausible)
        #expect(onSecond.headFloorIndex == 1)
        // The old single-floor check (first floor only) rejected this frame.
        #expect(!AnchorChainRelocalizer.verticalPlausibility(worldFromMap: fromSecond, headInWorld: SIMD3(1, 1.6, 1), mapFloorY: floors[0]).isPlausible)

        // Rigidly wrong frame, floor 0.6 m low: no mapped floor lands on the world floor.
        let low = Self.transform(yawDegrees: 30, translation: SIMD3(2, 1.0, -1))
        let lowCheck = AnchorChainRelocalizer.verticalPlausibility(worldFromMap: low, headInWorld: SIMD3(0, 1.55, 0), mapFloorYs: floors)
        #expect(!lowCheck.isPlausible)
        #expect(abs(lowCheck.floorHeightInWorld + 0.6) < 1e-3)
    }
}

@Suite("Scan floor estimator")
struct ScanFloorEstimatorTests {
    private static func plane(_ y: Float, _ w: Float, _ d: Float, stairs: Bool = false) -> CapturedFloorPlane {
        CapturedFloorPlane(id: UUID(), worldCorners: [], elevationY: y, width: w, depth: d, isStairs: stairs)
    }

    @Test("Single floor: same area-weighted average as before, stairs planes ignored")
    func singleFloorUnchanged() {
        let planes = [Self.plane(-1.55, 10, 10), Self.plane(-1.72, 5, 4), Self.plane(-1.2, 1, 1, stairs: true)]
        let e = ScanFloorEstimator.floorY(headY: 0, planes: planes)
        #expect(e.fromPlanes)
        #expect(abs(e.floorY - (-1.55 * 100 - 1.72 * 20) / 120) < 1e-4)
    }

    @Test("Two floors: each storey uses only its own planes; stairs fall back to eye height")
    func twoFloors() {
        // The old all-planes average is (0·100 + 3.2·20) / 120 ≈ 0.53, which looks like a plausible 1.07 m
        // eye height on the 1st floor (head at 1.6), so 1st-floor points were put 0.53 m too high.
        let planes = [Self.plane(0, 10, 10), Self.plane(3.2, 4, 5)]
        let first = ScanFloorEstimator.floorY(headY: 1.6, planes: planes)
        #expect(first.fromPlanes && abs(first.floorY) < 1e-4)
        let second = ScanFloorEstimator.floorY(headY: 4.75, planes: planes)
        #expect(second.fromPlanes && abs(second.floorY - 3.2) < 1e-4)
        // Halfway up the stairs: no floor plane at eye height.
        let stairs = ScanFloorEstimator.floorY(headY: 1.6 + 1.5, planes: planes)
        #expect(!stairs.fromPlanes)
        #expect(abs(stairs.floorY - (3.1 - 1.55)) < 1e-4)
    }
}

@Suite("Scan floor estimator with real plane shapes (R2)")
struct ScanFloorEstimatorShapeTests {
    /// Axis-aligned rectangle [x0, x1] × [z0, z1] at height y, with its real shape stored.
    private static func rect(_ y: Float, _ x0: Float, _ x1: Float, _ z0: Float, _ z1: Float, stairs: Bool = false) -> CapturedFloorPlane {
        let xz: [SIMD2<Float>] = [SIMD2(x0, z0), SIMD2(x1, z0), SIMD2(x1, z1), SIMD2(x0, z1)]
        let shape = CapturedFloorPlane.shape(xz: xz, indices: [0, 1, 2, 0, 2, 3])!
        return CapturedFloorPlane(
            id: UUID(), worldCorners: xz.map { SIMD3($0.x, y, $0.y) }, elevationY: y,
            width: x1 - x0, depth: z1 - z0, isStairs: stairs,
            meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea
        )
    }

    @Test("Containment follows the real shape, not the bounding rectangle")
    func lShapeNotch() throws {
        // L-shaped floor: wings along x and z, the 8 × 8 m notch between them is not floor.
        let xz: [SIMD2<Float>] = [SIMD2(0, 0), SIMD2(10, 0), SIMD2(10, 2), SIMD2(2, 2), SIMD2(2, 10), SIMD2(0, 10)]
        let shape = try #require(CapturedFloorPlane.shape(xz: xz, indices: [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5]))
        let floor = CapturedFloorPlane(
            id: UUID(), worldCorners: [SIMD3(0, 0, 0), SIMD3(10, 0, 0), SIMD3(10, 0, 10), SIMD3(0, 0, 10)],
            elevationY: 0, width: 10, depth: 10, meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea
        )
        #expect(floor.containsXZ(SIMD2(5, 1)) == true && floor.containsXZ(SIMD2(1, 8)) == true)
        #expect(floor.containsXZ(SIMD2(6, 6)) == false)   // in the notch
        #expect(floor.containsXZ(SIMD2(12, 1)) == false)
        #expect(Self.rect(0, 0, 1, 0, 1).containsXZ(SIMD2(0.5, 0.5)) == true)
        #expect(CapturedFloorPlane(id: UUID(), worldCorners: [], elevationY: 0, width: 1, depth: 1).containsXZ(.zero) == nil)
        // On the floor: that plane. Over the notch (no plane under the head): eye height below the head.
        let on = ScanFloorEstimator.floorY(headY: 1.6, xz: SIMD2(5, 1), planes: [floor])
        #expect(on.underfoot && on.floorY == 0)
        let off = ScanFloorEstimator.floorY(headY: 1.6, xz: SIMD2(6, 6), planes: [floor])
        #expect(!off.fromPlanes && abs(off.floorY - (1.6 - 1.55)) < 1e-5)
    }

    @Test("Stairs: a landing next to the flight is not taken; the tread under the head is")
    func stairsLanding() {
        let floor = Self.rect(0, -10, 0, 0, 4)
        let landing = Self.rect(1.4, 4, 6, 0, 2)                // ahead of the flight, 1.4 m up
        let tread = Self.rect(0.6, 2, 2.3, 0, 1.8, stairs: true) // a tread of the flight under the head
        let planes = [floor, landing, tread]
        // On the tread, head at 0.6 + 1.5: the landing (0.7 m below the head) is in the height window but beside.
        let onTread = ScanFloorEstimator.floorY(headY: 2.1, xz: SIMD2(2.15, 1), planes: planes)
        #expect(onTread.underfoot && onTread.floorY == 0.6)
        // The old height-only rule takes the landing... (head 2.9: landing 1.5 below, floor 2.9 below)
        #expect(ScanFloorEstimator.floorY(headY: 2.9, planes: planes).floorY == 1.4)
        // ...the shape test does not: between treads, eye height below the head.
        let between = ScanFloorEstimator.floorY(headY: 2.9, xz: SIMD2(3, 1), planes: planes)
        #expect(!between.fromPlanes && abs(between.floorY - (2.9 - 1.55)) < 1e-5)
        // On the landing: the landing.
        #expect(ScanFloorEstimator.floorY(headY: 2.95, xz: SIMD2(5, 1), planes: planes).floorY == 1.4)
    }

    @Test("Two planes under the head: the one nearest the expected foot height")
    func nearestToFoot() {
        let planes = [Self.rect(0, 0, 4, 0, 4), Self.rect(0.7, 0, 4, 0, 4, stairs: true)]
        #expect(ScanFloorEstimator.floorY(headY: 2.2, xz: SIMD2(1, 1), planes: planes).floorY == 0.7)
        #expect(ScanFloorEstimator.floorY(headY: 1.6, xz: SIMD2(1, 1), planes: planes).floorY == 0)
    }
}

@Suite("Mesh cleaning with plane shapes (P1–P3 switch)")
struct MeshCleanerPlaneShapeTests {
    @Test("Planes only: merged as their real shape with the switch on, as the rectangle without it")
    func lShapeMerged() throws {
        // L-shaped floor (36 m²) in a 10 × 10 m bounding rectangle, no LiDAR floor mesh at all.
        let xz: [SIMD2<Float>] = [SIMD2(0, 0), SIMD2(10, 0), SIMD2(10, 2), SIMD2(2, 2), SIMD2(2, 10), SIMD2(0, 10)]
        let shape = try #require(CapturedFloorPlane.shape(xz: xz, indices: [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5]))
        let plane = CapturedFloorPlane(
            id: UUID(), worldCorners: [SIMD3(0, 0, 0), SIMD3(10, 0, 0), SIMD3(10, 0, 10), SIMD3(0, 0, 10)],
            elevationY: 0, width: 10, depth: 10, meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea
        )
        let trajectory = [WalkedTrajectoryPoint(positionInMap: SIMD3(1, 0, 1)), WalkedTrajectoryPoint(positionInMap: SIMD3(1, 0, 8))]
        func floorArea(_ cleaned: CleanedBuildingGeometry) -> Float {
            guard let m = cleaned.layeredMeshes[.floor] else { return 0 }
            var area: Float = 0
            var t = 0
            while t + 2 < m.triangleIndices.count {
                let a = m.vertices[Int(m.triangleIndices[t])], b = m.vertices[Int(m.triangleIndices[t + 1])], c = m.vertices[Int(m.triangleIndices[t + 2])]
                area += simd_length(simd_cross(b - a, c - a)) / 2
                t += 3
            }
            return area
        }
        var on = MeshCleaner.Configuration()
        on.usePlaneShapes = true
        let withShape = MeshCleaner(configuration: on).clean(chunks: [], planes: [plane], walkedTrajectory: trajectory)
        let rectangle = MeshCleaner().clean(chunks: [], planes: [plane], walkedTrajectory: trajectory)
        #expect(abs(withShape.totalFloorArea - 36) < 0.5 && abs(rectangle.totalFloorArea - 100) < 0.5)
        #expect(floorArea(withShape) < 40 && floorArea(rectangle) > 90)
    }
}

@Suite("Floor plane real shape")
struct FloorPlaneShapeTests {
    /// L-shaped floor 10 m × 10 m with a 8 × 8 m notch (real area 36 m², bounding rectangle 100 m²).
    private static func lShape() -> (xz: [SIMD2<Float>], indices: [UInt32]) {
        let xz: [SIMD2<Float>] = [
            SIMD2(0, 0), SIMD2(10, 0), SIMD2(10, 2), SIMD2(2, 2), SIMD2(2, 10), SIMD2(0, 10)
        ]
        // Fan-free triangulation of the L: (0,1,2), (0,2,3), (0,3,4), (0,4,5).
        return (xz, [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5])
    }

    @Test("Shape keeps the real area, rounds to mm and drops triangles with bad indices")
    func buildsShape() throws {
        var (xz, indices) = Self.lShape()
        xz[1] = SIMD2(10.00049, 0.0004)
        indices += [0, 1, 99]
        let shape = try #require(CapturedFloorPlane.shape(xz: xz, indices: indices))
        #expect(abs(shape.meshArea - 36) < 0.01)
        #expect(shape.meshIndices.count == 12)
        #expect(shape.meshXZ[2] == 10.0 && shape.meshXZ[3] == 0.0)
        #expect(CapturedFloorPlane.shape(xz: xz, indices: [0, 1]) == nil)
    }

    @Test("Round-trips through JSON; old planes.json without shape fields still decodes")
    func codableCompatibility() throws {
        let (xz, indices) = Self.lShape()
        let shape = try #require(CapturedFloorPlane.shape(xz: xz, indices: indices))
        let plane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [SIMD3(0, -1.6, 0), SIMD3(0, -1.6, 10), SIMD3(10, -1.6, 10), SIMD3(10, -1.6, 0)],
            elevationY: -1.6, width: 10, depth: 10,
            meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea
        )
        let decoded = try JSONDecoder().decode([CapturedFloorPlane].self, from: JSONEncoder().encode([plane]))
        #expect(decoded == [plane])
        #expect(decoded[0].hasMesh)

        // Pre-schema-4 record (as in Data/2026-12-07_rescan3/planes.json).
        let old = #"[{"id":"\#(UUID().uuidString)","worldCorners":[[0,-1.6,0],[0,-1.6,1],[1,-1.6,1],[1,-1.6,0]],"elevationY":-1.6,"width":1,"depth":1,"isStairs":false}]"#
        let oldPlanes = try JSONDecoder().decode([CapturedFloorPlane].self, from: Data(old.utf8))
        #expect(oldPlanes.count == 1)
        #expect(!oldPlanes[0].hasMesh && oldPlanes[0].meshArea == nil)
        #expect(abs(oldPlanes[0].area - 1) < 1e-6)
    }

    @Test("World → map transform moves corners and shape together and keeps the area")
    func transformsToMap() throws {
        let (xz, indices) = Self.lShape()
        let shape = try #require(CapturedFloorPlane.shape(xz: xz, indices: indices))
        let plane = CapturedFloorPlane(
            id: UUID(),
            worldCorners: [SIMD3(0, 0.1, 0), SIMD3(0, 0.1, 10), SIMD3(10, 0.1, 10), SIMD3(10, 0.1, 0)],
            elevationY: 0.1, width: 10, depth: 10,
            meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea
        )
        // Yaw 90° and a shift, like a horizontal map origin.
        var m = simd_matrix4x4(simd_quatf(angle: .pi / 2, axis: SIMD3(0, 1, 0)))
        m.columns.3 = SIMD4(1, -1.7, 2, 1)
        let mapped = plane.transformed(by: m)
        #expect(abs(mapped.elevationY - (-1.6)) < 1e-5)
        let meshXZ = try #require(mapped.meshXZ)
        // Vertex 1 (10, 0) → rotate +90° about Y: (x, z) → (z, -x) → (0, -10), then shift → (1, -8).
        #expect(abs(meshXZ[2] - 1) < 1e-3 && abs(meshXZ[3] - (-8)) < 1e-3)
        // Corner 0 and mesh vertex 0 stay the same point.
        #expect(abs(mapped.worldCorners[0].x - meshXZ[0]) < 1e-3 && abs(mapped.worldCorners[0].z - meshXZ[1]) < 1e-3)
        let mappedIndices = try #require(mapped.meshIndices)
        let mappedXZ = stride(from: 0, to: meshXZ.count, by: 2).map { SIMD2(meshXZ[$0], meshXZ[$0 + 1]) }
        let remapped = try #require(CapturedFloorPlane.shape(xz: mappedXZ, indices: mappedIndices))
        #expect(abs(remapped.meshArea - 36) < 0.01)
    }
}

@Suite("Vertical plausibility on stairs (device log 2026-12-10)")
struct StairsVerticalPlausibilityTests {
    /// Walking line of the stairs of map C8549D53 (route points 12…21 of the 12-10 navigation).
    static let stairs = FloorConnection(
        lowerFloorID: 1, upperFloorID: 2,
        bottom: SIMD3(-2.373, -1.565, -6.169), top: SIMD3(3.290, 2.575, -5.338),
        path: [SIMD3(-2.373, -1.565, -6.169), SIMD3(-2.375, -0.754, -7.464), SIMD3(-2.040, -0.418, -8.590),
               SIMD3(-1.685, -0.386, -9.047), SIMD3(-0.776, -0.315, -9.130), SIMD3(2.246, 1.184, -8.466),
               SIMD3(3.268, 1.404, -8.042), SIMD3(3.499, 1.579, -6.918), SIMD3(3.389, 2.110, -5.766),
               SIMD3(3.290, 2.575, -5.338)],
        landings: [], turnsAtLandings: [], traversalCount: 4
    )
    static let floors: [Float] = [-1.5645624, 2.5745032]
    /// Alignment in use at 62 s (all snapshots agree to < 1 cm).
    static let worldFromMap = simd_float4x4(
        SIMD4(-0.060452, 0, 0.998171, 0), SIMD4(0, 1, 0, 0), SIMD4(-0.998171, 0, -0.060452, 0),
        SIMD4(-10.800151, 1.575735, -13.402412, 1)
    )
    /// Head positions (world) at 58, 62, 65, 68, 71, 74, 77, 80, 83, 85, 93 s: stairs foot, flights, lower landing.
    static let heads: [SIMD3<Float>] = [
        SIMD3(-4.5805, 1.6275, -15.4186), SIMD3(-2.7143, 2.4832, -15.1830), SIMD3(-2.2272, 2.6166, -14.9568),
        SIMD3(-2.1152, 2.6930, -15.1185), SIMD3(-2.4431, 2.6721, -15.2561), SIMD3(-1.7617, 2.7893, -13.8588),
        SIMD3(-2.1019, 3.5560, -11.8325), SIMD3(-2.0894, 3.7701, -11.7969), SIMD3(-1.9996, 2.6118, -14.3925),
        SIMD3(-3.8162, 2.0496, -15.3714), SIMD3(-2.5258, 2.5969, -14.9693),
    ]

    @Test("Every snapshot on the stairs passes once the stairs are known; without them they fail on head height only")
    func replay() {
        var failedWithoutStairs = 0
        for head in Self.heads {
            let check = AnchorChainRelocalizer.verticalPlausibility(
                worldFromMap: Self.worldFromMap, headInWorld: head, mapFloorYs: Self.floors, connections: [Self.stairs])
            #expect(check.isPlausible, "head \(head)")
            #expect(abs(check.floorHeightInWorld) < 0.05)
            let old = AnchorChainRelocalizer.verticalPlausibility(worldFromMap: Self.worldFromMap, headInWorld: head, mapFloorYs: Self.floors)
            if !old.isPlausible {
                failedWithoutStairs += 1
                #expect(old.isFloorAligned && !old.isHeadPlausible && old.failedCheck == "head")
            }
        }
        #expect(failedWithoutStairs == 9)   // what the device did: dropped / rejected from 62 s on, and at 93 s
    }

    @Test("An alignment 0.6 m too low is still rejected on the stairs")
    func wrongAlignmentStillRejected() {
        var low = Self.worldFromMap
        low.columns.3.y -= 0.6
        for head in Self.heads {
            let check = AnchorChainRelocalizer.verticalPlausibility(
                worldFromMap: low, headInWorld: head, mapFloorYs: Self.floors, connections: [Self.stairs])
            #expect(!check.isPlausible && !check.isFloorAligned && check.failedCheck == "floor")
        }
    }
}

@Suite("Stair guide planner")
struct StairGuidePlannerTests {
    /// Two straight flights up -Z (risers 0.16 m, goings 0.28 m, 1.2 m wide) with a 1.5 m landing at 1.6 m;
    /// tread 5 of the first flight was not detected.
    static func scene() -> (route: ProcessedRoute, planes: [CapturedFloorPlane]) {
        func rect(_ z0: Float, _ z1: Float, _ y: Float, stairs: Bool) -> CapturedFloorPlane {
            CapturedFloorPlane(id: UUID(), worldCorners: [SIMD3(-0.6, y, z0), SIMD3(0.6, y, z0), SIMD3(0.6, y, z1), SIMD3(-0.6, y, z1)],
                               elevationY: y, width: 1.2, depth: abs(z1 - z0), isStairs: stairs)
        }
        var planes: [CapturedFloorPlane] = []
        for k in 1...9 where k != 5 {
            planes.append(rect(-Float(k) * 0.28, -Float(k + 1) * 0.28, Float(k) * 0.16, stairs: true))
        }
        planes.append(rect(-2.8, -4.3, 1.6, stairs: false))
        for k in 1...9 {
            planes.append(rect(-4.3 - Float(k) * 0.28, -4.3 - Float(k + 1) * 0.28, 1.6 + Float(k) * 0.16, stairs: true))
        }
        let points: [SIMD3<Float>] = [SIMD3(0, 0, 1.5), SIMD3(0, 0, 0), SIMD3(0, 1.6, -2.8), SIMD3(0, 1.6, -4.3),
                                      SIMD3(0, 3.2, -7.1), SIMD3(0, 3.2, -8.5)]
        return (PathPostProcessor().process(rawPoints: points), planes)
    }

    @Test("One chevron flat on every tread (a missed tread filled in), evenly on the landing; beacons left out")
    func treadsAndLanding() throws {
        let (route, planes) = Self.scene()
        let plan = StairGuidePlanner().plan(route: route, planes: planes)
        #expect(plan.stretches.count == 1)
        #expect(!plan.covers(0.5))
        #expect(plan.covers(4.0) && plan.covers(9.0))
        let treads = plan.chevrons.filter(\.onTread)
        #expect(treads.count == 18, "\(plan.chevrons.map(\.position.y))")
        let heights = (1...9).map { Float($0) * 0.16 } + (1...9).map { 1.6 + Float($0) * 0.16 }
        for c in treads {
            #expect(heights.contains { abs($0 - c.position.y) < 0.02 }, "\(c.position.y)")
            #expect(abs(c.direction.z + 1) < 0.01 && abs(c.direction.y) < 1e-4)
        }
        #expect(treads.contains { abs($0.position.y - 0.80) < 0.02 })   // tread 5, not detected
        #expect(plan.chevrons.filter { !$0.onTread && abs($0.position.y - 1.6) < 1e-3 }.count == 2)
        // The landing is known with its height (beacons of landing turns stand on it); treads are not landings.
        let landingMiddle = try #require(plan.chevrons.first { $0.kind == .landing }).distanceFromStart
        #expect(plan.landing(at: landingMiddle).map { abs($0.y - 1.6) < 1e-3 } == true)
        let treadAt = try #require(plan.chevrons.first { $0.kind == .tread && abs($0.position.y - 0.48) < 0.02 }).distanceFromStart
        #expect(plan.landing(at: treadAt) == nil)
        // Waypoint beacons of the route are dropped on the stairs.
        let maneuvers = RouteManeuverBuilder().maneuvers(for: route)
        let kept = RouteWaypointPlanner().markers(for: route, maneuvers: maneuvers).filter { !plan.covers($0.distanceFromStart) }
        #expect(kept.allSatisfy { !plan.covers($0.distanceFromStart) })
    }

    @Test("Without planes (old map) chevrons follow the route height")
    func noPlanes() {
        let (route, _) = Self.scene()
        let plan = StairGuidePlanner().plan(route: route, planes: [])
        #expect(!plan.chevrons.isEmpty)
        #expect(plan.chevrons.allSatisfy { !$0.onTread })
        for c in plan.chevrons {
            #expect(abs((route.point(atDistance: c.distanceFromStart)?.y ?? 0) - c.position.y) < 1e-3)
        }
    }

    @Test("Real-shape plane test: inside the L, not in its notch")
    func containsRealShape() {
        let xz: [SIMD2<Float>] = [SIMD2(0, 0), SIMD2(10, 0), SIMD2(10, 2), SIMD2(2, 2), SIMD2(2, 10), SIMD2(0, 10)]
        let shape = CapturedFloorPlane.shape(xz: xz, indices: [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5])!
        let plane = CapturedFloorPlane(id: UUID(), worldCorners: [SIMD3(0, 0, 0), SIMD3(10, 0, 0), SIMD3(10, 0, 10), SIMD3(0, 0, 10)],
                                       elevationY: 0, width: 10, depth: 10, meshXZ: shape.meshXZ, meshIndices: shape.meshIndices, meshArea: shape.meshArea)
        #expect(plane.containsXZ(SIMD2(1, 9)) && plane.containsXZ(SIMD2(9, 1)))
        #expect(!plane.containsXZ(SIMD2(6, 6)))
    }
}

@Suite("Stair profile (S1 irregular steps)")
struct StairProfileTests {
    /// Floor at 0, flight 1 (9 treads, tread 5 not detected) to a landing, flight 2 (9 treads) to the upper floor.
    /// Risers 0.16 m except as given: `firstRiser` from the floor to tread 1; `bump` raises one tread of flight 2.
    static func scene(firstRiser: Float = 0.16, bump: (tread: Int, by: Float)? = nil) -> (route: ProcessedRoute, planes: [CapturedFloorPlane]) {
        func rect(_ z0: Float, _ z1: Float, _ y: Float, stairs: Bool) -> CapturedFloorPlane {
            CapturedFloorPlane(id: UUID(), worldCorners: [SIMD3(-0.6, y, z0), SIMD3(0.6, y, z0), SIMD3(0.6, y, z1), SIMD3(-0.6, y, z1)],
                               elevationY: y, width: 1.2, depth: abs(z1 - z0), isStairs: stairs)
        }
        let base = firstRiser - 0.16
        let landing = base + 1.6, top = landing + 1.6
        var planes = [rect(1.5, -0.28, 0, stairs: false)]
        for k in 1...9 where k != 5 {
            planes.append(rect(-Float(k) * 0.28, -Float(k + 1) * 0.28, base + Float(k) * 0.16, stairs: true))
        }
        planes.append(rect(-2.8, -4.3, landing, stairs: false))
        for k in 1...9 {
            let y = landing + Float(k) * 0.16 + (bump?.tread == k ? bump!.by : 0)
            planes.append(rect(-4.3 - Float(k) * 0.28, -4.3 - Float(k + 1) * 0.28, y, stairs: true))
        }
        planes.append(rect(-7.1, -8.5, top, stairs: false))
        let points: [SIMD3<Float>] = [SIMD3(0, 0, 1.5), SIMD3(0, 0, 0), SIMD3(0, landing, -2.8), SIMD3(0, landing, -4.3),
                                      SIMD3(0, top, -7.1), SIMD3(0, top, -8.5)]
        return (PathPostProcessor().process(rawPoints: points), planes)
    }

    @Test("P4: tread chevrons turn square to the steps when the route crosses the flight at an angle")
    func chevronsSquareToTreads() throws {
        // One flight of 9 treads along -z (1.6 m wide), the route drifting 0.8 m sideways over it (~16°).
        func rect(_ z0: Float, _ z1: Float, _ y: Float, stairs: Bool, shape: Bool) -> CapturedFloorPlane {
            let xz: [SIMD2<Float>] = [SIMD2(-0.8, z0), SIMD2(0.8, z0), SIMD2(0.8, z1), SIMD2(-0.8, z1)]
            let s = CapturedFloorPlane.shape(xz: xz, indices: [0, 1, 2, 0, 2, 3])
            return CapturedFloorPlane(id: UUID(), worldCorners: xz.map { SIMD3($0.x, y, $0.y) }, elevationY: y, width: 1.6,
                                      depth: abs(z1 - z0), isStairs: stairs,
                                      meshXZ: shape ? s?.meshXZ : nil, meshIndices: shape ? s?.meshIndices : nil, meshArea: shape ? s?.meshArea : nil)
        }
        func planes(shape: Bool) -> [CapturedFloorPlane] {
            var p = [rect(1.5, -0.28, 0, stairs: false, shape: shape)]
            for k in 1...9 { p.append(rect(-Float(k) * 0.28, -Float(k + 1) * 0.28, Float(k) * 0.16, stairs: true, shape: shape)) }
            p.append(rect(-2.8, -4.3, 1.6, stairs: false, shape: shape))
            return p
        }
        let route = PathPostProcessor().process(rawPoints: [SIMD3(-0.4, 0, 1.5), SIMD3(-0.4, 0, 0), SIMD3(0.4, 1.6, -2.8), SIMD3(0.4, 1.6, -4.3)])
        let aligned = StairGuidePlanner().plan(route: route, planes: planes(shape: true)).chevrons
        let treads = aligned.filter { $0.kind == .tread }
        #expect(treads.count == 9)
        for c in treads { #expect(abs(c.direction.x) < 0.02 && c.direction.z < -0.99, "\(c.direction)") }
        // Turned off (alignment limit 0°): they follow the route, ~16° across the flight.
        var planner = StairGuidePlanner()
        planner.maxTreadAlignment = 0
        let along = planner.plan(route: route, planes: planes(shape: true)).chevrons.filter { $0.kind == .tread }
        #expect(along.count == 9 && along.contains { abs($0.direction.x) > 0.2 })
    }

    @Test("Uniform stairs: steps counted per flight, nothing irregular, no caution")
    func uniform() throws {
        let (route, planes) = Self.scene()
        let plan = StairGuidePlanner().plan(route: route, planes: planes)
        let profile = try #require(plan.profiles.first)
        #expect(profile.ascending && profile.flightCount == 2)
        // Flight: floor → 9 treads → landing = 10 steps; the steps next to the missed tread are not measured.
        #expect(profile.risers.filter { $0.flight == 0 }.count == 10 && profile.risers.filter { $0.flight == 1 }.count == 10)
        #expect(profile.risers.filter { !$0.isMeasured }.count == 2)
        #expect(abs((profile.medianRiser ?? 0) - 0.16) < 0.005)
        #expect(abs((profile.width ?? 0) - 1.2) < 0.01)
        #expect(profile.irregularRisers.isEmpty && profile.cautionText == nil)
        #expect(!plan.chevrons.contains { $0.caution })
    }

    @Test("A short first step is flagged: caution text, its tread marked; no reminder right at the foot")
    func shortFirstStep() throws {
        let (route, planes) = Self.scene(firstRiser: 0.10)
        let plan = StairGuidePlanner().plan(route: route, planes: planes)
        let profile = try #require(plan.profiles.first)
        let irregular = profile.irregularRisers
        #expect(irregular.count == 1, "\(profile.risers.map(\.height))")
        #expect(irregular.first.map { $0.flight == 0 && $0.step == 1 && $0.isShort } == true)
        #expect(profile.cautionText == "注意，第一段的第一级台阶比较矮")
        let marked = plan.chevrons.filter(\.caution)
        #expect(marked.count == 1 && abs((marked.first?.position.y ?? 0) - 0.10) < 0.01)
        #expect(StairCautionTracker(plan: plan).reminders.isEmpty)
    }

    @Test("A raised tread mid-flight: one step too high, the next too low; reminded once (merged) just before them")
    func raisedTread() throws {
        let (route, planes) = Self.scene(bump: (tread: 5, by: 0.05))
        let plan = StairGuidePlanner().plan(route: route, planes: planes)
        let profile = try #require(plan.profiles.first)
        let irregular = profile.irregularRisers
        #expect(irregular.map(\.step) == [5, 6] && irregular.map(\.isShort) == [false, true], "\(profile.risers.map(\.height))")
        #expect(profile.cautionText == "注意，第二段的第五级台阶比较高，第二段的第六级台阶比较矮")
        var tracker = StairCautionTracker(plan: plan)
        #expect(tracker.reminders.count == 1)
        let edge = try #require(tracker.reminders.first).edge
        #expect(tracker.update(distanceAlongRoute: edge - 1.5).isEmpty)
        #expect(tracker.update(distanceAlongRoute: edge - 0.5) == ["注意，接下来几级台阶高低不一样，请看清脚下"])
        #expect(tracker.update(distanceAlongRoute: edge - 0.4).isEmpty)
    }

    @Test("S4: straight stairs with one landing; the shape sentence and the next flight's steps")
    func shapeStraight() throws {
        let (route, planes) = Self.scene()
        let plan = StairGuidePlanner().plan(route: route, planes: planes)
        let profile = try #require(plan.profiles.first)
        #expect(profile.flightSteps == [10, 10] && profile.totalSteps == 20)
        #expect(profile.landingRanges.count == 1 && profile.landingTurns == [nil])
        #expect(profile.shapeText == "一共二十级，中间一个平台，平台上直走")
        let landing = try #require(profile.landingRanges.first)
        #expect(profile.landingIndex(atOrAfter: landing.lowerBound - 1.5) == 0)
        #expect(profile.nextFlightText(afterLanding: 0) == "最后一段十级")
        #expect(profile.nextFlightText(afterLanding: 1) == nil)
    }

    @Test("S4: the wording for turns on landings")
    func shapeTurns() throws {
        let (route, planes) = Self.scene()
        var profile = try #require(StairGuidePlanner().plan(route: route, planes: planes).profiles.first)
        profile.landingTurns = [.turnRight]
        #expect(profile.shapeText == "一共二十级，中间一个平台，要右转")
        profile.landingTurns = [.uTurn]
        #expect(profile.shapeText == "一共二十级，中间一个平台，要转身")
        // Three flights (two landings): same turn on both, or different ones.
        let risers = profile.risers + profile.risers.filter { $0.flight == 1 }.map {
            StairProfile.Riser(flight: 2, step: $0.step, stepsInFlight: $0.stepsInFlight, treadDistance: $0.treadDistance + 10,
                               height: $0.height, isMeasured: $0.isMeasured)
        }
        var three = StairProfile(stretch: profile.stretch, ascending: true, treads: profile.treads, risers: risers,
                                 medianRiser: profile.medianRiser, width: profile.width)
        three.landingTurns = [.turnRight, .turnRight]
        #expect(three.shapeText == "一共三十级，两个平台，都要右转")
        three.landingTurns = [.turnRight, .turnLeft]
        #expect(three.shapeText == "一共三十级，两个平台，第一个右转，第二个左转")
        #expect(three.nextFlightText(afterLanding: 0) == "下一段十级" && three.nextFlightText(afterLanding: 1) == "最后一段十级")
    }

    @Test("S2: steps counted from head height (eye height calibrated at the foot), steady under head bob")
    func stepCounterUp() throws {
        let (route, planes) = Self.scene()
        let profile = try #require(StairGuidePlanner().plan(route: route, planes: planes).profiles.first)
        #expect(profile.levels.count == 21 && profile.startsOnSurface)
        var counter = StairStepCounter(profile: profile, eyeHeight: 1.5)
        let foot = (profile.treads.first?.distanceFromStart ?? 0) - 1
        for i in 0..<10 { _ = counter.update(headY: 1.62 + (i % 2 == 0 ? 0.02 : -0.02), distanceAlongRoute: foot) }
        #expect(abs(counter.eyeHeight - 1.62) < 0.03)
        var texts: [Int: String] = [:]
        var speech: [String] = []
        for k in 0...20 {
            for bob: Float in [0.04, -0.04, 0.03, -0.03] {   // head bob around the step's height
                let (status, said) = counter.update(headY: profile.levels[k] + 1.62 + bob, distanceAlongRoute: foot + 1 + Float(k) * 0.3)
                #expect(counter.stepsTaken == k, "step \(k) bob \(bob): \(counter.stepsTaken)")
                if let status { texts[k] = status.text }
                if let said { speech.append(said) }
            }
        }
        #expect(texts[1] == "这一段还有九级" && texts[9] == "最后一级" && texts[10] == nil && texts[11] == "这一段还有九级")
        #expect(texts[18] == "这一段还有两级" && texts[0] == nil && texts[20] == nil)
        #expect(speech == ["还有三级", "最后一级"])   // only on the last flight
    }

    @Test("S2: going down counts the same way")
    func stepCounterDown() throws {
        let (up, planes) = Self.scene()
        let route = PathPostProcessor().process(rawPoints: up.rawPoints.reversed())
        let profile = try #require(StairGuidePlanner().plan(route: route, planes: planes).profiles.first)
        #expect(!profile.ascending && profile.levels.first.map { $0 > 3 } == true)
        var counter = StairStepCounter(profile: profile, eyeHeight: 1.55)
        for k in 0...20 {
            _ = counter.update(headY: profile.levels[k] + 1.55 + 0.02, distanceAlongRoute: 100)
            #expect(counter.stepsTaken == k)
        }
    }

    @Test("Step names in Chinese")
    func names() {
        #expect(StairProfile.chinese(3) == "三" && StairProfile.chinese(12) == "十二" && StairProfile.chinese(20) == "二十" && StairProfile.chinese(25) == "二十五")
    }
}

@Suite("Floor topology")
struct FloorTopologyTests {
    static let floors = [
        FloorCluster(id: 1, label: "1楼", baseElevationY: 0, minY: -0.5, maxY: 1.5, estimatedArea: 100),
        FloorCluster(id: 2, label: "2楼", baseElevationY: 3.0, minY: 2.5, maxY: 4.5, estimatedArea: 60)
    ]
    static let eye: Float = 1.5

    /// Samples every 0.4 m along `waypoints` (foot positions), head = foot + eye; the scan-time floor estimate
    /// (`positionInMap.y`) is deliberately wrong on the stairs (snapped to the landing), as on the device.
    static func walk(_ waypoints: [SIMD3<Float>], startTime: TimeInterval, landingY: Float = 1.5) -> [WalkedTrajectoryPoint] {
        var out: [WalkedTrajectoryPoint] = []
        var t = startTime
        for (a, b) in zip(waypoints, waypoints.dropFirst()) {
            let n = max(1, Int((simd_distance(a, b) / 0.4).rounded()))
            for k in 0..<n {
                let p = simd_mix(a, b, SIMD3(repeating: Float(k) / Float(n)))
                let onFloor = floors.contains { abs($0.baseElevationY - p.y) < 0.05 }
                out.append(WalkedTrajectoryPoint(
                    positionInMap: SIMD3(p.x, onFloor ? p.y : landingY, p.z),
                    headYInMap: p.y + eye,
                    capturedAt: t
                ))
                t += 0.4
            }
        }
        return out
    }

    /// Floor 1 corridor → stairs up -Z to a landing at 1.5 → right turn (+X) → up to floor 2, and back down
    /// 0.6 m to the side; a crouch on floor 1 in between.
    static func twoTraversals() -> [WalkedTrajectoryPoint] {
        let up: [SIMD3<Float>] = [
            SIMD3(0, 0, 4), SIMD3(0, 0, 0),                 // corridor, bottom of the stairs at (0, 0)
            SIMD3(0, 1.5, -3), SIMD3(0, 1.5, -4.2),        // flight 1 (-Z), landing
            SIMD3(1.2, 1.5, -4.2), SIMD3(4.2, 3.0, -4.2),  // landing, flight 2 (+X)
            SIMD3(7, 3.0, -4.2)                             // floor 2
        ]
        let down: [SIMD3<Float>] = [
            SIMD3(7, 3.0, -3.6), SIMD3(4.2, 3.0, -3.6), SIMD3(1.2, 1.5, -3.6),
            SIMD3(0.6, 1.5, -3.6), SIMD3(0.6, 1.5, -3), SIMD3(0.6, 0, 0), SIMD3(0.6, 0, 4)
        ]
        var points = walk(up, startTime: 0)
        points += walk(down, startTime: 100)
        // Crouch on floor 1: head drops 0.7 m for a few samples, then back up.
        let crouch = (0..<4).map { k in
            WalkedTrajectoryPoint(positionInMap: SIMD3(0.6, 0, 5), headYInMap: k == 0 || k == 3 ? eye : eye - 0.7, capturedAt: 200 + Double(k) * 0.4)
        }
        return points + crouch
    }

    @Test("Finds one stair connection walked twice, with its landing and right turn; floors and stairs per sample")
    func extractsStairs() throws {
        let trajectory = Self.twoTraversals()
        let result = FloorTopology.analyze(trajectory: trajectory, floors: Self.floors)
        #expect(abs(result.eyeHeight - Self.eye) < 0.01)
        #expect(result.connections.count == 1)
        let c = try #require(result.connections.first)
        #expect(c.lowerFloorID == 1 && c.upperFloorID == 2 && c.traversalCount == 2)
        #expect(abs(c.bottom.y) < 1e-4 && abs(c.top.y - 3) < 1e-4)
        #expect(simd_distance(SIMD2(c.bottom.x, c.bottom.z), SIMD2(0.3, 0)) < 0.6)
        #expect(simd_distance(SIMD2(c.top.x, c.top.z), SIMD2(4.5, -3.9)) < 0.7)
        #expect(c.landings.count == 1)
        #expect(abs((c.landings.first?.y ?? 0) - 1.5) < 0.1)
        #expect(c.turnsAtLandings.count == 1)
        #expect((c.turnsAtLandings.first ?? 0) > 60 && (c.turnsAtLandings.first ?? 0) < 120, "turn \(c.turnsAtLandings)")
        #expect(abs(c.rise - 3) < 1e-4)

        let onStairs = result.trajectory.filter { $0.isOnStairs == true }
        #expect(!onStairs.isEmpty)
        #expect(onStairs.allSatisfy { $0.headYInMap! - Self.eye > 0.3 && $0.headYInMap! - Self.eye < 2.7 })
        let floor2 = result.trajectory.filter { $0.isOnStairs == false && $0.floorID == 2 }
        #expect(!floor2.isEmpty && floor2.allSatisfy { $0.headYInMap! > 4 })
        // The crouch is on floor 1, not stairs.
        #expect(result.trajectory.suffix(4).allSatisfy { $0.floorID == 1 && $0.isOnStairs == false })
    }

    @Test("A resume gap between floors is not a stair traversal")
    func gapIsNotStairs() {
        let floor1 = Self.walk([SIMD3(0, 0, 0), SIMD3(0, 0, 3)], startTime: 0)
        let floor2 = Self.walk([SIMD3(0, 3, 3), SIMD3(0, 3, 0)], startTime: 600)
        let result = FloorTopology.analyze(trajectory: floor1 + floor2, floors: Self.floors)
        #expect(result.connections.isEmpty)
        #expect(result.trajectory.filter { $0.floorID == 2 }.count == floor2.count)
    }

    @Test("Manifest annotation sets anchor and POI floors; old manifests are analysed on load, single floor gives []")
    func annotatesManifest() throws {
        let anchors = [
            AnchorNode(worldAnchorID: UUID(), matrix: simd_float4x4(translation: SIMD3(0, 1.5, 0))),
            AnchorNode(worldAnchorID: UUID(), matrix: simd_float4x4(translation: SIMD3(5, 4.5, -4))),
            AnchorNode(worldAnchorID: UUID(), matrix: simd_float4x4(translation: SIMD3(0.5, 3.4, -4))) // landing
        ]
        let pois = [
            NamedPOI(name: "A", category: .custom, positionInMap: SIMD3(0, 0, 3)),
            NamedPOI(name: "B", category: .custom, positionInMap: SIMD3(6, 3, -4))
        ]
        let manifest = BuildingMapManifest(
            schemaVersion: 4, displayName: "t", estimatedFloorArea: 160, maxSpanMeters: 10,
            boundsMin: .zero, boundsMax: .zero, floors: Self.floors, rooms: [],
            anchorNodes: anchors, pois: pois, walkedTrajectory: Self.twoTraversals()
        )
        let annotated = FloorTopology.annotate(manifest)
        #expect(annotated.anchorNodes.map(\.floorID) == [1, 2, 2])
        #expect(annotated.pois.map(\.floorID) == [1, 2])
        #expect(annotated.floorConnections?.count == 1)

        // Pre-v5 manifest on disk: no floorConnections → analysed when decoded.
        let encoder = JSONEncoder()
        encoder.dateEncodingStrategy = .iso8601
        let encoded = try encoder.encode(manifest)
        let decoded = try BuildingMapStore.decodeManifest(encoded)
        #expect(decoded.floorConnections?.count == 1)
        #expect(decoded.pois.map(\.floorID) == [1, 2])

        let single = BuildingMapManifest(
            displayName: "s", estimatedFloorArea: 100, maxSpanMeters: 10, boundsMin: .zero, boundsMax: .zero,
            floors: [Self.floors[0]], rooms: [], anchorNodes: [anchors[0]], pois: [pois[0]],
            walkedTrajectory: Self.walk([SIMD3(0, 0, 0), SIMD3(0, 0, 5)], startTime: 0)
        )
        let s = FloorTopology.annotate(single)
        #expect(s.floorConnections == [])
        #expect(s.walkedTrajectory.allSatisfy { $0.floorID == 1 && $0.isOnStairs == false })
    }
}

private extension simd_float4x4 {
    init(translation t: SIMD3<Float>) {
        self = matrix_identity_float4x4
        columns.3 = SIMD4(t, 1)
    }
}

@Suite("Stacked floor miniature (2.4)")
struct StackedFloorModelTests {
    /// Two 6 × 6 m storeys 3.2 m apart (1 m grid); the 1st floor has a 2 × 4 m block (x 2–4, z 1–5) that is not
    /// walkable; a stairs ramp polygon between them is not part of either slab.
    static func scene() -> (NavMeshWalkableRegion, [FloorCluster]) {
        var vertices: [SIMD3<Float>] = []
        var polys: [[Int]] = []
        func grid(_ y: Float, hole: ((Float) -> Bool, (Float) -> Bool)?) {
            for x in 0..<6 {
                for z in 0..<6 {
                    let cx = Float(x) + 0.5, cz = Float(z) + 0.5
                    if let hole, hole.0(cx), hole.1(cz) { continue }
                    let base = vertices.count
                    vertices += [SIMD3(Float(x), y, Float(z)), SIMD3(Float(x), y, Float(z + 1)),
                                 SIMD3(Float(x + 1), y, Float(z + 1)), SIMD3(Float(x + 1), y, Float(z))]
                    polys.append([base, base + 1, base + 2, base + 3])
                }
            }
        }
        grid(0, hole: ({ $0 > 2 && $0 < 4 }, { $0 > 1 && $0 < 5 }))
        grid(3.2, hole: nil)
        let ramp = vertices.count
        vertices += [SIMD3(6, 0, 0), SIMD3(6, 0, 1), SIMD3(9, 1.6, 1), SIMD3(9, 1.6, 0)]
        polys.append([ramp, ramp + 1, ramp + 2, ramp + 3])
        let walked = stride(from: Float(0.3), through: 5.7, by: 0.35).map { SIMD3<Float>($0, 0, 0.5) }
            + stride(from: Float(0.3), through: 5.7, by: 0.35).map { SIMD3<Float>($0, 3.2, 3.0) }
        let region = NavMeshWalkableRegion(vertices: vertices, polygonIndices: polys, floorElevations: [0, 3.2], trajectory: walked)
        let floors = [
            FloorCluster(id: 2, label: "2楼", baseElevationY: 3.2, minY: 3.1, maxY: 3.3, estimatedArea: 36),
            FloorCluster(id: 1, label: "1楼", baseElevationY: 0, minY: -0.1, maxY: 0.1, estimatedArea: 28)
        ]
        return (region, floors)
    }

    @Test("Storeys stacked bottom-up with the gap, slabs from walkable floor only, fitted to the size")
    func layout() throws {
        let (region, floors) = Self.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors, size: 0.36, storeyGap: 0.1))
        #expect(model.storeys.map(\.label) == ["1楼", "2楼"])
        #expect(model.storeys.map(\.modelY) == [0, 0.1])
        #expect(abs(model.storeys[0].area - 28) < 0.01 && abs(model.storeys[1].area - 36) < 0.01)   // ramp left out
        #expect(abs(model.scale - 0.06) < 1e-5)                                                     // 6 m → 0.36 m
        #expect(model.storeys[1].positions.allSatisfy { $0.y == 0.1 && abs($0.x) <= 0.18 + 1e-5 && abs($0.z) <= 0.18 + 1e-5 })
        // Heights: on the slabs at the floors, halfway up the stairs halfway between the slabs.
        #expect(model.modelHeight(0) == 0 && abs(model.modelHeight(3.2) - 0.1) < 1e-6 && abs(model.modelHeight(1.6) - 0.05) < 1e-6)
        #expect(model.modelPoint(SIMD3(3, 3.2, 3)) == SIMD3(0, 0.1, 0))
        let path = model.modelPath([SIMD3(0, 0, 0), SIMD3(0, 3.2, 0)], step: 0.32)
        #expect(path.count == 11 && abs(path[5].y - 0.05) < 1e-6 && abs(path[10].y - 0.1) < 1e-6)
    }

    /// A vertical wall along z at `x`, from `y` up to `y + height`, and a level square at `y` around (cx, cz).
    private static func wall(x: Float, y: Float, height: Float) -> SmoothMeshBuffers {
        SmoothMeshBuffers(vertices: [SIMD3(x, y, 1), SIMD3(x, y, 2), SIMD3(x, y + height, 2), SIMD3(x, y + height, 1)],
                          normals: Array(repeating: SIMD3(1, 0, 0), count: 4), triangleIndices: [0, 1, 2, 0, 2, 3])
    }
    private static func joined(_ meshes: [SmoothMeshBuffers]) -> SmoothMeshBuffers {
        meshes.reduce(into: SmoothMeshBuffers()) { out, m in
            let base = UInt32(out.vertices.count)
            out.vertices += m.vertices
            out.normals += m.normals
            out.triangleIndices += m.triangleIndices.map { $0 + base }
        }
    }
    private static func area(_ m: SmoothMeshBuffers) -> Float {
        stride(from: 0, to: m.triangleIndices.count, by: 3).reduce(0) { sum, t in
            let p = (0..<3).map { m.vertices[Int(m.triangleIndices[t + $0])] }
            return sum + simd_length(simd_cross(p[1] - p[0], p[2] - p[0])) / 2
        }
    }

    @Test("Sandbox: walls cut level per storey, scan debris away from the floor dropped, stairs kept apart")
    func sandboxCut() throws {
        let (region, floors) = Self.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors))
        let layers: [MapVisualLayer: SmoothMeshBuffers] = [
            // A wall through both storeys (one mesh each), one seen through a window 9 m off, a ceiling.
            .wall: Self.joined([Self.wall(x: 0, y: 0, height: 2.6), Self.wall(x: 0, y: 3.2, height: 2.6), Self.wall(x: -9, y: 0, height: 2.6)]),
            .ceiling: Self.wall(x: 1, y: 0, height: 1),
            .stairs: Self.wall(x: 5, y: 0, height: 3.2)
        ]
        let box = StoreySandbox(layers: layers, model: model, region: region, connections: [])
        #expect(box.storeys.map(\.floorID) == [1, 2])
        for (storey, base) in zip(box.storeys, [Float(0), 3.2]) {
            #expect(storey.layers.map(\.layer) == [.wall])
            let mesh = storey.layers[0].mesh
            #expect(mesh.vertices.allSatisfy { $0.x == 0 && $0.y >= base && $0.y <= base + StoreySandbox.wallHeight })
            #expect(abs(Self.area(mesh) - StoreySandbox.wallHeight) < 1e-4)   // 1 m long: nothing lost at the cut
            #expect(mesh.normals.count == mesh.vertices.count)
        }
        #expect(abs(Self.area(box.stairs) - 3.2) < 1e-4)
        // On the miniature: heights to scale from the slab; stairs reach from slab to slab.
        let up = model.sandboxMesh(box.storeys[1].layers[0].mesh, storey: 1)
        #expect(abs((up.vertices.map(\.y).max() ?? 0) - StoreySandbox.wallHeight * model.scale) < 1e-6)
        let stairs = model.sandboxStairs(box.stairs)
        #expect(abs((stairs.vertices.map(\.y).max() ?? 0) - model.storeys[1].modelY) < 1e-6 && stairs.vertices.map(\.y).min() == 0)
    }

    @Test("Sandbox file: reads back what was written, refuses another map version and damaged files")
    func sandboxFile() throws {
        let (region, floors) = Self.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors))
        let box = StoreySandbox(layers: [.wall: Self.wall(x: 0, y: 0, height: 2.6), .stairs: Self.wall(x: 5, y: 0, height: 3.2)],
                                model: model, region: region, connections: [])
        let data = box.encoded(sourceKey: "a")
        #expect(StoreySandbox(data: data, sourceKey: "a") == box)
        #expect(StoreySandbox(data: data, sourceKey: "b") == nil)
        for n in stride(from: 0, to: data.count, by: 7) { #expect(StoreySandbox(data: data.prefix(n), sourceKey: "a") == nil) }
        #expect(StoreySandbox(data: data + [0], sourceKey: "a") == nil)
    }

    @Test("Goals stay on the storey's own floor, never on a stairs ramp beside it")
    func goalOnOwnFloor() throws {
        let (region, floors) = Self.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors))
        #expect(model.storeys[0].polygonIDs.isDisjoint(with: model.storeys[1].polygonIDs))
        // Over the stairs ramp beside the 1st floor (x 6–9): the goal is the floor's edge, not the ramp.
        let edge = try #require(model.goal(storey: 0, at: SIMD2(6.3, 0.5), region: region, maxDistance: 0.6))
        #expect(edge.x <= 6 && abs(edge.y) < 1e-4)
        #expect(model.goal(storey: 0, at: SIMD2(6.7, 0.5), region: region, maxDistance: 0.6) == nil)
    }

    @Test("Tapped spots: walkable floor of that storey, nothing where the slab has a gap; names")
    func picking() throws {
        let (region, floors) = Self.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors))
        // 2nd floor, model point over (3, ·, 3): walkable there.
        let up = try #require(model.destination(storey: 1, model: model.modelPoint(SIMD3(3.3, 3.2, 2.7)), region: region))
        #expect(abs(up.x - 3.3) < 1e-3 && abs(up.y - 3.2) < 1e-3 && abs(up.z - 2.7) < 1e-3)
        // 1st floor at the same X, Z is inside the block (1 m from its edge along x): pulled to the nearest floor.
        let down = try #require(model.destination(storey: 0, model: model.modelPoint(SIMD3(3, 0, 3)), region: region, maxDistance: 1.2))
        #expect(abs(down.y) < 1e-4 && (down.x <= 2.01 || down.x >= 3.99))
        #expect(model.destination(storey: 0, model: model.modelPoint(SIMD3(3, 0, 3)), region: region, maxDistance: 0.5) == nil)
        #expect(model.storeyIndex(forMapY: 3.0) == 1 && model.storeyIndex(forMapY: 0.4) == 0)
        let poi = NamedPOI(name: "活动室", category: .activityRoom, floorID: 2, positionInMap: SIMD3(4, 3.2, 3))
        #expect(StackedFloorModel.destinationName(for: up, storeyLabel: "2楼", pois: [poi]) == "活动室附近")
        #expect(StackedFloorModel.destinationName(for: down, storeyLabel: "1楼", pois: [poi]) == "1楼所选位置")
    }
}

@Suite("Run log: miniature taps")
struct MiniatureTapLogTests {
    @Test("Taps are kept in order, rounded, and old logs without them still decode")
    func taps() throws {
        var recorder = NavigationRunRecorder(
            mapID: UUID(), mapName: "m", targetID: UUID(), targetName: "2楼所选位置",
            targetPosition: SIMD3(1, 2.6, 1), startPosition: .zero, route: [.zero, SIMD3(1, 2.6, 1)],
            routeLength: 5, relocalizeSeconds: nil, reusedAlignment: true)
        recorder.recordMiniatureTap(NavigationRunLog.MiniatureTap(t: -3.14159, storey: "2楼", tapped: SIMD3(1, 2.6, 1.2),
                                                                  result: SIMD3(1, 2.6, 1), poiName: nil))
        recorder.recordMiniatureTap(NavigationRunLog.MiniatureTap(t: 4, storey: "1楼", tapped: SIMD3(9, -1.5, 9),
                                                                  result: nil, poiName: nil))
        let taps = try #require(recorder.log.miniatureTaps)
        #expect(taps.map(\.storey) == ["2楼", "1楼"] && taps[0].t < 0 && abs(taps[0].t + 3.14) < 0.01 && taps[1].result == nil)
        let data = try JSONEncoder().encode(recorder.log)
        let decoded = try JSONDecoder().decode(NavigationRunLog.self, from: data)
        #expect(decoded.miniatureTaps == recorder.log.miniatureTaps)
        // A log written before taps were recorded.
        var object = try #require(try JSONSerialization.jsonObject(with: data) as? [String: Any])
        object.removeValue(forKey: "miniatureTaps")
        let old = try JSONDecoder().decode(NavigationRunLog.self, from: JSONSerialization.data(withJSONObject: object))
        #expect(old.miniatureTaps == nil)
    }
}

@Suite("Miniature: confirming the right goal")
struct MiniaturePickTests {
    @Test("Already there only on the same storey")
    func alreadyAt() {
        let config = NavigationSession.Configuration()
        let feet = SIMD3<Float>(8.3, -1.5195, -1.9)
        #expect(config.isAlreadyAt(SIMD3(8.6, -1.5195, -1.9), feet: feet))          // 0.3 m away
        #expect(!config.isAlreadyAt(SIMD3(8.3, 2.6094, -1.9), feet: feet))          // straight above
        #expect(!config.isAlreadyAt(feet, feet: SIMD3(8.3, 2.6094, -1.9)))          // straight below
        #expect(!config.isAlreadyAt(SIMD3(9.0, -1.5195, -1.9), feet: feet))
    }

    @Test("A pick is only valid for the map and storey on show; its snap offset is reported")
    func validity() {
        let map = UUID()
        let pick = MiniaturePick(mapID: map, floorID: 2, storeyLabel: "2楼", name: "2楼所选位置",
                                 tapped: SIMD3(1.7632, 2.57, 3.7127), point: SIMD3(1.7445, 2.6, 4.1824), poiID: nil)
        #expect(abs(pick.snapOffset - 0.470) < 0.001)
        #expect(pick.problem(mapID: map, isHidden: false) == nil)
        #expect(pick.problem(mapID: UUID(), isHidden: false) == .otherMap)
        #expect(pick.problem(mapID: nil, isHidden: false) == .otherMap)
        #expect(pick.problem(mapID: map, isHidden: true) == .miniatureHidden)
    }

    @Test("Every event is on disk as soon as it is appended")
    func log() throws {
        let root = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString, isDirectory: true)
        defer { try? FileManager.default.removeItem(at: root) }
        let writer = try MiniatureLogWriter(rootURL: root)
        var tap = MiniatureEvent(t: 1.234, kind: .tap)
        tap.storey = "2楼"
        tap.tapped = SIMD3(1, 2.5, 3)
        tap.hitHeight = 0.01
        try writer.append(MiniatureEvent(t: 0, kind: .open))
        #expect(try MiniatureLogWriter.read(writer.url).count == 1)
        try writer.append(tap)
        let events = try MiniatureLogWriter.read(writer.url)
        #expect(events.map(\.kind) == [.open, .tap] && events[1] == tap && events[1].result == nil && events[1].t == 1.23)
    }
}

@Suite("Choosing a spot on the whole building")
struct ChoosingOnBuildingTests {
    @Test("Lifted storeys: seen from the front, no slab hides another", arguments: [0, 37, 90, 200])
    func clearGap(degrees: Float) throws {
        let (region, floors) = StackedFloorModelTests.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors, size: 0.28))
        let a = degrees * .pi / 180, away = SIMD2<Float>(sin(a), -cos(a)), elevation = Float(40) * .pi / 180
        let gap = model.clearGap(away: away, elevation: elevation, margin: 0.03)
        // Height on the retina: up the slab counts sin, up the building cos.
        func seen(_ i: Int) -> [Float] {
            model.storeys[i].positions.map { simd_dot(SIMD2($0.x, $0.z), away) * sin(elevation) + Float(i) * gap * cos(elevation) }
        }
        let free = try #require(seen(1).min()) - (try #require(seen(0).max()))
        #expect(abs(free - 0.03) < 1e-4)
        #expect(model.clearGap(away: away, elevation: 0.01, margin: 0) == model.storeyGap)
        let e = model.extent(storey: 1, away: SIMD2(0, -1))
        #expect(abs(e.lo.x + 0.14) < 1e-4 && abs(e.hi.y - 0.14) < 1e-4)
    }

    @Test("A finger that went through the slab, or hovers over it, means the spot it covers")
    func lineOfSight() throws {
        let (region, floors) = StackedFloorModelTests.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors, size: 0.28))
        let spot = SIMD3<Float>(0.05, 0, -0.03), eye = SIMD3<Float>(0.1, 0.4, 0.48)
        let expected = try #require(model.mapPoint(storey: 1, model: spot))
        for past in [Float(-0.04), 0, 0.04] {
            let finger = spot + simd_normalize(spot - eye) * past
            let seen = try #require(model.mapPoint(storey: 1, seenAt: finger, from: eye))
            #expect(simd_distance(seen, expected) < 1e-3)
        }
        #expect(model.mapPoint(storey: 1, seenAt: SIMD3(0, 0.5, 0), from: eye) == nil)
    }
}

@Suite("Spoken guidance does not cut itself off")
struct SpeechQueueTests {
    @Test("A more important line cuts in; a less important one waits, and is given up when out of date")
    func importance() {
        var q = SpeechQueue()
        #expect(q.add("左手边是餐厅", priority: .info, now: 0) == [.speak("左手边是餐厅", interrupting: false)])
        #expect(q.add("前面上楼梯", priority: .safety, now: 1) == [.speak("前面上楼梯", interrupting: true)])
        #expect(q.add("前面右转", priority: .guidance, now: 1.5) == [])
        #expect(q.nextDeadline == 4)
        #expect(q.advance(now: 3.9) == [])
        #expect(q.advance(now: 4) == [.skipped("前面右转")])
        #expect(q.finished(now: 5) == [] && q.nextDeadline == nil)
    }

    @Test("Lines of the same importance let each other finish for a moment, then the newer one cuts in")
    func sameImportance() {
        var q = SpeechQueue()
        _ = q.add("还有三级", priority: .urgent, now: 0)
        #expect(q.add("最后一级", priority: .urgent, now: 1) == [])
        #expect(q.finished(now: 1.3) == [.speak("最后一级", interrupting: false)])
        _ = q.finished(now: 2.5)
        _ = q.add("我带你去餐厅", priority: .guidance, now: 3)
        #expect(q.add("前面右转", priority: .guidance, now: 4) == [])
        #expect(q.add("前面左转", priority: .guidance, now: 4.5) == [.skipped("前面右转")])
        #expect(q.advance(now: 6) == [.speak("前面左转", interrupting: true)])
    }

    @Test("A voice that never reports its end does not block the queue for ever")
    func lostEnd() {
        var q = SpeechQueue()
        _ = q.add("最后一级", priority: .urgent, now: 0)
        #expect(q.add("快到了", priority: .guidance, now: 60) == [.speak("快到了", interrupting: false)])
    }

    /// 4 m, a turn, 1.2 m, then a 1.5 m climb and 0.8 m to the goal.
    private static func stairsSession(turned: Bool) -> NavigationSession {
        let corner = SIMD3<Float>(0, 0, -4)
        let foot = turned ? SIMD3<Float>(1.2, 0, -4) : SIMD3<Float>(0, 0, -5.2)
        let dir = turned ? SIMD3<Float>(1, 0, 0) : SIMD3<Float>(0, 0, -1)
        let top = foot + dir * 2.4 + SIMD3(0, 1.5, 0)
        let route = PathPostProcessor().process(rawPoints: [.zero, corner, foot, top, top + dir * 0.8])
        return NavigationSession(targetID: UUID(), targetName: "餐厅", route: route, maneuvers: RouteManeuverBuilder().maneuvers(for: route), now: 0)
    }

    @Test("Stairs are announced 3.5 m ahead, in one line with a sharp turn in between")
    func stairsAhead() {
        var plain = Self.stairsSession(turned: false)
        #expect(plain.update(userFloorPosition: [0, 0, -1.5], now: 1).announcements == [])
        #expect(plain.update(userFloorPosition: [0, 0, -1.8], now: 2).announcements == [.maneuver(.stairsUp)])
        var turned = Self.stairsSession(turned: true)
        // From the start (the turn is 4 m ahead) the turn alone, then the stairs without repeating it.
        #expect(turned.update(userFloorPosition: .zero, now: 1).announcements == [.maneuver(.turnRight)])
        #expect(turned.update(userFloorPosition: [0, 0, -2], now: 2).announcements == [.maneuver(.stairsUp)])
        var late = Self.stairsSession(turned: true)
        #expect(late.update(userFloorPosition: [0, 0, -2], now: 1).announcements == [.turnThenStairs(turn: .turnRight, stairs: .stairsUp)])
        #expect(late.update(userFloorPosition: [0, 0, -3], now: 2).announcements == [])
    }

    @Test("A turn past the top of the stairs is said once the last step is taken")
    func turnAfterStairs() {
        let top = SIMD3<Float>(0, 1.5, -4.4)
        let route = PathPostProcessor().process(rawPoints: [.zero, [0, 0, -2], top, top + [0, 0, -1], top + [8, 0, -1]])
        var session = NavigationSession(targetID: UUID(), targetName: "餐厅", route: route, maneuvers: RouteManeuverBuilder().maneuvers(for: route), now: 0)
        #expect(session.update(userFloorPosition: .zero, now: 1).announcements == [.maneuver(.stairsUp)])
        #expect(session.update(userFloorPosition: [0, 1, -3.6], now: 2).announcements == [])
        #expect(session.update(userFloorPosition: top, now: 3).announcements == [.maneuver(.turnRight)])
    }

    @Test("On the stairs nothing is said about the goal; right after the last step it is")
    func goalAfterStairs() {
        var session = Self.stairsSession(turned: false)
        _ = session.update(userFloorPosition: [0, 0, -3], now: 1)
        let nearTop = session.update(userFloorPosition: [0, 1.2, -7.12], now: 2)
        #expect(nearTop.remainingDistance < 2 && nearTop.announcements == [])
        #expect(session.update(userFloorPosition: [0, 1.5, -7.65], now: 3).announcements == [.finalApproach("前方")])
    }
}

struct FrameLogTests {
    /// `seconds` seconds at 90 Hz; every `every`-th frame comes `spans` intervals after the one before.
    private static func log(_ state: FrameSecond.Miniature, seconds: Int, every: Int = .max, spans: Double = 2, rate: Double = 90, display: Double = 90) -> [FrameSecond] {
        var n = 0
        return (0..<seconds).map { s in
            var entry = FrameSecond(t: Double(s), miniature: state, refreshRate: display)
            while entry.seconds < 1 {
                n += 1
                entry.add(interval: (n % every == 0 ? spans : 1) / rate + (n % 2 == 0 ? 0.0004 : -0.0004))   // jitter
            }
            return entry
        }
    }

    @Test("Frames: steady is smooth, missed ones are counted per state of the miniature")
    func missedFrames() throws {
        let summary = try #require(FrameSummary(Self.log(.hidden, seconds: 20) + Self.log(.sandbox, seconds: 20, every: 10, spans: 3)))
        #expect(summary.refreshRate == 90)
        #expect(summary.rows.map(\.miniature) == [.hidden, .sandbox])
        let (hidden, sandbox) = (summary.rows[0], summary.rows[1])
        #expect(hidden.missed == 0 && hidden.verdict == .smooth && abs(hidden.framesPerSecond - 90) < 1)
        // Two missed for every ten that came.
        #expect(abs(sandbox.missedShare - 2.0 / 12) < 0.01 && sandbox.verdict == .stutters)
        #expect(abs(sandbox.worstMs - 33.3) < 0.6)
        #expect(FrameSummary(Self.log(.sandbox, seconds: 5))?.rows[0].verdict == .tooShort)
        #expect(FrameSummary([]) == nil)
    }

    @Test("Frames: judged by the display's own refresh rate, also when every other frame is missing")
    func refreshRate() throws {
        let slowDisplay = try #require(FrameSummary(Self.log(.hidden, seconds: 12, rate: 60, display: 60)))
        #expect(slowDisplay.refreshRate == 60 && slowDisplay.rows[0].missed == 0)
        let half = try #require(FrameSummary(Self.log(.sandbox, seconds: 12, rate: 45, display: 90)))
        #expect(half.refreshRate == 90 && abs(half.rows[0].missedShare - 0.5) < 0.01)
    }

    @Test("Frame log file: read back, latest found, a line cut short is skipped")
    func file() throws {
        let root = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        defer { try? FileManager.default.removeItem(at: root) }
        _ = try FrameLogFile(rootURL: root, startedAt: Date(timeIntervalSince1970: 1000))
        let file = try FrameLogFile(rootURL: root, startedAt: Date(timeIntervalSince1970: 9000))
        let log = Self.log(.slabs, seconds: 3)
        try file.append(Array(log.prefix(2)))
        try file.append([log[2]])
        #expect(FrameLogFile.latest(rootURL: root)?.lastPathComponent == file.url.lastPathComponent)
        #expect(FrameLogFile.read(file.url).map(\.bins) == log.map(\.bins))
        try (Data(contentsOf: file.url).dropLast(5)).write(to: file.url)
        #expect(FrameLogFile.read(file.url).count == 2)
    }
}

@Suite("Miniature: following the user, a storey facing them, the magnifier")
struct MiniatureViewTests {
    private static func follow() -> MiniatureFollow {
        MiniatureFollow(head: SIMD3(0, 1.5, 0), heading: SIMD2(0, -1), ahead: 0.42, left: 0.24)
    }

    @Test("Glides along a walk in one go: no jumps, not left behind, at rest after stopping")
    func glides() {
        var f = Self.follow()
        var starts = 0, biggest: Float = 0, lag: Float = 0, time = 0.0, head = SIMD3<Float>(0, 1.5, 0)
        for frame in 0..<1500 {
            time += 1 / 100
            let walking = frame < 1000   // 10 s at 1.3 m/s, with the head bobbing and swaying
            if walking { head.z -= 0.013 }
            let seen = head + SIMD3(0.015 * sin(Float(time) * 6), 0.02 * sin(Float(time) * 12), 0) * (walking ? 1 : 0)
            // Looking at the miniature (down left) all the time must not push it away.
            let before = f.position
            if f.isGliding || frame % 20 == 0, f.update(head: seen, facing: simd_normalize(SIMD2(-0.5, -0.9)), now: time) != nil { starts += 1 }
            biggest = max(biggest, simd_distance(f.position, before))
            if frame > 250, walking { lag = max(lag, f.position.horizontalDistance(to: head)) }
        }
        #expect(starts == 1)
        #expect(biggest < 0.035, "\(biggest)")      // at most about 3 m/s, while catching up
        #expect(lag < 0.12)
        #expect(!f.isGliding && f.position.horizontalDistance(to: head) < 0.06)
        #expect(simd_dot(f.heading, SIMD2(0, -1)) > 0.99)
    }

    @Test("Stays put while the user looks around or shifts; comes when their back is turned")
    func staysPut() {
        var f = Self.follow()
        var time = 0.0
        for i in 0..<100 {
            time += 0.2
            let a = Float(i) * 0.3
            #expect(f.update(head: SIMD3(0.3 * sin(a), 1.5, 0), facing: SIMD2(0.6 * sin(a), -0.8), now: time) == nil)
        }
        #expect(f.position == SIMD3(0, 1.5, 0))
        var reason: MiniatureFollow.Reason?
        for _ in 0..<400 {
            time += 0.01
            reason = f.update(head: SIMD3(0, 1.5, 0), facing: SIMD2(0, 1), now: time) ?? reason
        }
        #expect(reason == .outOfSight && !f.isGliding)
        #expect(simd_dot(f.heading, SIMD2(0, 1)) > 0.99)
    }

    @Test("A storey fits its space, whichever way it is turned")
    func sheet() throws {
        let (region, floors) = StackedFloorModelTests.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors, size: 0.28))
        for degrees in stride(from: Float(0), to: 360, by: 35) {
            let a = degrees * .pi / 180, away = SIMD2(sin(a), -cos(a))
            let sheet = model.sheet(storey: 1, away: away, within: SIMD2(0.44, 0.40), maxScale: 1)
            for p in [SIMD2<Float>(0, 0), SIMD2(6, 0), SIMD2(0, 6), SIMD2(6, 6)] {
                let q = model.point(p, on: sheet, away: away)
                #expect(abs(q.x) <= 0.22 && abs(q.y) <= 0.20)
            }
            #expect(sheet.size.x > 0.4399 || sheet.size.y > 0.3999)
        }
        // North up: north is up and east is right.
        let sheet = model.sheet(storey: 1, away: SIMD2(0, -1), within: SIMD2(0.44, 0.40))
        #expect(abs(sheet.scale * model.scale - 0.034) < 1e-6)
        #expect(model.point(SIMD2(3, 2), on: sheet, away: SIMD2(0, -1)).y > 0)
        #expect(model.point(SIMD2(4, 3), on: sheet, away: SIMD2(0, -1)).x > 0)
    }

    @Test("Magnifier: there and back, and the picture has things where they are")
    func loupe() throws {
        let view = LoupeView(center: SIMD2(3, 4), away: simd_normalize(SIMD2(0.6, -0.8)), scale: 0.0333)
        let p = SIMD2<Float>(0.05, -0.02)
        #expect(simd_distance(view.point(view.map(p)), p) < 1e-6)
        #expect(simd_distance(view.map(p), view.center) > 1.6 && simd_distance(view.map(p), view.center) < 1.63)

        let (region, floors) = StackedFloorModelTests.scene()
        let model = try #require(StackedFloorModel(region: region, floors: floors))
        let wall = SmoothMeshBuffers(vertices: [SIMD3(1, 0, 1), SIMD3(1, 0, 5), SIMD3(1, 2.6, 5), SIMD3(1, 2.6, 1)],
                                     normals: Array(repeating: SIMD3(1, 0, 0), count: 4), triangleIndices: [0, 1, 2, 0, 2, 3])
        let box = StoreySandbox(layers: [.wall: wall], model: model, region: region, connections: [])
        let image = try #require(StoreyImage(sandbox: box, storey: 0, model: model, region: region))
        func color(_ x: Float, _ z: Float) -> SIMD3<Float> {
            let uv = image.uv(SIMD2(x, z))
            let i = (Int(uv.y * Float(image.height)) * image.width + Int(uv.x * Float(image.width))) * 4
            return SIMD3(Float(image.pixels[i]), Float(image.pixels[i + 1]), Float(image.pixels[i + 2])) / 255
        }
        #expect(color(1, 3).min() > 0.8)                                     // the wall, though it has no thickness
        #expect(color(0.5, 0.5).y > color(0.5, 0.5).x + 0.2)                 // walkable: green
        #expect(simd_distance(color(3, 3), StoreyImage.background) < 0.01)   // the hole in the floor
        #expect(simd_distance(color(-1.5, 3), StoreyImage.background) < 0.01)
        #expect(image.pixels.count == image.width * image.height * 4)
    }
}
