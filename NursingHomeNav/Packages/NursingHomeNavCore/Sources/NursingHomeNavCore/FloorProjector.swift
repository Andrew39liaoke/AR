import Foundation
import simd

/// Projects the Vision Pro headset eye-level position down onto the user's current walkable floor.
public struct FloorProjector: Sendable {
    public struct Result: Sendable, Equatable {
        public let floorPosition: SIMD3<Float>
        public let floorID: Int
        public let usedTriangleRaycast: Bool

        public init(floorPosition: SIMD3<Float>, floorID: Int, usedTriangleRaycast: Bool) {
            self.floorPosition = floorPosition
            self.floorID = floorID
            self.usedTriangleRaycast = usedTriangleRaycast
        }
    }

    public let minEyeAboveFloor: Float
    public let maxEyeAboveFloor: Float
    public let defaultEyeHeight: Float

    public init(
        minEyeAboveFloor: Float = 0.75,
        maxEyeAboveFloor: Float = 2.30,
        defaultEyeHeight: Float = 1.55
    ) {
        self.minEyeAboveFloor = minEyeAboveFloor
        self.maxEyeAboveFloor = maxEyeAboveFloor
        self.defaultEyeHeight = defaultEyeHeight
    }

    public func project(
        headPosition: SIMD3<Float>,
        floorTriangles: [FloorTriangle],
        floors: [FloorCluster]
    ) -> Result {
        // Level 1: Downward vertical raycast against cleaned walkable floor triangles.
        var bestHitY: Float?
        for tri in floorTriangles {
            guard headPosition.x >= tri.minX, headPosition.x <= tri.maxX,
                  headPosition.z >= tri.minZ, headPosition.z <= tri.maxZ else {
                continue
            }
            guard let hitY = verticalIntersectionY(x: headPosition.x, z: headPosition.z, triangle: tri) else {
                continue
            }
            let drop = headPosition.y - hitY
            guard drop >= minEyeAboveFloor, drop <= maxEyeAboveFloor else { continue }
            if let current = bestHitY {
                if hitY > current { bestHitY = hitY }
            } else {
                bestHitY = hitY
            }
        }

        if let hitY = bestHitY {
            let floorID = nearestFloorID(forY: hitY, floors: floors)
            return Result(
                floorPosition: SIMD3(headPosition.x, hitY, headPosition.z),
                floorID: floorID,
                usedTriangleRaycast: true
            )
        }

        // Level 2: Fallback to matching FloorCluster base elevation.
        let matchingFloor = floors
            .filter {
                let drop = headPosition.y - $0.baseElevationY
                return drop >= minEyeAboveFloor && drop <= maxEyeAboveFloor
            }
            .min { abs((headPosition.y - $0.baseElevationY) - defaultEyeHeight) < abs((headPosition.y - $1.baseElevationY) - defaultEyeHeight) }

        if let floor = matchingFloor {
            return Result(
                floorPosition: SIMD3(headPosition.x, floor.baseElevationY, headPosition.z),
                floorID: floor.id,
                usedTriangleRaycast: false
            )
        }

        let estimatedY = headPosition.y - defaultEyeHeight
        return Result(
            floorPosition: SIMD3(headPosition.x, estimatedY, headPosition.z),
            floorID: nearestFloorID(forY: estimatedY, floors: floors),
            usedTriangleRaycast: false
        )
    }

    private func verticalIntersectionY(x: Float, z: Float, triangle: FloorTriangle) -> Float? {
        let v0x = triangle.b.x - triangle.a.x
        let v0z = triangle.b.z - triangle.a.z
        let v1x = triangle.c.x - triangle.a.x
        let v1z = triangle.c.z - triangle.a.z
        let det = v0x * v1z - v1x * v0z
        guard abs(det) > 1e-6 else { return nil }

        let px = x - triangle.a.x
        let pz = z - triangle.a.z
        let u = (px * v1z - v1x * pz) / det
        let v = (v0x * pz - px * v0z) / det
        let eps: Float = -1e-4
        guard u >= eps, v >= eps, (u + v) <= 1.0 - eps else { return nil }

        return triangle.a.y + u * (triangle.b.y - triangle.a.y) + v * (triangle.c.y - triangle.a.y)
    }

    private func nearestFloorID(forY y: Float, floors: [FloorCluster]) -> Int {
        floors.min { abs($0.baseElevationY - y) < abs($1.baseElevationY - y) }?.id ?? 1
    }
}
