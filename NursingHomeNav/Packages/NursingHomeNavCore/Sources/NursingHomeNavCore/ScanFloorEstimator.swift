import Foundation
import simd

/// Live floor height under the user while scanning, from the detected horizontal floor planes.
///
/// The recorder used to average *all* floor planes. On a multi-floor scan that average falls between the
/// storeys, and on the lower floor it can still look like a plausible eye height (e.g. 1.0 m below the head),
/// so trajectory points and POIs got a floor height tens of centimetres off. Only planes at a human eye
/// height below the head take part now, which leaves single-floor scans unchanged (every plane qualifies,
/// so it is the same area-weighted average) and excludes the other storeys.
///
/// Under the head (R2, schema 4+ maps): planes carry their real shape, so a plane counts only when its shape
/// covers the head's X, Z. On the stairs the height window alone also takes the landings (they sit 0.8–2.2 m
/// below the head on half of the flight), which put 53 of 116 stairs points of the 12-10 scan more than 0.2 m
/// off; with the shape test it is 5. Among the planes under the head (a tread, a landing, the floor) the one
/// nearest the expected foot height wins. Off every shape (on a flight between treads) it is eye height below
/// the head. Planes without a shape (older maps) keep the old area-weighted rule.
public enum ScanFloorEstimator {
    public struct Estimate: Sendable, Equatable {
        public let floorY: Float
        /// True when floor planes gave the height; false for the eye-height fallback (stairs, no planes yet).
        public let fromPlanes: Bool
        /// True when a plane's real shape covers the point (the plane under the head, not an average).
        public var underfoot = false
    }

    /// - Parameter xz: the head's X, Z; with it, planes that store their shape count only when they cover it.
    public static func floorY(
        headY: Float,
        xz: SIMD2<Float>? = nil,
        planes: some Sequence<CapturedFloorPlane>,
        eyeHeightRange: ClosedRange<Float> = 0.8...2.2,
        defaultEyeHeight: Float = 1.55,
        minTotalArea: Float = 0.1
    ) -> Estimate {
        var weighted: Float = 0
        var area: Float = 0
        var underfoot: Float?
        let expectedFoot = headY - defaultEyeHeight
        for plane in planes where plane.elevationY.isFinite {
            guard eyeHeightRange.contains(headY - plane.elevationY) else { continue }
            if let xz, let inside = plane.containsXZ(xz) {
                // A shape tells where the plane really is: a tread counts too, since it is what the user stands on.
                if inside, abs(plane.elevationY - expectedFoot) < abs((underfoot ?? .infinity) - expectedFoot) {
                    underfoot = plane.elevationY
                }
                continue
            }
            guard !plane.isStairs else { continue }
            weighted += plane.elevationY * plane.area
            area += plane.area
        }
        if let underfoot {
            return Estimate(floorY: underfoot, fromPlanes: true, underfoot: true)
        }
        if area > minTotalArea {
            return Estimate(floorY: weighted / area, fromPlanes: true)
        }
        return Estimate(floorY: headY - defaultEyeHeight, fromPlanes: false)
    }
}
