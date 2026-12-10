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
/// XZ containment is not used: the stored plane rectangles are our own bounding boxes of visionOS planes, and
/// visionOS merges a whole connected floor (an L-shaped corridor + lobby) into one plane, so its rectangle
/// covers far more than the floor (up to ~970 m² on the 12-04 map). The height window alone separates storeys,
/// which are ≥ 2.5 m apart. With the real shape (`CapturedFloorPlane.meshXZ`, schema 4) containment becomes
/// possible later.
public enum ScanFloorEstimator {
    public struct Estimate: Sendable, Equatable {
        public let floorY: Float
        /// True when floor planes gave the height; false for the eye-height fallback (stairs, no planes yet).
        public let fromPlanes: Bool
    }

    public static func floorY(
        headY: Float,
        planes: some Sequence<CapturedFloorPlane>,
        eyeHeightRange: ClosedRange<Float> = 0.8...2.2,
        defaultEyeHeight: Float = 1.55,
        minTotalArea: Float = 0.1
    ) -> Estimate {
        var weighted: Float = 0
        var area: Float = 0
        for plane in planes where !plane.isStairs && plane.elevationY.isFinite {
            guard eyeHeightRange.contains(headY - plane.elevationY) else { continue }
            weighted += plane.elevationY * plane.area
            area += plane.area
        }
        if area > minTotalArea {
            return Estimate(floorY: weighted / area, fromPlanes: true)
        }
        return Estimate(floorY: headY - defaultEyeHeight, fromPlanes: false)
    }
}
