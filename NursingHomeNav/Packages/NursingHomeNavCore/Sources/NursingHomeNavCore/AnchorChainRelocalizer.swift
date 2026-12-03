import Foundation
import simd

/// Multi-anchor relocalization and smooth drift-correction solver for aligning
/// Map Space onto the live ARKit World Space (`worldFromMap`).
public struct AnchorChainRelocalizer: Sendable {
    public struct AlignmentMatch: Sendable, Equatable {
        public let anchorID: UUID
        public let worldFromMap: simd_float4x4
        public let distanceToHead: Float

        public init(anchorID: UUID, worldFromMap: simd_float4x4, distanceToHead: Float) {
            self.anchorID = anchorID
            self.worldFromMap = worldFromMap
            self.distanceToHead = distanceToHead
        }
    }

    public struct BlendResult: Sendable, Equatable {
        public let transform: simd_float4x4
        public let didHardSnap: Bool

        public init(transform: simd_float4x4, didHardSnap: Bool) {
            self.transform = transform
            self.didHardSnap = didHardSnap
        }
    }

    public let hysteresisMeters: Float
    public let hardSnapDistanceMeters: Float
    public let hardSnapAngleDegrees: Float

    public init(
        hysteresisMeters: Float = 1.5,
        hardSnapDistanceMeters: Float = 0.5,
        hardSnapAngleDegrees: Float = 10.0
    ) {
        self.hysteresisMeters = hysteresisMeters
        self.hardSnapDistanceMeters = hardSnapDistanceMeters
        self.hardSnapAngleDegrees = hardSnapAngleDegrees
    }

    /// Computes `T_{W <- M} = T_{W <- A_k}^{live} * (T_{M <- A_k}^{saved})^{-1}`.
    public func solveWorldFromMap(
        liveAnchorPose: simd_float4x4,
        savedMapFromAnchor: simd_float4x4
    ) -> simd_float4x4 {
        liveAnchorPose * simd_inverse(savedMapFromAnchor)
    }

    /// Selects the closest currently tracked anchor node with hysteresis to avoid rapid anchor flipping.
    public func selectBestAlignment(
        headPositionInWorld: SIMD3<Float>,
        liveTrackedAnchors: [UUID: simd_float4x4],
        savedNodes: [AnchorNode],
        currentAnchorID: UUID?
    ) -> AlignmentMatch? {
        var candidates: [AlignmentMatch] = []
        candidates.reserveCapacity(savedNodes.count)

        for node in savedNodes {
            guard let livePose = liveTrackedAnchors[node.worldAnchorID] else { continue }
            let dist = simd_distance(headPositionInWorld, livePose.translation)
            let worldFromMap = solveWorldFromMap(liveAnchorPose: livePose, savedMapFromAnchor: node.matrix)
            candidates.append(
                AlignmentMatch(anchorID: node.worldAnchorID, worldFromMap: worldFromMap, distanceToHead: dist)
            )
        }

        guard let closest = candidates.min(by: { $0.distanceToHead < $1.distanceToHead }) else {
            return nil
        }

        if let currentAnchorID,
           let current = candidates.first(where: { $0.anchorID == currentAnchorID }),
           closest.anchorID != currentAnchorID,
           current.distanceToHead - closest.distanceToHead < hysteresisMeters {
            return current
        }

        return closest
    }

    /// Smoothly blends `current` toward `target` (LERP translation + SLERP rotation),
    /// or hard-snaps when a large discontinuity (e.g. Digital Crown recenter) occurs.
    public func blendTransform(
        current: simd_float4x4,
        target: simd_float4x4,
        alpha: Float = 0.15
    ) -> BlendResult {
        let curPos = current.translation
        let tgtPos = target.translation
        let curQuat = simd_quatf(current)
        let tgtQuat = simd_quatf(target)

        let posDelta = simd_distance(curPos, tgtPos)
        let dotVal = simd_clamp(abs(simd_dot(curQuat.vector, tgtQuat.vector)), 0, 1)
        let angleDeg = 2.0 * acos(dotVal) * 180.0 / .pi

        if posDelta > hardSnapDistanceMeters || angleDeg > hardSnapAngleDegrees {
            return BlendResult(transform: target, didHardSnap: true)
        }

        let t = simd_clamp(alpha, 0, 1)
        let blendedPos = simd_mix(curPos, tgtPos, SIMD3<Float>(repeating: t))
        let blendedQuat = simd_slerp(curQuat, tgtQuat, t)
        var result = simd_matrix4x4(blendedQuat)
        result.columns.3 = SIMD4(blendedPos.x, blendedPos.y, blendedPos.z, 1)
        return BlendResult(transform: result, didHardSnap: false)
    }

    /// Extracts a gravity-aligned horizontal (yaw-only) origin transform from any headset pose.
    public static func horizontalOriginTransform(from headPose: simd_float4x4) -> simd_float4x4 {
        let pos = headPose.translation
        // Headset forward is -Z in column 2.
        let forward = SIMD3<Float>(-headPose.columns.2.x, 0, -headPose.columns.2.z)
        let len = simd_length(forward)
        let yaw: Float = len > 1e-4 ? atan2(-forward.x, -forward.z) : 0
        let quat = simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0))
        var m = simd_matrix4x4(quat)
        m.columns.3 = SIMD4(pos.x, pos.y, pos.z, 1)
        return m
    }
}
