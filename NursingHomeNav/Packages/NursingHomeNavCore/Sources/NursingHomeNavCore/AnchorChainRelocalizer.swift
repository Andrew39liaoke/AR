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

    /// Gravity-aligned (yaw + translation) best fit of the map onto the world using every tracked anchor near
    /// the user, weighted by distance to the head (Gaussian, `sigma`). A single anchor's re-localized
    /// orientation is often off by 1–3°, which moves geometry 10 m away by 20–50 cm; the anchor *positions*
    /// spread over several meters pin the rotation much better. Anchors that disagree with the fit by more
    /// than `outlierMeters` (wrongly re-localized) are dropped and the fit is repeated.
    /// Returns nil when fewer than two usable anchors span at least `minSpread` meters (use the single-anchor
    /// alignment then).
    public func fitWorldFromMap(
        headPositionInWorld: SIMD3<Float>,
        liveTrackedAnchors: [UUID: simd_float4x4],
        savedNodes: [AnchorNode],
        sigma: Float = 6,
        maxDistance: Float = 18,
        minSpread: Float = 2.5,
        outlierMeters: Float = 0.6
    ) -> simd_float4x4? {
        struct Pair { let map: SIMD3<Float>; let world: SIMD3<Float>; let weight: Float }
        var pairs: [Pair] = []
        for node in savedNodes {
            guard let live = liveTrackedAnchors[node.worldAnchorID] else { continue }
            let world = live.translation
            let d = simd_distance(SIMD2(world.x, world.z), SIMD2(headPositionInWorld.x, headPositionInWorld.z))
            guard d <= maxDistance else { continue }
            pairs.append(Pair(map: node.matrix.translation, world: world, weight: exp(-(d * d) / (2 * sigma * sigma))))
        }

        func solve(_ pairs: [Pair]) -> simd_float4x4? {
            guard pairs.count >= 2 else { return nil }
            let wSum = pairs.reduce(Float(0)) { $0 + $1.weight }
            guard wSum > 1e-6 else { return nil }
            let mapC = pairs.reduce(SIMD3<Float>.zero) { $0 + $1.map * $1.weight } / wSum
            let worldC = pairs.reduce(SIMD3<Float>.zero) { $0 + $1.world * $1.weight } / wSum
            // Horizontal spread of the anchors that actually carry weight.
            let spread = pairs.filter { $0.weight > 0.05 }.map { simd_distance(SIMD2($0.map.x, $0.map.z), SIMD2(mapC.x, mapC.z)) }.max() ?? 0
            guard spread * 2 >= minSpread else { return nil }
            // 2D weighted Procrustes in XZ: rotation about +Y.
            var sxx: Float = 0, sxy: Float = 0
            for p in pairs {
                let a = SIMD2(p.map.x - mapC.x, p.map.z - mapC.z)
                let b = SIMD2(p.world.x - worldC.x, p.world.z - worldC.z)
                sxx += p.weight * (a.x * b.x + a.y * b.y)
                sxy += p.weight * (a.x * b.y - a.y * b.x)
            }
            // Angle that rotates map XZ onto world XZ (x→z positive), converted to a rotation about +Y.
            let theta = atan2(sxy, sxx)
            let rotation = simd_quatf(angle: -theta, axis: SIMD3(0, 1, 0))
            let t = worldC - rotation.act(mapC)
            var m = simd_float4x4(rotation)
            m.columns.3 = SIMD4(t, 1)
            return m
        }

        guard let first = solve(pairs) else { return nil }
        let inliers = pairs.filter { p in
            let mapped = first * SIMD4(p.map, 1)
            return simd_distance(SIMD3(mapped.x, mapped.y, mapped.z), p.world) <= outlierMeters
        }
        if inliers.count == pairs.count { return first }
        return solve(inliers)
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

    /// Height sanity check of an alignment against the user's head.
    public struct VerticalPlausibility: Sendable, Equatable {
        /// World height of the mapped floor that lands closest to the world floor (visionOS puts the world
        /// origin on the floor the session started on, so ≈ 0 when the alignment is right). Its distance from
        /// the world floor is the alignment's vertical error.
        public let floorHeightInWorld: Float
        /// Head height above the mapped floor the user is standing on.
        public let headAboveFloor: Float
        /// Index into the given `mapFloorYs` of the floor the user is standing on.
        public let headFloorIndex: Int
        public let isPlausible: Bool
        /// The alignment itself is right: a mapped floor lands on the world floor.
        public var isFloorAligned: Bool = true
        /// The head is at a human height above a mapped floor or staircase (where the user is, not whether
        /// the alignment is right).
        public var isHeadPlausible: Bool = true
        /// Head is over a staircase's walking line rather than a storey floor.
        public var isOnStairs: Bool = false

        public init(floorHeightInWorld: Float, headAboveFloor: Float, headFloorIndex: Int, isPlausible: Bool,
                    isFloorAligned: Bool = true, isHeadPlausible: Bool = true, isOnStairs: Bool = false) {
            self.floorHeightInWorld = floorHeightInWorld
            self.headAboveFloor = headAboveFloor
            self.headFloorIndex = headFloorIndex
            self.isPlausible = isPlausible
            self.isFloorAligned = isFloorAligned
            self.isHeadPlausible = isHeadPlausible
            self.isOnStairs = isOnStairs
        }

        /// "floor" (alignment wrong), "head" (user at an unknown height), or "none".
        public var failedCheck: String { !isFloorAligned ? "floor" : (!isHeadPlausible ? "head" : "none") }
    }

    /// Single-floor convenience for `verticalPlausibility(worldFromMap:headInWorld:mapFloorYs:...)`.
    public static func verticalPlausibility(
        worldFromMap: simd_float4x4,
        headInWorld: SIMD3<Float>,
        mapFloorY: Float,
        worldFloorY: Float = 0,
        floorTolerance: Float = 0.35,
        headHeightRange: ClosedRange<Float> = 0.5...2.1
    ) -> VerticalPlausibility {
        verticalPlausibility(
            worldFromMap: worldFromMap,
            headInWorld: headInWorld,
            mapFloorYs: [mapFloorY],
            worldFloorY: worldFloorY,
            floorTolerance: floorTolerance,
            headHeightRange: headHeightRange
        )
    }

    /// Checks that `worldFromMap` puts the mapped floors where the real floors are.
    ///
    /// Right after launch visionOS can report restored WorldAnchors in a frame that is rigidly wrong as a
    /// whole (seen on device: all anchors agreed with each other to 2 cm, but the floor came out 0.6 m low
    /// and the overlay sat across the corridor, until ARKit corrected itself ~35 s later). Such a frame passes
    /// every anchor-consistency test, so it is caught by height instead.
    ///
    /// Multi-floor maps: the world floor (`worldFloorY`, y = 0) is the floor the session started on, which can
    /// be any mapped floor, and the user may have walked to another floor since. So the check asks two things:
    /// - some mapped floor lands within `floorTolerance` of the world floor (the session's start floor), and
    /// - the head is at a human height above one of the mapped floors (the floor the user is on now).
    /// With a single floor both refer to the same floor and this is the original single-floor check.
    /// On stairs and landings the head is at no human height above any storey floor: with `connections`
    /// given, a head at a human height above a staircase's walking line passes as well.
    /// A frame that is wrong by exactly one storey height cannot be caught by height alone.
    public static func verticalPlausibility(
        worldFromMap: simd_float4x4,
        headInWorld: SIMD3<Float>,
        mapFloorYs: [Float],
        worldFloorY: Float = 0,
        floorTolerance: Float = 0.35,
        headHeightRange: ClosedRange<Float> = 0.5...2.1,
        typicalHeadHeight: Float = 1.55,
        connections: [FloorConnection] = []
    ) -> VerticalPlausibility {
        let floors = mapFloorYs.filter(\.isFinite)
        guard !floors.isEmpty else {
            return VerticalPlausibility(floorHeightInWorld: .nan, headAboveFloor: .nan, headFloorIndex: 0, isPlausible: false,
                                        isFloorAligned: false, isHeadPlausible: false)
        }
        let headInMap = worldFromMap.inverse * SIMD4(headInWorld, 1)
        // World height of each mapped floor below the head's horizontal position.
        let worldYs = floors.map { (worldFromMap * SIMD4(headInMap.x, $0, headInMap.z, 1)).y }

        let startFloor = worldYs.indices.min { abs(worldYs[$0] - worldFloorY) < abs(worldYs[$1] - worldFloorY) }!
        let floorHeight = worldYs[startFloor]

        // Floor under the head: prefer floors with the head in the human range, then the most typical height.
        let headFloor = worldYs.indices.min { a, b in
            let ha = headInWorld.y - worldYs[a], hb = headInWorld.y - worldYs[b]
            let inA = headHeightRange.contains(ha), inB = headHeightRange.contains(hb)
            if inA != inB { return inA }
            return abs(ha - typicalHeadHeight) < abs(hb - typicalHeadHeight)
        }!
        let headAbove = headInWorld.y - worldYs[headFloor]

        let floorOK = abs(floorHeight - worldFloorY) <= floorTolerance
        let originalIndex = mapFloorYs.firstIndex(of: floors[headFloor]) ?? headFloor
        if !headHeightRange.contains(headAbove),
           let foot = FloorTopology.footOnConnection(
               headInMap: SIMD3(headInMap.x, headInMap.y, headInMap.z), connections: connections, eyeHeight: typicalHeadHeight
           ) {
            // On the stairs: head height above the stairs under it; the storey is the nearest one.
            let nearest = mapFloorYs.indices.min { abs(mapFloorYs[$0] - foot.y) < abs(mapFloorYs[$1] - foot.y) } ?? originalIndex
            return VerticalPlausibility(
                floorHeightInWorld: floorHeight,
                headAboveFloor: headInMap.y - foot.y,
                headFloorIndex: nearest,
                isPlausible: floorOK,
                isFloorAligned: floorOK,
                isHeadPlausible: true,
                isOnStairs: true
            )
        }
        let headOK = headHeightRange.contains(headAbove)
        return VerticalPlausibility(
            floorHeightInWorld: floorHeight,
            headAboveFloor: headAbove,
            headFloorIndex: originalIndex,
            isPlausible: floorOK && headOK,
            isFloorAligned: floorOK,
            isHeadPlausible: headOK
        )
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
