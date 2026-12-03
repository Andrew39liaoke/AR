import Foundation
import simd

/// Samples valid reachable random destinations across the scanned space.
public struct RandomDestinationSampler: Sendable {
    public struct Selection: Sendable, Equatable {
        public let sample: WalkableSample
        public let rawPath: [SIMD3<Float>]

        public init(sample: WalkableSample, rawPath: [SIMD3<Float>]) {
            self.sample = sample
            self.rawPath = rawPath
        }
    }

    public let minDistanceMeters: Float
    public let maxAttempts: Int

    public init(minDistanceMeters: Float = 3.5, maxAttempts: Int = 12) {
        self.minDistanceMeters = minDistanceMeters
        self.maxAttempts = maxAttempts
    }

    public func pickReachableDestination(
        from startPosition: SIMD3<Float>,
        currentFloorID: Int,
        candidates: [WalkableSample],
        scope: RandomSelectionScope = .entireBuilding,
        pathfinder: any PathfindingEngineProtocol
    ) async -> Selection? {
        var rng = SystemRandomNumberGenerator()
        return await pickReachableDestination(
            from: startPosition,
            currentFloorID: currentFloorID,
            candidates: candidates,
            scope: scope,
            pathfinder: pathfinder,
            using: &rng
        )
    }

    public func pickReachableDestination<G: RandomNumberGenerator>(
        from startPosition: SIMD3<Float>,
        currentFloorID: Int,
        candidates: [WalkableSample],
        scope: RandomSelectionScope = .entireBuilding,
        pathfinder: any PathfindingEngineProtocol,
        using generator: inout G
    ) async -> Selection? {
        let filtered = candidates.filter { sample in
            switch scope {
            case .entireBuilding:
                return simd_distance(startPosition, sample.position) >= minDistanceMeters
            case .crossFloorOnly:
                return sample.floorID != currentFloorID
            case .sameFloorOnly:
                return sample.floorID == currentFloorID &&
                    startPosition.horizontalDistance(to: sample.position) >= minDistanceMeters
            }
        }

        // Fallback: if room is compact (< minDistanceMeters), relax minimum distance down to 1.5m.
        let pool: [WalkableSample]
        if !filtered.isEmpty {
            pool = filtered
        } else if scope != .crossFloorOnly {
            pool = candidates.filter { sample in
                let floorMatches = scope == .entireBuilding || sample.floorID == currentFloorID
                return floorMatches && simd_distance(startPosition, sample.position) >= 1.5
            }
        } else {
            return nil
        }

        var shuffled = pool
        shuffled.shuffle(using: &generator)

        let limit = min(maxAttempts, shuffled.count)
        for index in 0..<limit {
            let candidate = shuffled[index]
            if let path = await pathfinder.computePath(from: startPosition, to: candidate.position),
               path.count >= 2 {
                return Selection(sample: candidate, rawPath: path)
            }
        }

        return nil
    }
}
