import Foundation
import NursingHomeNavCore
import RealityKit
import simd

/// Visual category mapped from `PathSegmentKind` for custom arrow and effect styling.
public enum PathVisualKind: Sendable {
    case flatCorridor
    case stairsUp
    case stairsDown
    case localDetour

    public init(segmentKind: PathSegmentKind) {
        switch segmentKind {
        case .flatCorridor: self = .flatCorridor
        case .stairsUp: self = .stairsUp
        case .stairsDown: self = .stairsDown
        case .localDetour: self = .localDetour
        }
    }
}

/// Extension slot for custom arrows, `.usdz` / Reality Composer Pro (`.rkassets`) prefabs,
/// and destination arrival effects.
///
/// Swap `DefaultPlaceholderVisualAssets` with your own implementation in `AppCoordinator`
/// without modifying scanning, NavMesh baking, or route tracking.
@MainActor
public protocol NavigationVisualAssetProvider: AnyObject {
    /// Preloads `.usdz` or `RealityKitContent` (`.rkassets`) templates ahead of navigation.
    func preloadAssets() async throws

    /// Creates a reusable guidance arrow entity.
    /// Convention: tip points along `-Z`, up is `+Y`, bottom-center pivot `(0, 0, 0)`, meter scale.
    func makeArrowEntity(for kind: PathVisualKind) -> Entity

    /// Drives per-frame arrow effects (wave pulse, ShaderGraph parameter flow, opacity, etc.).
    func updateArrowAnimation(
        entity: Entity,
        indexInPath: Int,
        totalCount: Int,
        elapsedTime: TimeInterval,
        kind: PathVisualKind
    )

    /// Creates the persistent 3D destination beacon shown while navigating.
    func makeDestinationMarkerEntity(targetName: String, floorLabel: String) -> Entity

    /// Plays the destination arrival effect when the coordinator transitions to `.arrived`.
    func playArrivalEffect(at positionInMap: SIMD3<Float>, in parent: Entity, targetName: String)

    /// Clears any active arrival effect when starting a new route or resetting navigation.
    func clearArrivalEffect()
}
