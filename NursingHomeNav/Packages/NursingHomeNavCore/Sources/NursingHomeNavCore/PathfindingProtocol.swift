import Foundation
import simd

/// Decoupled pathfinding contract implemented by visionOS 27 `NativeNavMeshEngine` in the app
/// and by mock/synthetic engines in macOS unit tests.
public protocol PathfindingEngineProtocol: Sendable {
    func computePath(from start: SIMD3<Float>, to goal: SIMD3<Float>) async -> [SIMD3<Float>]?
}
