import Foundation
import simd

/// Keeps the floor miniature at the user's side: it stays where it is until they walk away from it or turn their
/// back on it, then glides along with them without a break, and rests again once they stand still.
///
/// What moves is the eye position and the heading the miniature is placed for. While walking the heading is the
/// walking direction, never where the head points, so looking at the miniature does not push it away.
public struct MiniatureFollow: Sendable {
    public enum Reason: String, Sendable {
        case walkedAway = "walked away"
        case outOfSight = "out of sight"
    }

    /// It starts to glide this far (m) from where it was placed.
    static let startDistance: Float = 0.6
    /// Further than this from where the head points, for `outOfSightSeconds`: out of sight.
    static let outOfSight: Float = 75 * .pi / 180
    static let outOfSightSeconds: TimeInterval = 1
    /// Faster than this (m/s) the user is walking, slower than `standing` they have stopped.
    static let walking: Float = 0.5
    static let standing: Float = 0.25
    /// Stiffness of the glide (1/s), reached over `easeIn` seconds.
    static let stiffness: Float = 4.5
    static let easeIn: Float = 0.6

    /// Eye position and heading (unit X, Z) it is placed for.
    public private(set) var position: SIMD3<Float>
    public private(set) var heading: SIMD2<Float>
    public private(set) var isGliding = false

    /// Where it stands relative to the eyes: metres ahead and to the left.
    private let ahead: Float, left: Float
    private var velocity = SIMD2<Float>.zero
    private var headVelocity = SIMD2<Float>.zero
    private var last: (head: SIMD2<Float>, time: TimeInterval)?
    private var glidingFor: Float = 0
    private var stoodFor: Float = 0
    private var turnTo: SIMD2<Float>?
    private var outOfSightSince: TimeInterval?

    public init(head: SIMD3<Float>, heading: SIMD2<Float>, ahead: Float, left: Float) {
        position = head
        self.heading = heading
        self.ahead = ahead
        self.left = left
    }

    /// Moves it for the user's head now. Call at every frame while `isGliding`, else a few times a second.
    /// - Returns: why it began to glide, at the moment it does.
    public mutating func update(head: SIMD3<Float>, facing: SIMD2<Float>, now: TimeInterval) -> Reason? {
        let xz = SIMD2(head.x, head.z)
        guard let last, now > last.time else {
            if self.last == nil { self.last = (xz, now) }
            return nil
        }
        self.last = (xz, now)
        let elapsed = Float(now - last.time)
        guard elapsed < 1 else {
            // Not seen for a while (tracking lost, headset off): simply be there.
            if simd_distance(xz, SIMD2(position.x, position.z)) > Self.startDistance { place(head: head, heading: facing) }
            return nil
        }
        headVelocity += ((xz - last.head) / elapsed - headVelocity) * Self.part(elapsed, of: 0.25)
        let reason = isGliding ? nil : reasonToStart(head: xz, facing: facing, now: now)
        if let reason {
            isGliding = true
            glidingFor = 0
            stoodFor = 0
            turnTo = reason == .outOfSight ? facing : nil
        } else if isGliding {
            glide(to: head, elapsed)
        }
        return reason
    }

    private mutating func place(head: SIMD3<Float>, heading: SIMD2<Float>) {
        position = head
        self.heading = heading
        isGliding = false
        velocity = .zero
        headVelocity = .zero
        outOfSightSince = nil
    }

    private mutating func reasonToStart(head: SIMD2<Float>, facing: SIMD2<Float>, now: TimeInterval) -> Reason? {
        let at = SIMD2(position.x, position.z)
        if simd_distance(head, at) > Self.startDistance { return .walkedAway }
        let to = at + heading * ahead - SIMD2(-heading.y, heading.x) * left - head
        guard simd_length(to) > 0.05, simd_dot(simd_normalize(to), facing) < cos(Self.outOfSight) else {
            outOfSightSince = nil
            return nil
        }
        let since = outOfSightSince ?? now
        outOfSightSince = since
        return now - since >= Self.outOfSightSeconds ? .outOfSight : nil
    }

    private mutating func glide(to head: SIMD3<Float>, _ elapsed: Float) {
        outOfSightSince = nil
        let speed = simd_length(headVelocity)
        if speed > Self.walking { turnTo = headVelocity / speed }
        if let turnTo {
            let angle = atan2(heading.x * turnTo.y - heading.y * turnTo.x, simd_dot(heading, turnTo)) * Self.part(elapsed, of: 0.35)
            heading = simd_normalize(SIMD2(heading.x * cos(angle) - heading.y * sin(angle), heading.x * sin(angle) + heading.y * cos(angle)))
        }
        // A spring that also matches the user's speed, so that it does not trail behind a steady walk.
        let target = SIMD2(head.x, head.z)
        var at = SIMD2(position.x, position.z)
        var rest = elapsed
        while rest > 0 {
            let dt = min(rest, 0.02)
            rest -= dt
            glidingFor += dt
            let w = Self.stiffness * min(1, glidingFor / Self.easeIn)
            velocity += ((target - at) * w * w + (headVelocity - velocity) * 2 * w) * dt
            at += velocity * dt
        }
        position = SIMD3(at.x, position.y + (head.y - position.y) * Self.part(elapsed, of: 0.5), at.y)
        stoodFor = speed < Self.standing ? stoodFor + elapsed : 0
        let turned = turnTo.map { simd_dot($0, heading) > cos(3 * .pi / 180) } ?? true
        if stoodFor > 0.4, turned, simd_distance(target, at) < 0.05, simd_length(velocity) < 0.06 {
            isGliding = false
            velocity = .zero
            turnTo = nil
        }
    }

    /// How much of the way an exponential approach with time constant `of` covers in `elapsed` seconds.
    private static func part(_ elapsed: Float, of time: Float) -> Float { 1 - exp(-elapsed / time) }
}
