import Foundation
import NursingHomeNavCore
import QuartzCore
import RealityKit
import simd
import SwiftUI
import UIKit

/// "小导": a small floating robot that walks the route ~2 m ahead of the user, in map coordinates under `root`.
/// - leads along the route at the user's pace, never more than ~3 m ahead; stops and waves when the user falls
///   behind or leaves the route,
/// - pauses at each turn / step and points the way until the user is close,
/// - turns toward and introduces POIs the route passes (name + POI note, or a default line per category),
/// - speaks every navigation prompt in its own words with a speech bubble above its head,
/// - celebrates at the destination, then fades out.
///
/// Logic runs on the coordinator's ~10 Hz navigation tick; `CompanionMotionSystem` smooths motion every frame.
/// The robot is built from primitives (no asset needed); its front faces −Z like the arrows.
@MainActor
final class NavigationCompanion {
    let root = Entity()

    /// Speaks a line (wired to `NavigationVoice`). The companion shows the same text in its bubble.
    var speak: ((String, SpeechPriority) -> Void)?

    var isEnabled = true {
        didSet {
            guard isEnabled != oldValue else { return }
            if !isEnabled { clear() }
        }
    }

    // Tunables (meters, seconds).
    private let lead: Float = 1.8
    private let maxAheadOfUser: Float = 3.2
    private let speed: Float = 1.3
    private let cornerRelease: Float = 1.0
    private let poiRadius: Float = 3.5
    private let endSideOffset: Float = 0.7
    nonisolated static let hoverHeight: Float = 0.95

    private struct PassingPOI {
        let name: String
        let line: String
        let distance: Float
        let position: SIMD3<Float>
        let side: Int // -1 left, +1 right
        var spoken = false
    }

    private var robot: Entity?
    private var bubble: Entity?
    private var bubbleGeneration = 0

    private var route: ProcessedRoute?
    private var maneuvers: [RouteManeuver] = []
    /// Route stretches over stairs: the robot does not walk there (it would stand on the treads and hide the
    /// chevrons); it waits at the foot, then reappears just past the top once the user has climbed them.
    private var stairStretches: [ClosedRange<Float>] = []
    private var hiddenForStairs = false
    private var floorHeight: ((SIMD3<Float>) -> Float?)?
    private var targetName = ""
    private var passing: [PassingPOI] = []

    private var s: Float = 0
    private var lastTick: TimeInterval?
    private var speechBusyUntil: TimeInterval = 0
    private var waitingSince: TimeInterval?
    private var lastWaitPrompt: TimeInterval = -100
    private var gesture: (until: TimeInterval, toward: SIMD3<Float>, side: Int)?
    private var arrived = false
    private var removeTask: Task<Void, Never>?

    private static var registered = false

    init() {
        root.name = "NavigationCompanion"
        if !Self.registered {
            Self.registered = true
            CompanionMotionComponent.registerComponent()
            CompanionMotionSystem.registerSystem()
        }
    }

    var isActive: Bool { isEnabled && robot != nil }

    /// The robot, built once: making its meshes and materials again at every start held up the picture.
    private static let model = makeRobot()

    /// Builds the robot while a map is loading, so that setting off does not have to.
    static func prepare() { _ = model }

    // MARK: - Lifecycle

    func start(
        route: ProcessedRoute,
        maneuvers: [RouteManeuver],
        targetName: String,
        targetID: UUID,
        pois: [NamedPOI],
        floorHeight: ((SIMD3<Float>) -> Float?)?
    ) {
        guard isEnabled else { return }
        clear()
        self.targetName = targetName
        self.floorHeight = floorHeight
        setRoute(route, maneuvers: maneuvers)
        passing = Self.passingPOIs(pois.filter { $0.id != targetID }, along: route)
        s = min(1.2, route.totalLength * 0.5)
        arrived = false

        let robot = Self.model.clone(recursive: true)
        let start = position(at: s)
        robot.position = start
        let yaw = Self.yaw(of: route.horizontalDirection(atDistance: s) ?? [0, 0, -1])
        robot.components.set(CompanionMotionComponent(targetPosition: start, targetYaw: yaw, yaw: yaw, mood: .waving))
        robot.components.set(OpacityComponent(opacity: 0))
        root.addChild(robot)
        self.robot = robot

        let bubble = Entity()
        bubble.name = "CompanionBubble"
        bubble.components.set(BillboardComponent())
        bubble.position = [0, Self.hoverHeight + 0.5, 0]
        bubble.isEnabled = false
        robot.addChild(bubble)
        self.bubble = bubble
    }

    /// New route after a reroute: keep the robot where it is and continue from its nearest point on the new route.
    func replaceRoute(_ route: ProcessedRoute, maneuvers: [RouteManeuver]) {
        guard let robot else { return }
        setRoute(route, maneuvers: maneuvers)
        let here = robot.components[CompanionMotionComponent.self]?.targetPosition ?? robot.position
        s = Self.project(here, onto: route).distance
        let spoken = Set(passing.filter(\.spoken).map(\.name))
        passing = passing.map { poi in
            var p = poi
            if let fresh = Self.projectPOI(name: poi.name, line: poi.line, position: poi.position, along: route, radius: poiRadius) {
                p = fresh
            }
            p.spoken = spoken.contains(poi.name)
            return p
        }
    }

    func clear() {
        removeTask?.cancel()
        removeTask = nil
        robot?.removeFromParent()
        robot = nil
        bubble = nil
        route = nil
        maneuvers = []
        passing = []
        lastTick = nil
        waitingSince = nil
        gesture = nil
        arrived = false
        speechBusyUntil = 0
    }

    // MARK: - Speech

    /// Speaks `text` and shows it in the bubble. Navigation prompts go through here so they never overlap the
    /// companion's own lines.
    func say(_ text: String, priority: SpeechPriority = .guidance, now: TimeInterval = ProcessInfo.processInfo.systemUptime) {
        speak?(text, priority)
        let duration = 0.6 + Double(text.count) * 0.27
        speechBusyUntil = now + duration
        showBubble(text, for: duration + 2)
        setMood(.talking, for: duration)
    }

    /// The companion's wording for a navigation announcement (nil = use the session's text).
    func phrase(for announcement: NavigationAnnouncement) -> String? {
        switch announcement {
        case .maneuver(let kind):
            switch kind {
            case .stepUp: return "前面有台阶向上，慢一点，小心脚下"
            case .stepDown: return "前面有台阶向下，慢一点，小心脚下"
            case .stairsUp: return "前面要上楼梯了，扶好扶手，我们慢慢走"
            case .stairsDown: return "前面要下楼梯了，扶好扶手，我们慢慢走"
            case .uTurn: return "我们要掉头了，跟着我"
            default: return "前面\(kind.actionText)，跟着我走"
            }
        case .turnThenStairs(let turn, let stairs): return "前面\(turn.actionText)，然后\(stairs.actionText)，扶好扶手"
        case .landingTurn(let kind):
            return kind == .uTurn ? "到平台后转过身，扶好扶手继续走" : "到平台后\(kind.actionText)，扶好扶手"
        case .approaching: return "快到了，就在前面"
        case .finalApproach: return nil
        case .arrived: return "到啦，这里就是\(targetName)"
        }
    }

    func greeting(remainingMeters: Float) -> String {
        "你好，我是小导。我带你去\(targetName)，大约\(max(1, Int(remainingMeters.rounded())))米，跟我来吧"
    }

    private func showBubble(_ text: String, for seconds: Double) {
        guard let bubble else { return }
        bubbleGeneration += 1
        let generation = bubbleGeneration
        bubble.components.set(ViewAttachmentComponent(rootView: CompanionBubbleView(text: text)))
        bubble.isEnabled = true
        Task { @MainActor [weak self] in
            try? await Task.sleep(for: .seconds(seconds))
            guard let self, self.bubbleGeneration == generation else { return }
            self.bubble?.isEnabled = false
        }
    }

    // MARK: - Per-tick behaviour (~10 Hz)

    func update(_ update: NavigationUpdate, userFeet: SIMD3<Float>, now: TimeInterval) {
        guard isEnabled, let robot, let route, !arrived else { return }
        let dt = Float(min(0.3, max(0, now - (lastTick ?? now))))
        lastTick = now
        let userS = update.distanceAlongRoute
        let total = route.totalLength

        // Stairs: hide while the user is on them and wait just past the far end.
        if let stretch = stairStretches.first(where: { userS < $0.upperBound - 0.3 && min(total, userS + lead) > $0.lowerBound - 0.6 }) {
            if userS >= stretch.lowerBound - 1.5 {
                if !hiddenForStairs {
                    hiddenForStairs = true
                    robot.isEnabled = false
                }
                s = min(total, stretch.upperBound + 0.6)
                return
            }
        } else if hiddenForStairs {
            hiddenForStairs = false
            let back = position(at: s)
            robot.position = back
            if var motion = robot.components[CompanionMotionComponent.self] {
                motion.targetPosition = back
                robot.components.set(motion)
            }
            robot.isEnabled = true
        }

        // Where the robot wants to be along the route (not onto stairs ahead: it waits at their foot).
        var desired = min(total, userS + lead)
        if let stretch = stairStretches.first(where: { userS < $0.lowerBound && desired > $0.lowerBound - 0.6 }) {
            desired = min(desired, max(s, stretch.lowerBound - 0.6))
        }
        var heldCorner: RouteManeuver?
        if let corner = maneuvers.first(where: { $0.distanceFromStart > s - 0.05 && $0.distanceFromStart < desired }),
           userS < corner.distanceFromStart - cornerRelease {
            desired = corner.distanceFromStart
            heldCorner = corner
        }
        let robotPoint = position(at: s)
        let gap = simd_length(SIMD2(robotPoint.x - userFeet.x, robotPoint.z - userFeet.z))
        let userLost = update.lateralDistanceFromRoute > 1.0 || gap > maxAheadOfUser
        if userLost { desired = min(desired, s) }
        // Don't walk back for small hesitations; only when the user went clearly back along the route.
        if desired < s && s - userS < 4 { desired = s }

        let step = speed * dt
        s += simd_clamp(desired - s, -step, step)
        s = simd_clamp(s, 0, total)

        // Waiting for a user who fell behind.
        if userLost {
            if waitingSince == nil { waitingSince = now }
            if let since = waitingSince, now - since > 4, now - lastWaitPrompt > 20, now > speechBusyUntil {
                lastWaitPrompt = now
                say(update.lateralDistanceFromRoute > 1.0 ? "我在这儿，往我这边走" : "别着急，我在这儿等你", priority: .info, now: now)
            }
        } else {
            waitingSince = nil
        }

        // Introduce places the route passes, when nothing else is being said.
        if !userLost, now > speechBusyUntil, (update.distanceToNextManeuver ?? .infinity) > 3,
           let index = passing.firstIndex(where: { !$0.spoken && userS >= $0.distance - 2.0 && userS <= $0.distance + 1.0 }) {
            passing[index].spoken = true
            let poi = passing[index]
            say("\(poi.side < 0 ? "左" : "右")手边是\(poi.name)。\(poi.line)", priority: .info, now: now)
            gesture = (now + 3.0, poi.position, poi.side)
        }
        // Drop POIs the user has passed without hearing (e.g. a turn prompt took the slot).
        for i in passing.indices where !passing[i].spoken && userS > passing[i].distance + 1.0 {
            passing[i].spoken = true
        }

        // Pose and mood.
        var target = position(at: s)
        let endBlend = simd_clamp((s - (total - 1.0)) / 1.0, 0, 1)
        if endBlend > 0, let dir = route.horizontalDirection(atDistance: total) {
            target += Self.right(of: dir) * endSideOffset * endBlend
        }
        let travel = route.horizontalDirection(atDistance: s) ?? [0, 0, -1]
        let toUser = SIMD3<Float>(userFeet.x - target.x, 0, userFeet.z - target.z)
        var yaw = Self.yaw(of: travel)
        var mood: CompanionMood = desired - s > 0.05 ? .walking : .idle
        var side = 0

        if let gesture, now < gesture.until {
            yaw = Self.yaw(of: SIMD3(gesture.toward.x - target.x, 0, gesture.toward.z - target.z))
            mood = .pointing
            side = gesture.side
        } else if let corner = heldCorner, abs(s - corner.distanceFromStart) < 0.3 {
            yaw = Self.yaw(of: corner.outgoingDirection)
            mood = .pointing
            side = corner.kind.turnSide
        } else if (waitingSince.map { now - $0 > 1.5 } ?? false) || (endBlend >= 1 && simd_length(toUser) > 0.3) {
            yaw = Self.yaw(of: toUser)
            mood = .waving
        } else if mood == .idle, simd_length(toUser) > 0.3 {
            yaw = Self.yaw(of: toUser)
        }

        guard var motion = robot.components[CompanionMotionComponent.self] else { return }
        motion.targetPosition = target
        motion.targetYaw = yaw
        motion.pointSide = side
        if motion.mood != .talking || now > speechBusyUntil || mood == .pointing {
            if motion.mood != mood { motion.moodStart = CACurrentMediaTime() }
            motion.mood = mood
        }
        robot.components.set(motion)
    }

    /// Celebrates at the destination, faces the user, then fades out.
    func arrive(userFeet: SIMD3<Float>?) {
        guard let robot, !arrived else { return }
        arrived = true
        if var motion = robot.components[CompanionMotionComponent.self] {
            if let userFeet {
                motion.targetYaw = Self.yaw(of: SIMD3(userFeet.x - motion.targetPosition.x, 0, userFeet.z - motion.targetPosition.z))
            }
            motion.mood = .celebrating
            motion.moodStart = CACurrentMediaTime()
            robot.components.set(motion)
        }
        removeTask = Task { @MainActor [weak self] in
            try? await Task.sleep(for: .seconds(2.6))
            guard let self, !Task.isCancelled else { return }
            self.setMood(.waving, for: nil)
            try? await Task.sleep(for: .seconds(4))
            guard !Task.isCancelled else { return }
            if var motion = self.robot?.components[CompanionMotionComponent.self] {
                motion.fadeOut = true
                self.robot?.components.set(motion)
            }
            try? await Task.sleep(for: .seconds(1))
            guard !Task.isCancelled else { return }
            self.clear()
        }
    }

    private func setMood(_ mood: CompanionMood, for seconds: Double?) {
        guard let robot, var motion = robot.components[CompanionMotionComponent.self] else { return }
        guard motion.mood != .celebrating || mood == .waving else { return }
        if motion.mood != mood { motion.moodStart = CACurrentMediaTime() }
        motion.mood = mood
        robot.components.set(motion)
    }

    // MARK: - Geometry helpers

    private func setRoute(_ route: ProcessedRoute, maneuvers: [RouteManeuver]) {
        self.route = route
        self.maneuvers = maneuvers
        stairStretches = RouteManeuverBuilder().staircases(route.rawPoints).map { max(0, $0.start - 0.4)...($0.end + 0.4) }
        if hiddenForStairs {
            hiddenForStairs = false
            robot?.isEnabled = true
        }
        lastTick = nil
    }

    /// Floor point at `distance` along the route (the robot entity sits on the floor; it hovers inside).
    private func position(at distance: Float) -> SIMD3<Float> {
        guard let route, let p = route.point(atDistance: distance) else { return .zero }
        return SIMD3(p.x, floorHeight?(p) ?? p.y, p.z)
    }

    static func yaw(of direction: SIMD3<Float>) -> Float {
        guard simd_length(SIMD2(direction.x, direction.z)) > 1e-4 else { return 0 }
        return atan2(-direction.x, -direction.z)
    }

    static func right(of direction: SIMD3<Float>) -> SIMD3<Float> {
        SIMD3(-direction.z, 0, direction.x)
    }

    /// Distance along the route of the polyline point closest to `point` (horizontal), and that horizontal distance.
    static func project(_ point: SIMD3<Float>, onto route: ProcessedRoute) -> (distance: Float, lateral: Float, on: SIMD3<Float>) {
        var best: (Float, Float, SIMD3<Float>) = (0, .infinity, route.rawPoints.first ?? point)
        var start: Float = 0
        for (a, b) in zip(route.rawPoints, route.rawPoints.dropFirst()) {
            let ab = SIMD2(b.x - a.x, b.z - a.z)
            let ap = SIMD2(point.x - a.x, point.z - a.z)
            let len2 = simd_length_squared(ab)
            let t = len2 > 1e-8 ? simd_clamp(simd_dot(ap, ab) / len2, 0, 1) : 0
            let lateral = simd_length(ap - ab * t)
            let segment = simd_distance(a, b)
            if lateral < best.1 { best = (start + segment * t, lateral, a + (b - a) * t) }
            start += segment
        }
        return best
    }

    private static func passingPOIs(_ pois: [NamedPOI], along route: ProcessedRoute) -> [PassingPOI] {
        pois.compactMap { poi in
            guard poi.category != .corridor else { return nil }
            return projectPOI(name: poi.name, line: line(for: poi), position: poi.positionInMap, along: route, radius: 3.5)
        }
        .sorted { $0.distance < $1.distance }
    }

    private static func projectPOI(name: String, line: String, position: SIMD3<Float>, along route: ProcessedRoute, radius: Float) -> PassingPOI? {
        let hit = project(position, onto: route)
        guard hit.lateral <= radius, abs(position.y - hit.on.y) < 2.0,
              hit.distance > 1.0, hit.distance < route.totalLength - 2.0,
              let dir = route.horizontalDirection(atDistance: hit.distance) else { return nil }
        let side = simd_dot(position - hit.on, right(of: dir)) > 0 ? 1 : -1
        return PassingPOI(name: name, line: line, distance: hit.distance, position: position, side: side)
    }

    /// The POI note if there is one, else a short default line for the category.
    private static func line(for poi: NamedPOI) -> String {
        let note = poi.note.trimmingCharacters(in: .whitespacesAndNewlines)
        if !note.isEmpty { return note }
        switch poi.category {
        case .room: return "这是住户的房间。"
        case .nurseStation: return "有需要可以找这里的护士帮忙。"
        case .activityRoom: return "平时大家在这里一起活动。"
        case .dining: return "吃饭就在这里。"
        case .restroom: return "需要的话可以来这里。"
        case .entrance: return "这里是出入口。"
        case .corridor, .custom: return ""
        }
    }

    // MARK: - Robot model

    /// Floor-level root (glow ring on the floor) with a hovering body: white rounded body and head, dark visor
    /// with two cyan eyes, antenna with a glowing tip, two small arms. ~0.55 m tall, hovering ~1 m up so it stays
    /// in view about 2 m ahead.
    private static func makeRobot() -> Entity {
        let root = Entity()
        root.name = "CompanionRobot"

        let white = SimpleMaterial(color: UIColor(white: 0.96, alpha: 1), roughness: 0.25, isMetallic: false)
        let visorMaterial = SimpleMaterial(color: UIColor(red: 0.06, green: 0.08, blue: 0.14, alpha: 1), roughness: 0.1, isMetallic: true)
        let glow = UnlitMaterial(color: UIColor(red: 0.35, green: 0.92, blue: 1.0, alpha: 1))
        var shadowMaterial = UnlitMaterial(color: UIColor(red: 0.35, green: 0.92, blue: 1.0, alpha: 1))
        shadowMaterial.blending = .transparent(opacity: 0.28)

        let shadow = ModelEntity(mesh: .generateCylinder(height: 0.002, radius: 0.17), materials: [shadowMaterial])
        shadow.name = "shadow"
        shadow.position.y = 0.012
        root.addChild(shadow)

        let hover = Entity()
        hover.name = "hover"
        hover.position.y = hoverHeight
        root.addChild(hover)

        let body = ModelEntity(mesh: .generateSphere(radius: 0.13), materials: [white])
        body.scale = [1, 1.12, 0.95]
        hover.addChild(body)

        let chest = ModelEntity(mesh: .generateSphere(radius: 0.022), materials: [glow])
        chest.name = "chest"
        chest.position = [0, 0.01, -0.122]
        chest.scale = [1, 1, 0.4]
        hover.addChild(chest)

        let headPivot = Entity()
        headPivot.name = "head"
        headPivot.position.y = 0.215
        hover.addChild(headPivot)

        let head = ModelEntity(mesh: .generateSphere(radius: 0.11), materials: [white])
        head.scale = [1.18, 0.92, 1]
        headPivot.addChild(head)

        let visor = ModelEntity(mesh: .generateSphere(radius: 0.1), materials: [visorMaterial])
        visor.position = [0, 0, -0.045]
        visor.scale = [1.0, 0.62, 0.68]
        headPivot.addChild(visor)

        for x: Float in [-0.036, 0.036] {
            let eye = ModelEntity(mesh: .generateSphere(radius: 0.017), materials: [glow])
            eye.name = "eye"
            eye.position = [x, 0.004, -0.11]
            eye.scale = [1, 1.35, 0.45]
            headPivot.addChild(eye)
        }

        let stalk = ModelEntity(mesh: .generateCylinder(height: 0.075, radius: 0.006), materials: [white])
        stalk.position.y = 0.125
        headPivot.addChild(stalk)
        let tip = ModelEntity(mesh: .generateSphere(radius: 0.02), materials: [glow])
        tip.name = "tip"
        tip.position.y = 0.17
        headPivot.addChild(tip)

        for (name, x) in [("armL", Float(-0.135)), ("armR", Float(0.135))] {
            let pivot = Entity()
            pivot.name = name
            pivot.position = [x, 0.04, 0]
            let arm = ModelEntity(mesh: .generateBox(size: [0.042, 0.13, 0.042], cornerRadius: 0.021), materials: [white])
            arm.position.y = -0.06
            pivot.addChild(arm)
            let hand = ModelEntity(mesh: .generateSphere(radius: 0.016), materials: [glow])
            hand.position.y = -0.13
            pivot.addChild(hand)
            hover.addChild(pivot)
        }
        return root
    }
}

private extension RouteManeuverKind {
    /// -1 left, +1 right, 0 none.
    var turnSide: Int {
        switch self {
        case .slightLeft, .turnLeft, .uTurn: return -1
        case .slightRight, .turnRight: return 1
        case .stepUp, .stepDown, .stairsUp, .stairsDown: return 0
        }
    }
}

// MARK: - Per-frame motion

enum CompanionMood: Equatable {
    case idle, walking, waving, pointing, talking, celebrating
}

struct CompanionMotionComponent: Component {
    var targetPosition: SIMD3<Float>
    var targetYaw: Float
    var yaw: Float
    var mood: CompanionMood
    var moodStart: Double = CACurrentMediaTime()
    /// Arm used for pointing: -1 left, +1 right, 0 right by default.
    var pointSide: Int = 0
    var opacity: Float = 0
    var fadeOut = false
    var speed: Float = 0
    var nextBlink: Double = CACurrentMediaTime() + 2
}

/// Smooths position / heading toward the 10 Hz targets and animates hover, lean, arms, blinking and the antenna.
struct CompanionMotionSystem: System {
    static let query = EntityQuery(where: .has(CompanionMotionComponent.self))

    init(scene: RealityKit.Scene) {}

    func update(context: SceneUpdateContext) {
        let dt = Float(min(0.1, context.deltaTime))
        guard dt > 0 else { return }
        let now = CACurrentMediaTime()
        for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
            guard var m = entity.components[CompanionMotionComponent.self] else { continue }
            let t = Float(now - m.moodStart)

            // Position and heading.
            let before = entity.position
            entity.position += (m.targetPosition - before) * (1 - exp(-dt / 0.2))
            let moved = simd_length(SIMD2(entity.position.x - before.x, entity.position.z - before.z)) / dt
            m.speed += (moved - m.speed) * (1 - exp(-dt / 0.3))
            var delta = m.targetYaw - m.yaw
            delta = atan2(sin(delta), cos(delta))
            m.yaw += delta * (1 - exp(-dt / 0.25))
            var spin: Float = 0
            if m.mood == .celebrating, t < 1.6 { spin = 2 * .pi * Self.smooth(t / 1.6) }
            entity.orientation = simd_quatf(angle: m.yaw + spin, axis: [0, 1, 0])

            // Fade.
            let targetOpacity: Float = m.fadeOut ? 0 : 1
            m.opacity += (targetOpacity - m.opacity) * (1 - exp(-dt / 0.25))
            entity.components.set(OpacityComponent(opacity: m.opacity))

            // Hover bob, celebration hops, lean into motion.
            if let hover = entity.findEntity(named: "hover") {
                var y = NavigationCompanion.hoverHeight + 0.03 * Float(sin(2 * Double.pi * now / 2.2))
                if m.mood == .celebrating, t < 2.4 { y += 0.12 * abs(sin(Float.pi * t / 0.6)) }
                hover.position.y = y
                let lean = -min(0.18, m.speed * 0.13)
                hover.orientation = simd_quatf(angle: lean, axis: [1, 0, 0])
            }

            // Arms.
            let swing = Float(sin(2 * Double.pi * now / 0.9)) * min(0.35, m.speed * 0.3)
            var left = simd_quatf(angle: swing, axis: [1, 0, 0])
            var right = simd_quatf(angle: -swing, axis: [1, 0, 0])
            let wave = Float(sin(2 * Double.pi * now / 0.7)) * 0.35
            switch m.mood {
            case .waving:
                right = simd_quatf(angle: 2.5 + wave, axis: [0, 0, 1])
            case .pointing:
                let raise = simd_quatf(angle: 1.55 * Self.smooth(min(1, t / 0.35)), axis: [1, 0, 0])
                if m.pointSide < 0 { left = raise } else { right = raise }
            case .talking:
                right = simd_quatf(angle: 0.35 + 0.15 * Float(sin(2 * Double.pi * now / 1.1)), axis: [0, 0, 1])
            case .celebrating:
                left = simd_quatf(angle: -2.6 - wave, axis: [0, 0, 1])
                right = simd_quatf(angle: 2.6 + wave, axis: [0, 0, 1])
            case .idle, .walking:
                break
            }
            Self.blend(entity.findEntity(named: "armL"), toward: left, dt: dt)
            Self.blend(entity.findEntity(named: "armR"), toward: right, dt: dt)

            // Head: small nod while talking.
            if let head = entity.findEntity(named: "head") {
                let nod: Float = m.mood == .talking ? 0.07 * Float(sin(2 * Double.pi * now / 0.5)) : 0
                head.orientation = simd_quatf(angle: nod, axis: [1, 0, 0])
            }

            // Blink every few seconds; antenna tip pulses (faster while talking).
            if now > m.nextBlink + 0.13 { m.nextBlink = now + 2.5 + Double.random(in: 0...2.5) }
            let eyeY: Float = now >= m.nextBlink ? 0.12 : 1.35
            if let head = entity.findEntity(named: "head") {
                for child in head.children where child.name == "eye" { child.scale.y = eyeY }
            }
            let pulsePeriod = m.mood == .talking ? 0.35 : 1.6
            let pulse = 1 + 0.25 * Float(sin(2 * Double.pi * now / pulsePeriod))
            entity.findEntity(named: "tip")?.scale = SIMD3(repeating: pulse)
            entity.findEntity(named: "chest")?.scale = SIMD3(pulse, pulse, 0.4)

            entity.components.set(m)
        }
    }

    private static func blend(_ entity: Entity?, toward target: simd_quatf, dt: Float) {
        guard let entity else { return }
        entity.orientation = simd_slerp(entity.orientation, target, 1 - exp(-dt / 0.12))
    }

    private static func smooth(_ x: Float) -> Float {
        let u = simd_clamp(x, 0, 1)
        return u * u * (3 - 2 * u)
    }
}

/// Speech bubble above the robot.
private struct CompanionBubbleView: View {
    let text: String

    var body: some View {
        HStack(alignment: .top, spacing: 10) {
            Image(systemName: "waveform")
                .font(.system(size: 24, weight: .semibold))
                .foregroundStyle(.cyan)
            Text(text)
                .font(.system(size: 28, weight: .semibold))
                .multilineTextAlignment(.leading)
                .fixedSize(horizontal: false, vertical: true)
        }
        .frame(maxWidth: 520, alignment: .leading)
        .padding(.horizontal, 24)
        .padding(.vertical, 14)
        .glassBackgroundEffect()
    }
}
