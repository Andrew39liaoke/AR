import Foundation
import NursingHomeNavCore
import QuartzCore
import RealityKit
import simd
import SwiftUI
import UIKit

/// 1:1 walking guidance, all in map coordinates under `root`. Same look as VisionArrowDemo (assets shared with it:
/// arrows from Arrow.blend / Arrow6.blend, waypoint marker from the 箭头.usdz design):
/// - glowing floor arrows every 0.65 m along each route segment, shown only for the next ~10 m; they are all
///   straight (stair chevrons around a floor step) — turns are announced only by the turn sign below,
/// - waypoint markers (`RouteWaypointPlanner`, MarkerChevron: three floating V shapes over a glowing floor ring):
///   on every corner, ~2.5 m before / ~1.5 m after it, before steps and every ≤ 6 m on long straights;
///   always turned toward the user. The corner marker carries an upright turn arrow (Arrow6) hovering above it
///   like a junction sign: each time it fades in it starts straight and then bends toward the turn,
/// - on staircases (as in VisionArrowDemo's stair layout) no floor arrows and no beacons: one stair chevron
///   lying flat on every tread and evenly spaced ones on landings (`StairGuidePlanner`),
/// - a destination badge with the destination name,
/// - a calm arrival sequence (two ripples, badge sinks, "已到达" label).
@MainActor
final class NavigationGuideRenderer {
    let root = Entity()

    // Tunables (meters, seconds).
    private let arrowSpacing: Float = 0.65
    private let arrowLift: Float = 0.01
    private let lookAhead: Float = 10
    private let fadeLength: Float = 1.2
    private let behindKeep: Float = 0.3
    private let waypointPlanner = RouteWaypointPlanner()
    private let heightStep: Float = 0.1
    /// Stair chevrons: scale like VisionArrowDemo (≈ 0.22 m, shorter than a tread's depth), shown this far ahead
    /// (dense: about one per 0.3 m, so two flights in view would crowd).
    private let stairChevronScale: Float = 0.72
    private let stairLookAhead: Float = 4
    /// S2: route distance of the last tread the user stepped onto (nil off the stairs / on a landing).
    private var stairPassed: Float?

    private static let goal = UIColor(red: 0.30, green: 0.95, blue: 0.62, alpha: 1)
    private static var registeredSystems = false

    private struct ArrowItem { let entity: Entity; let distance: Float; var onStairs = false }
    private struct MarkerItem { let entity: Entity; let distance: Float; let visibleUntil: Float; let turnCue: Entity?; let position: SIMD3<Float> }

    private var route: ProcessedRoute?
    private var maneuvers: [RouteManeuver] = []
    private var stairPlan: StairGuidePlanner.Plan?
    private var floorHeight: ((SIMD3<Float>) -> Float?)?
    private var heights: [Float] = []
    private var arrows: [ArrowItem] = []
    private var markers: [MarkerItem] = []
    private var destination: Entity?
    private var destinationModel: Entity?
    private var destinationLabel: Entity?
    private var destinationPoint: SIMD3<Float> = .zero
    private var targetName = ""

    private var along: Float = 0
    private var userPosition: SIMD3<Float>?
    private var guideFade: Float = 1
    private var arrivalStart: Date?
    private var ripples: [Entity] = []
    /// "Stand here" ring + disc on the destination during the final approach.
    private var standSpot: Entity?
    private var lastFinalDecimeters: Int?
    private var animationTask: Task<Void, Never>?
    /// The part of the route out of sight at the start, built over the next frames.
    private var waitingParts: [() -> Void] = []
    private var buildTask: Task<Void, Never>?

    private lazy var ringMesh: MeshResource? = try? Self.ringMesh(innerRadius: 0.40, outerRadius: 0.45)

    init() {
        root.name = "NavigationGuide"
        if !Self.registeredSystems {
            Self.registeredSystems = true
            NavCoreBreathingComponent.registerComponent()
            NavCoreBreathingSystem.registerSystem()
            NavTurnCueComponent.registerComponent()
            NavTurnCueSystem.registerSystem()
            NavTurnMorphComponent.registerComponent()
            NavTurnMorphSystem.registerSystem()
        }
        // Models load asynchronously once; rebuild the current route with them when they arrive.
        WayfindingModels.prepare { [weak self] in
            guard let self, let route = self.route else { return }
            self.show(route: route, maneuvers: self.maneuvers, targetName: self.targetName, floorHeight: self.floorHeight,
                      stairPlan: self.stairPlan)
        }
    }

    var isShowingRoute: Bool { route != nil }

    // MARK: - Public API

    /// Shows a (new) route. `floorHeight` returns the walkable floor height under a point (NavMesh) so the
    /// arrows lie on the floor rather than on the coarse path-node heights.
    func show(
        route: ProcessedRoute,
        maneuvers: [RouteManeuver],
        targetName: String,
        floorHeight: ((SIMD3<Float>) -> Float?)?,
        stairPlan: StairGuidePlanner.Plan? = nil
    ) {
        clearRouteEntities()
        cancelArrival()
        removeDestination()
        guard route.rawPoints.count >= 2, let end = route.destination else { return }
        self.route = route
        self.maneuvers = maneuvers
        self.stairPlan = stairPlan
        self.floorHeight = floorHeight
        self.targetName = targetName
        along = 0
        guideFade = 1

        // Floor height table every 10 cm along the route.
        let samples = Int(route.totalLength / heightStep) + 2
        heights = (0..<samples).map { k in
            let p = route.point(atDistance: Float(k) * heightStep) ?? end
            return floorHeight?(p) ?? p.y
        }

        // Only what can be seen now; the rest a few pieces per frame, so that setting off never holds up the picture.
        buildArrows(route: route)
        buildMarkers(route: route)
        build(at: route.totalLength) { [weak self] in
            guard let self else { return }
            installDestination(at: SIMD3(end.x, height(at: route.totalLength), end.z), title: targetName, subtitle: nil)
        }
        buildWaitingParts()
        applyVisibility()
        startAnimating()
    }

    /// S2: chevrons up to this tread are behind the user's feet: kept dimmed for a moment instead of vanishing.
    func updateStairProgress(passedTreadDistance: Float?) {
        stairPassed = passedTreadDistance
    }

    func updateProgress(distanceAlongRoute: Float, userPosition: SIMD3<Float>?, isApproaching: Bool) {
        along = max(0, distanceAlongRoute)
        self.userPosition = userPosition
        applyVisibility()
    }

    /// Last ~2 m: marks the exact spot to stand on (ring ≈ arrival radius, brighter as the user gets closer)
    /// and counts the remaining distance down on the destination label. Pass nil to leave final approach.
    func updateFinalApproach(_ approach: FinalApproach?) {
        guard destination != nil, arrivalStart == nil else { return }
        guard let approach else {
            removeStandSpot()
            if lastFinalDecimeters != nil {
                lastFinalDecimeters = nil
                setDestinationLabel(title: targetName, subtitle: nil)
            }
            return
        }
        if standSpot == nil {
            let spot = Entity()
            spot.name = "NavStandSpot"
            spot.position = destinationPoint + SIMD3(0, arrowLift + 0.002, 0)
            if let mesh = ringMesh {
                spot.addChild(ModelEntity(mesh: mesh, materials: [Self.material(Self.goal, opacity: 1)]))
            }
            let disc = ModelEntity(mesh: .generateCylinder(height: 0.002, radius: 0.40), materials: [Self.material(Self.goal, opacity: 0.22)])
            spot.addChild(disc)
            root.addChild(spot)
            standSpot = spot
        }
        let closeness = simd_clamp(1 - approach.distance / 2, 0, 1)
        standSpot?.components.set(OpacityComponent(opacity: 0.45 + 0.55 * closeness))
        let decimeters = Int((approach.distance * 10).rounded())
        if decimeters != lastFinalDecimeters {
            lastFinalDecimeters = decimeters
            setDestinationLabel(title: targetName, subtitle: String(format: "还有 %.1f 米 · 站到绿圈内", approach.distance))
        }
    }

    /// Calm ~2.5 s arrival sequence; the "已到达" label stays 3 s more, then everything is removed.
    func playArrival() {
        guard destination != nil else { return }
        removeStandSpot()
        lastFinalDecimeters = nil
        arrivalStart = Date()
        setDestinationLabel(title: targetName, subtitle: "已到达")
        for i in 0..<2 {
            guard let mesh = ringMesh else { break }
            let ripple = ModelEntity(mesh: mesh, materials: [Self.material(Self.goal, opacity: 0.8)])
            ripple.position = destinationPoint + SIMD3(0, arrowLift + 0.004 * Float(i + 1), 0)
            ripple.components.set(OpacityComponent(opacity: 0))
            root.addChild(ripple)
            ripples.append(ripple)
        }
        startAnimating()
    }

    func clear() {
        animationTask?.cancel()
        animationTask = nil
        cancelArrival()
        clearRouteEntities()
        removeDestination()
    }

    // MARK: - Layout

    /// Runs `part` now when `distance` along the route is in view (with a margin), else in a later frame.
    private func build(at distance: Float, _ part: @escaping () -> Void) {
        if distance <= along + lookAhead + 2 { part() } else { waitingParts.append(part) }
    }

    private func buildWaitingParts() {
        guard !waitingParts.isEmpty else { return }
        buildTask = Task { [weak self] in
            while true {
                try? await Task.sleep(for: .milliseconds(15))
                guard !Task.isCancelled, let self, !self.waitingParts.isEmpty else { return }
                for part in self.waitingParts.prefix(4) { part() }
                self.waitingParts.removeFirst(min(4, self.waitingParts.count))
            }
        }
    }

    /// Arrows every `arrowSpacing` along each polyline segment (first one half a spacing in), oriented along
    /// the segment. Arrows within 0.8 m of a step are chevrons, all others straight (as in VisionArrowDemo the
    /// turn is shown only by the sign above the corner marker).
    private func buildArrows(route: ProcessedRoute) {
        let steps = maneuvers.filter(\.kind.isStep).map(\.distanceFromStart)
        var placements: [(distance: Float, position: SIMD3<Float>, direction: SIMD3<Float>)] = []
        var segmentStart: Float = 0
        for (a, b) in zip(route.rawPoints, route.rawPoints.dropFirst()) {
            let flat = SIMD3<Float>(b.x - a.x, 0, b.z - a.z)
            let length = simd_length(flat)
            guard length > 1e-3 else { continue }
            let direction = flat / length
            var s = arrowSpacing * 0.5
            while s < length - 0.15 {
                let p = a + (b - a) * (s / length)
                placements.append((segmentStart + s, p, direction))
                s += arrowSpacing
            }
            segmentStart += simd_distance(a, b)
        }

        for placement in placements where !(stairPlan?.covers(placement.distance) ?? false) {
            build(at: placement.distance) { [weak self] in
                guard let self else { return }
                let asset: WayfindingAsset = steps.contains(where: { abs($0 - placement.distance) < 0.8 }) ? .stairs : .straight
                let entity = Entity()
                entity.name = "NavArrow"
                entity.addChild(WayfindingModels.instance(asset) ?? Self.fallbackArrow(asset))
                let y = height(at: placement.distance) + arrowLift
                entity.position = SIMD3(placement.position.x, y, placement.position.z)
                entity.orientation = simd_quatf(angle: atan2(-placement.direction.x, -placement.direction.z), axis: [0, 1, 0])
                entity.components.set(OpacityComponent(opacity: 0))
                entity.isEnabled = false
                root.addChild(entity)
                arrows.append(ArrowItem(entity: entity, distance: placement.distance))
            }
        }

        // Staircases: a chevron flat on each tread / evenly on landings, at the surface's own height.
        for chevron in stairPlan?.chevrons ?? [] {
            build(at: chevron.distanceFromStart) { [weak self] in
                guard let self else { return }
                let entity = Entity()
                entity.name = "NavStairChevron"
                let model = WayfindingModels.instance(.stairs) ?? Self.fallbackArrow(.stairs)
                model.scale *= SIMD3(repeating: stairChevronScale * (chevron.caution ? 1.15 : 1))
                if chevron.caution { Self.tintCaution(model) }
                entity.addChild(model)
                entity.position = chevron.position + SIMD3(0, arrowLift, 0)
                entity.orientation = simd_quatf(angle: atan2(-chevron.direction.x, -chevron.direction.z), axis: [0, 1, 0])
                entity.components.set(OpacityComponent(opacity: 0))
                entity.isEnabled = false
                root.addChild(entity)
                arrows.append(ArrowItem(entity: entity, distance: chevron.distanceFromStart, onStairs: true))
            }
        }
    }

    /// Waypoint beacons from `RouteWaypointPlanner`: before every turn (with the upright turn sign), after every
    /// turn, before steps, and evenly on long straight stretches.
    private func buildMarkers(route: ProcessedRoute) {
        // On stairs only a turn on a landing keeps its beacon (and turn sign), standing on the landing itself;
        // no beacons on the treads (the chevrons there show the way).
        for marker in waypointPlanner.markers(for: route, maneuvers: maneuvers) {
            let landing = marker.turnKind == nil ? nil : stairPlan?.landing(at: marker.distanceFromStart)
            if stairPlan?.covers(marker.distanceFromStart) == true && landing == nil { continue }
            build(at: marker.distanceFromStart) { [weak self] in
                guard let self else { return }
                let y = landing?.y ?? height(at: marker.distanceFromStart)
                let position = SIMD3(marker.position.x, y, marker.position.z)
                let entity = Entity()
                entity.name = "NavWaypoint"
                if let beacon = WayfindingModels.instance(.waypoint) {
                    entity.addChild(beacon)
                    WayfindingModels.playLoopingAnimation(in: beacon)
                } else {
                    entity.addChild(Self.fallbackBeacon(color: .systemYellow))
                }
                var cuePivot: Entity?
                if let kind = marker.turnKind {
                    let asset: WayfindingAsset = kind.isLeftTurn ? .turnLeft : .turnRight
                    let arrow = WayfindingModels.instance(asset) ?? Self.fallbackArrow(asset)
                    // Flat arrows point along −Z; rotating 90° about X makes the tip point up with the face
                    // toward +Z (the user, after `face(toward:)`), so a left turn still bends to the user's left.
                    arrow.orientation = simd_quatf(angle: .pi / 2, axis: [1, 0, 0])
                    arrow.scale = SIMD3(repeating: MarkerStyle.turnCueScale)
                    let pivot = Entity()
                    pivot.name = "NavTurnCue"
                    pivot.position.y = MarkerStyle.turnCueHeight
                    pivot.components.set(NavTurnCueComponent(height: MarkerStyle.turnCueHeight))
                    pivot.components.set(OpacityComponent(opacity: 0))
                    pivot.addChild(arrow)
                    entity.addChild(pivot)
                    cuePivot = pivot
                }
                entity.position = position
                entity.isEnabled = false
                root.addChild(entity)
                markers.append(MarkerItem(
                    entity: entity,
                    distance: marker.distanceFromStart,
                    visibleUntil: marker.visibleUntil,
                    turnCue: cuePivot,
                    position: position
                ))
            }
        }
    }

    /// Window of arrows / markers around the user's progress along the route.
    private func applyVisibility() {
        guard let route else { return }
        let start = along + behindKeep
        let end = min(route.totalLength, along + lookAhead)
        for arrow in arrows {
            let arrowEnd = arrow.onStairs ? min(end, along + stairLookAhead) : end
            if arrow.onStairs, let passed = stairPassed {
                // On the stairs (S2): the treads stepped on stay dimmed a little behind; the rest by the step count.
                let visible = arrow.distance >= along - 1.5 && arrow.distance <= arrowEnd
                arrow.entity.isEnabled = visible
                if visible {
                    let fadeOut = simd_clamp((arrowEnd - arrow.distance) / fadeLength, 0, 1)
                    let opacity: Float = arrow.distance <= passed + 0.01 ? 0.25 : max(0.15, fadeOut)
                    arrow.entity.components.set(OpacityComponent(opacity: opacity * guideFade))
                }
                continue
            }
            let visible = arrow.distance >= start && arrow.distance <= arrowEnd
            arrow.entity.isEnabled = visible
            if visible {
                let fadeIn = simd_clamp((arrow.distance - start) / 0.6, 0, 1)
                let fadeOut = route.totalLength - arrow.distance < 0.5 ? 1 : simd_clamp((arrowEnd - arrow.distance) / fadeLength, 0, 1)
                arrow.entity.components.set(OpacityComponent(opacity: max(0.15, min(fadeIn, fadeOut)) * guideFade))
            }
        }

        // The next two upcoming waypoints, plus passed ones until their `visibleUntil` (a turn beacon stays
        // until the user is past the corner). Only the next turn shows its sign, so two signs of a door jog
        // never stand in view at once.
        let nextTurnIndex = markers.firstIndex { $0.turnCue != nil && along <= $0.visibleUntil }
        var upcoming = 0
        for (index, marker) in markers.enumerated() {
            let ahead = marker.distance - along
            var visible = false
            if ahead <= 0 {
                visible = along <= marker.visibleUntil
            } else if ahead <= lookAhead && upcoming < 2 {
                visible = true
                upcoming += 1
            }
            marker.entity.isEnabled = visible && guideFade > 0
            if visible {
                if var cue = marker.turnCue?.components[NavTurnCueComponent.self] {
                    cue.visible = index == nextTurnIndex && ahead <= 8
                    marker.turnCue?.components.set(cue)
                }
                face(marker.entity, at: marker.position)
            }
        }
        if let destination {
            face(destination, at: destinationPoint)
        }
    }

    /// Yaw-only turn so the beacon / sign front (+Z) faces the user; frozen when the user is very close.
    private func face(_ entity: Entity, at position: SIMD3<Float>) {
        guard let user = userPosition else { return }
        let offset = SIMD3<Float>(user.x - position.x, 0, user.z - position.z)
        guard simd_length(offset) > 0.3 else { return }
        entity.orientation = simd_quatf(angle: atan2(offset.x, offset.z), axis: [0, 1, 0])
    }

    // MARK: - Animation (arrival only; breathing / bobbing run in RealityKit systems)

    private func startAnimating() {
        guard animationTask == nil, arrivalStart != nil else { return }
        animationTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                guard let self else { return }
                if !self.applyArrivalFrame() { break }
                try? await Task.sleep(for: .milliseconds(33))
            }
            if !Task.isCancelled { self?.animationTask = nil }
        }
    }

    /// Returns false when the arrival sequence is finished.
    private func applyArrivalFrame() -> Bool {
        guard let arrivalStart else { return false }
        let t = Float(Date().timeIntervalSince(arrivalStart))
        let newFade = max(0, 1 - t / 0.5)
        if newFade != guideFade {
            guideFade = newFade
            applyVisibility()
        }
        for (i, ripple) in ripples.enumerated() {
            let local = (t - Float(i) * 0.4) / 1.2
            let k = Self.easeOut(simd_clamp(local, 0, 1))
            let r: Float = 1 + 1.45 * k
            ripple.scale = SIMD3(r, 1, r)
            ripple.components.set(OpacityComponent(opacity: local <= 0 ? 0 : 0.8 * (1 - k)))
        }
        let sink = Self.easeInOut(simd_clamp((t - 0.3) / 2.2, 0, 1))
        destinationModel?.scale = SIMD3(repeating: max(0.001, 1 - sink))
        if t > 2.5 {
            clearRouteEntities()
            for ripple in ripples { ripple.removeFromParent() }
            ripples.removeAll()
            destinationModel?.removeFromParent()
            destinationModel = nil
        }
        if t > 5.5 {
            cancelArrival()
            removeDestination()
            return false
        }
        return true
    }

    // MARK: - Entities

    private func installDestination(at point: SIMD3<Float>, title: String, subtitle: String?) {
        destinationPoint = point
        let container = Entity()
        container.name = "NavDestination"
        container.position = point
        let model: Entity
        if let badge = WayfindingModels.instance(.destination) {
            WayfindingModels.playLoopingAnimation(in: badge)
            model = badge
        } else {
            model = Self.fallbackBeacon(color: Self.goal)
        }
        container.addChild(model)
        destinationModel = model

        let label = Entity()
        label.components.set(BillboardComponent())
        label.position = SIMD3(0, 1.35, 0)
        container.addChild(label)
        destinationLabel = label
        setDestinationLabel(title: title, subtitle: subtitle)

        root.addChild(container)
        destination = container
    }

    private func setDestinationLabel(title: String, subtitle: String?) {
        destinationLabel?.components.set(ViewAttachmentComponent(rootView: DestinationLabelView(title: title, subtitle: subtitle)))
    }

    private func removeStandSpot() {
        standSpot?.removeFromParent()
        standSpot = nil
    }

    private func removeDestination() {
        removeStandSpot()
        lastFinalDecimeters = nil
        destination?.removeFromParent()
        destination = nil
        destinationModel = nil
        destinationLabel = nil
    }

    private func height(at distance: Float) -> Float {
        guard !heights.isEmpty else { return 0 }
        let f = max(0, distance / heightStep)
        let i = min(heights.count - 1, Int(f))
        let j = min(heights.count - 1, i + 1)
        let t = f - Float(i)
        return heights[i] + (heights[j] - heights[i]) * min(1, t)
    }

    private func clearRouteEntities() {
        buildTask?.cancel()
        buildTask = nil
        waitingParts.removeAll()
        for arrow in arrows { arrow.entity.removeFromParent() }
        for marker in markers { marker.entity.removeFromParent() }
        arrows.removeAll()
        markers.removeAll()
        route = nil
        heights = []
    }

    private func cancelArrival() {
        arrivalStart = nil
        for ripple in ripples { ripple.removeFromParent() }
        ripples.removeAll()
    }

    // MARK: - Fallback geometry (assets missing / still loading)

    private static func material(_ color: UIColor, opacity: Float) -> UnlitMaterial {
        var material = UnlitMaterial(color: color)
        material.blending = .transparent(opacity: .init(floatLiteral: opacity))
        return material
    }

    /// Three bars forming an arrow pointing along −Z (tilted 45° toward the turn for turn styles).
    private static func fallbackArrow(_ asset: WayfindingAsset) -> Entity {
        let root = Entity()
        let material = UnlitMaterial(color: asset == .stairs ? .systemOrange : .cyan)
        for (size, position, angle) in [
            (SIMD3<Float>(0.025, 0.008, 0.18), SIMD3<Float>(0, 0, 0.015), Float(0)),
            (SIMD3<Float>(0.025, 0.008, 0.11), SIMD3<Float>(-0.038, 0, -0.085), -Float.pi / 4),
            (SIMD3<Float>(0.025, 0.008, 0.11), SIMD3<Float>(0.038, 0, -0.085), Float.pi / 4)
        ] {
            let bar = ModelEntity(mesh: .generateBox(size: size), materials: [material])
            bar.position = position
            bar.orientation = simd_quatf(angle: angle, axis: [0, 1, 0])
            root.addChild(bar)
        }
        let yaw: Float = asset == .turnLeft ? .pi / 4 : (asset == .turnRight ? -.pi / 4 : 0)
        root.orientation = simd_quatf(angle: yaw, axis: [0, 1, 0])
        return root
    }

    /// Amber chevron at an irregular step (S1): base and glow colour of every part.
    private static func tintCaution(_ model: Entity) {
        let amber = UIColor(red: 1.0, green: 0.62, blue: 0.0, alpha: 1)
        for part in WayfindingModels.modelEntities(in: model) {
            guard var component = part.model else { continue }
            component.materials = component.materials.map { material in
                if var pbr = material as? PhysicallyBasedMaterial {
                    pbr.baseColor.tint = amber
                    pbr.emissiveColor = .init(color: amber)
                    return pbr
                }
                if var unlit = material as? UnlitMaterial {
                    unlit.color.tint = amber
                    return unlit
                }
                return material
            }
            part.model = component
        }
    }

    private static func fallbackBeacon(color: UIColor) -> Entity {
        let material = UnlitMaterial(color: color)
        let base = ModelEntity(mesh: .generateCylinder(height: 0.008, radius: 0.07), materials: [material])
        let sphere = ModelEntity(mesh: .generateSphere(radius: 0.045), materials: [material])
        sphere.position.y = 0.045
        base.addChild(sphere)
        return base
    }

    private static func ringMesh(innerRadius: Float, outerRadius: Float, segments: Int = 64) throws -> MeshResource {
        var pts: [SIMD3<Float>] = []
        var idx: [UInt32] = []
        for s in 0...segments {
            let a = Float(s) / Float(segments) * 2 * .pi
            pts.append(SIMD3(cos(a) * innerRadius, 0, sin(a) * innerRadius))
            pts.append(SIMD3(cos(a) * outerRadius, 0, sin(a) * outerRadius))
        }
        for s in 0..<segments {
            let a = UInt32(s * 2)
            idx += [a, a + 2, a + 1, a + 1, a + 2, a + 3]
            idx += [a, a + 1, a + 2, a + 1, a + 3, a + 2]
        }
        var descriptor = MeshDescriptor(name: "NavRing")
        descriptor.positions = MeshBuffers.Positions(pts)
        descriptor.normals = MeshBuffers.Normals(Array(repeating: SIMD3<Float>(0, 1, 0), count: pts.count))
        descriptor.primitives = .triangles(idx)
        return try MeshResource.generate(from: [descriptor])
    }

    private static func easeOut(_ t: Float) -> Float { 1 - (1 - t) * (1 - t) }
    private static func easeInOut(_ t: Float) -> Float { t * t * (3 - 2 * t) }
}

private enum MarkerStyle {
    /// Turn-sign centre height: the waypoint beacon is 0.7 m tall, the enlarged arrow (~0.45 m) hovers above it,
    /// clearly below eye level.
    static let turnCueHeight: Float = 0.95
    static let turnCueScale: Float = 1.5
}

private extension RouteManeuverKind {
    var isLeftTurn: Bool {
        switch self {
        case .slightLeft, .turnLeft, .uTurn: return true
        default: return false
        }
    }
}

// MARK: - Wayfinding assets

/// Navigation models, the same files as VisionArrowDemo (see its Tools/export_arrow_usdz.py and
/// Tools/prepare_marker_usdz.py): straight arrow / stair chevron from Arrow.blend, turn arrows from Arrow6.blend
/// (flat arrow + 3 soft glow layers with a Straight → Bend shape key), waypoint marker MarkerChevron (design
/// 箭头.usdz: three gradient V shapes + three floor ring layers + halo, animation baked in), destination badge.
/// Each is centred on the origin, sits on y = 0, points along −Z and is scaled to its target size.
enum WayfindingAsset: CaseIterable {
    case straight, turnLeft, turnRight, stairs, waypoint, destination

    var resourceName: String {
        switch self {
        case .straight: "ArrowStraight"
        case .turnLeft: "ArrowTurnLeft"
        case .turnRight: "ArrowTurnRight"
        case .stairs: "ArrowStairChevron"
        case .waypoint: "MarkerChevron"
        case .destination: "MarkerDestination"
        }
    }

    /// Arrows: longest horizontal side (m); waypoint / destination markers: height (m).
    /// MarkerChevron is ~1.18 m tall in the design and shown 0.7 m tall (V shapes ≈ 0.37–0.7 m above the floor);
    /// its rings are shrunk a further 0.6× to ≈ 0.53 m (`NavWaypointMarkerSetup.ringScale`).
    /// Turn arrows are straight at rest, so they are sized by their straight shape.
    var targetSize: Float {
        switch self {
        case .straight, .turnLeft, .turnRight, .stairs: 0.3
        case .waypoint: 0.7
        case .destination: 1.0
        }
    }

    /// The straight arrow is widened (shaft and head together); bending turn / chevron shapes would distort them.
    var widthFactor: Float { self == .straight ? 1.3 : 1 }

    /// Arrow plate thickness (m) — the exported plate is only ~0.8 cm after scaling.
    static let arrowThickness: Float = 0.015

    var isMarker: Bool { self == .waypoint || self == .destination }
}

@MainActor
private enum WayfindingModels {
    private static var prototypes: [WayfindingAsset: Entity] = [:]
    private static var loading: Task<Void, Never>?

    /// Loads every model once, then calls `completion`. Missing assets stay nil (fallback geometry is used).
    static func prepare(then completion: @escaping @MainActor () -> Void) {
        let previous = loading
        loading = Task { @MainActor in
            await previous?.value
            for asset in WayfindingAsset.allCases where prototypes[asset] == nil {
                prototypes[asset] = await load(asset)
            }
            completion()
        }
    }

    private static func load(_ asset: WayfindingAsset) async -> Entity? {
        guard let url = Bundle.main.url(forResource: asset.resourceName, withExtension: "usdz"),
              let model = try? await Entity(contentsOf: url) else { return nil }
        if asset == .waypoint { await NavWaypointMarkerSetup.prepare(model) }
        let bounds = model.visualBounds(relativeTo: nil)
        let reference = asset.isMarker ? bounds.extents.y : max(bounds.extents.x * asset.widthFactor, bounds.extents.z)
        guard reference > 0 else { return nil }
        let scale = asset.targetSize / reference
        var scales = SIMD3<Float>(repeating: scale)
        if !asset.isMarker {
            scales.x *= asset.widthFactor
            if bounds.extents.y > 0 { scales.y = WayfindingAsset.arrowThickness / bounds.extents.y }
        }
        model.scale = scales
        model.position = [-bounds.center.x * scales.x, -bounds.min.y * scales.y, -bounds.center.z * scales.z]
        if !asset.isMarker {
            // Only the arrow core (*_Core) breathes in Blender; NavCoreBreathingSystem recreates it.
            for part in modelEntities(in: model) where part.name.contains("Core") {
                part.components.set(NavCoreBreathingComponent())
            }
            // Turn arrows (Arrow6) carry a Bend shape on every mesh; NavTurnMorphSystem drives straight → bent.
            for part in modelEntities(in: model) {
                if part.components[BlendShapeWeightsComponent.self] == nil, let mesh = part.model?.mesh {
                    part.components.set(BlendShapeWeightsComponent(weightsMapping: BlendShapeWeightsMapping(meshResource: mesh)))
                }
                guard let weights = part.components[BlendShapeWeightsComponent.self],
                      weights.weightSet.contains(where: { $0.weightNames.contains(where: { $0.contains(NavTurnMorphSystem.shapeName) }) })
                else { continue }
                part.components.set(NavTurnMorphComponent())
            }
        }
        let wrapper = Entity()
        wrapper.name = asset.resourceName
        wrapper.addChild(model)
        return wrapper
    }

    /// A copy sharing meshes and textures with the prototype.
    static func instance(_ asset: WayfindingAsset) -> Entity? {
        guard let copy = prototypes[asset]?.clone(recursive: true) else { return nil }
        // The turn arrow's 3 soft glow layers lie only 1–2 mm from the main plate; RealityKit's distance sorting
        // makes them flicker, so each copy draws them in a fixed order, outermost first, main arrow last.
        let parts = modelEntities(in: copy)
        if parts.contains(where: { softLayer($0.name) != nil }) {
            let group = ModelSortGroup()
            for part in parts {
                part.components.set(ModelSortGroupComponent(group: group, order: Int32(10 - (softLayer(part.name) ?? 0))))
            }
        }
        return copy
    }

    /// Soft glow layer index: meshes named `…_Soft_N` return N (1 closest to the main arrow, 3 outermost).
    static func softLayer(_ name: String) -> Int? {
        guard let range = name.range(of: "_Soft_") else { return nil }
        return Int(name[range.upperBound...].prefix { $0.isNumber })
    }

    static func modelEntities(in root: Entity) -> [ModelEntity] {
        ((root as? ModelEntity).map { [$0] } ?? []) + root.children.flatMap(modelEntities)
    }

    /// Loops the model's own animation (beacon light column, floating diamond, destination shock wave).
    static func playLoopingAnimation(in root: Entity) {
        var queue = [root]
        while !queue.isEmpty {
            let entity = queue.removeFirst()
            if let animation = entity.availableAnimations.first {
                entity.playAnimation(animation.repeat())
                return
            }
            queue += entity.children
        }
    }
}

/// Arrow core meshes whose emission breathes (`NavCoreBreathingSystem`).
struct NavCoreBreathingComponent: Component {}

/// Recreates the Arrow.blend inner-glow breathing lost in USD export: emission 0.85 ± 0.45, 2.5 s period, all in
/// phase. The exported emissiveColor already includes Blender's current-frame strength 1.295.
struct NavCoreBreathingSystem: System {
    static let query = EntityQuery(where: .has(NavCoreBreathingComponent.self) && .has(ModelComponent.self))
    static let period: Double = 2.5

    static func intensity(at time: Double) -> Float {
        Float((0.85 + 0.448 * sin(2 * Double.pi * time / period)) / 1.295)
    }

    init(scene: RealityKit.Scene) {}

    func update(context: SceneUpdateContext) {
        let value = Self.intensity(at: CACurrentMediaTime())
        for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
            guard var model = entity.components[ModelComponent.self] else { continue }
            model.materials = model.materials.map { material in
                guard var pbr = material as? PhysicallyBasedMaterial else { return material }
                pbr.emissiveIntensity = value
                return pbr
            }
            entity.components.set(model)
        }
    }
}

/// Turn sign above a waypoint beacon: `visible` is set by the layout; the system fades opacity toward it and bobs.
struct NavTurnCueComponent: Component {
    var visible = false
    var opacity: Float = 0
    var height: Float
    /// When the current fade-in started (CACurrentMediaTime): every appearance bends again from straight.
    var morphStart: Double = 0
}

/// 0.3 s fades and a ±3 cm bob with the same 2.5 s rhythm as the arrow-core breathing.
struct NavTurnCueSystem: System {
    static let query = EntityQuery(where: .has(NavTurnCueComponent.self))
    static let fadeDuration: Float = 0.3
    static let bobAmplitude: Float = 0.03

    init(scene: RealityKit.Scene) {}

    func update(context: SceneUpdateContext) {
        let step = Float(context.deltaTime) / Self.fadeDuration
        let bob = Self.bobAmplitude * Float(sin(2 * Double.pi * CACurrentMediaTime() / NavCoreBreathingSystem.period))
        for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
            guard var cue = entity.components[NavTurnCueComponent.self] else { continue }
            let target: Float = cue.visible ? 1 : 0
            if cue.visible && cue.opacity == 0 { cue.morphStart = CACurrentMediaTime() }
            if cue.opacity != target {
                cue.opacity = cue.opacity < target ? min(target, cue.opacity + step) : max(target, cue.opacity - step)
                entity.components.set(cue)
                entity.components.set(OpacityComponent(opacity: cue.opacity))
            }
            entity.position.y = cue.height + bob
        }
    }
}

/// Turn arrow meshes with a Bend shape; `NavTurnMorphSystem` writes their weight every frame.
struct NavTurnMorphComponent: Component {}

/// Recreates the Arrow6.blend shape-key animation (exported with Straight as rest shape, Bend = weight 1), only its
/// first half as in VisionArrowDemo: each time the turn sign fades in it stays straight for frames 1–12 (24 fps),
/// bends toward the turn over frames 12→38 and then stays bent (bending back would read as "go straight").
/// The keys are auto-clamped Béziers, i.e. smoothstep between the two frames.
struct NavTurnMorphSystem: System {
    static let query = EntityQuery(where: .has(NavTurnMorphComponent.self) && .has(BlendShapeWeightsComponent.self))
    static let shapeName = "Bend"
    static let keys: (bendStart: Double, bent: Double) = (11.0 / 24, 37.0 / 24)

    /// Bend `elapsed` seconds after appearing: 0 = straight, 1 = fully bent 90° (kept from then on).
    static func bend(at elapsed: Double) -> Float {
        let u = Float(min(1, max(0, (elapsed - keys.bendStart) / (keys.bent - keys.bendStart))))
        return u * u * (3 - 2 * u)
    }

    init(scene: RealityKit.Scene) {}

    func update(context: SceneUpdateContext) {
        let now = CACurrentMediaTime()
        for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
            guard var component = entity.components[BlendShapeWeightsComponent.self] else { continue }
            var ancestor = entity.parent
            while let current = ancestor, current.components[NavTurnCueComponent.self] == nil { ancestor = current.parent }
            let value = Self.bend(at: now - (ancestor?.components[NavTurnCueComponent.self]?.morphStart ?? 0))
            var weightSet = component.weightSet
            for index in weightSet.indices {
                var data = weightSet[index]
                for (slot, name) in data.weightNames.enumerated() where name.contains(Self.shapeName) {
                    data.weights[data.weights.index(data.weights.startIndex, offsetBy: slot)] = value
                }
                weightSet[index] = data
            }
            component.weightSet = weightSet
            entity.components.set(component)
        }
    }
}

/// Waypoint marker (MarkerChevron.usdz) material fix-ups, same as VisionArrowDemo's `WaypointMarkerSetup`.
/// The animation (V shapes bob ±1.2 cm, ring pulse 1.00–1.03, 4 s loop) is baked in and played by
/// `playLoopingAnimation`. Here only:
/// - the three floor ring layers (dark contrast base, cyan shell, ice-white core) and the halo next to the V shapes
///   are transparent quads. Transparent PBR still reflects specular where fully transparent, which shows as a grey
///   plate on device, so they become unlit, non-tone-mapped materials with the design's texture and tint,
/// - those quads face down, so back-face culling is off (otherwise the ring vanishes when seen from above),
/// - the layers are 1–3 mm apart without depth writes, so one sort group draws them bottom-up in a fixed order.
/// The V shapes themselves (opaque emissive Core, translucent Shell) keep their PBR materials.
@MainActor
private enum NavWaypointMarkerSetup {
    /// Bottom-up draw order. The dark contrast base backs the ring on real floors; to drop it, remove
    /// "MARKER_Ring_Contrast" here and add it to `hiddenLayers`.
    static let planeLayers = ["MARKER_Ring_Contrast", "MARKER_Ring_Shell", "MARKER_Ring_Core", "MARKER_Chevron_Halo_Plane"]
    static let hiddenLayers: [String] = []
    /// The design ring is 1.5 m wide (≈ 0.9 m at 0.7 m marker height), too big on device; 0.6× gives ≈ 0.53 m.
    /// Applied to the ring layer nodes, not MARKER_RingPulse (its baked scale animation would override it).
    static let ringScale: Float = 0.6
    static let ringLayers = ["MARKER_Ring_Contrast", "MARKER_Ring_Shell", "MARKER_Ring_Core"]

    static func prepare(_ root: Entity) async {
        var descriptor = UnlitMaterial.Program.Descriptor()
        descriptor.applyPostProcessToneMap = false
        descriptor.blendMode = .alpha
        let program = await UnlitMaterial.Program(descriptor: descriptor)
        let group = ModelSortGroup()
        for (order, name) in planeLayers.enumerated() {
            guard let entity = root.findEntity(named: name) else { continue }
            for part in WayfindingModels.modelEntities(in: entity) {
                makeUnlit(part, program: program)
                part.components.set(ModelSortGroupComponent(group: group, order: Int32(order)))
            }
        }
        for name in hiddenLayers { root.findEntity(named: name)?.isEnabled = false }
        for name in ringLayers { root.findEntity(named: name)?.scale *= ringScale }
    }

    static func makeUnlit(_ part: ModelEntity, program: UnlitMaterial.Program) {
        guard var model = part.model else { return }
        model.materials = model.materials.map { material in
            guard let pbr = material as? PhysicallyBasedMaterial else { return material }
            var unlit = UnlitMaterial(program: program)
            unlit.writesDepth = false
            unlit.color = .init(tint: pbr.baseColor.tint, texture: pbr.baseColor.texture)
            unlit.blending = pbr.blending
            unlit.opacityThreshold = pbr.opacityThreshold
            unlit.faceCulling = .none
            return unlit
        }
        part.model = model
    }
}

/// Destination name above the badge (and "已到达" after arrival).
private struct DestinationLabelView: View {
    let title: String
    let subtitle: String?

    var body: some View {
        VStack(spacing: 4) {
            if let subtitle {
                Text("✓ \(subtitle)")
                    .font(.system(size: 30, weight: .semibold))
                    .foregroundStyle(.green)
            }
            Text(title)
                .font(.system(size: 40, weight: .bold))
        }
        .padding(.horizontal, 28)
        .padding(.vertical, 14)
        .glassBackgroundEffect()
    }
}
