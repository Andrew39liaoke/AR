#if targetEnvironment(simulator)
import simd

struct SimulatorStairCue {
    let message: String
    let point: SIMD3<Float>
}

@MainActor
extension SimulatorTrackingService {
    func stairLayout(_ flat: NavigationLayout, current: SegmentScope, next: SegmentScope?,
                     device: SIMD3<Float>, clearance: Float, navigating: Bool, rejoinDistance: Float?,
                     configuration: NavigationConfiguration) -> NavigationLayout {
        let n = configuration.lookAhead
        let distance = min(max(segmentProjection(device, current.a, current.b).distance, 0), current.length)
        let remaining = max(0, n - (current.length - distance))
        let windows: [(SegmentScope, ClosedRange<Float>)]
        if let rejoinDistance {
            windows = [(current, max(0, rejoinDistance - 1)...min(current.length, rejoinDistance + 1.5))]
        } else if let next, remaining > 0 {
            windows = [(current, distance...min(current.length, distance + n)), (next, 0...min(next.length, remaining))]
        } else {
            windows = [(current, distance...min(current.length, distance + n))]
        }

        var result = flat
        var changed = false
        for (segment, interval) in windows {
            guard let run = scene.stairRun(for: segment) else { continue }
            changed = true
            let first = max(0, Int(ceil((interval.lowerBound - configuration.arrowOffset) / configuration.arrowSpacing)))
            let last = min(configuration.lastArrowIndex(length: segment.length),
                           Int(floor((interval.upperBound - configuration.arrowOffset) / configuration.arrowSpacing)))
            result.statistics.candidate -= max(0, last - first + 1)
            result.placements.removeAll { $0.segment == segment.index }

            let direction = SIMD3<Float>(0, 0, segment.b.z > segment.a.z ? 1 : -1)
            for step in 0..<SimulatedIndoorScene.stepCount {
                let center = run.center(of: step)
                let projection = segmentProjection(center, segment.a, segment.b)
                guard interval.contains(projection.distance) else { continue }
                result.statistics.candidate += 1
                guard let patch = visiblePatches.first(where: { $0.runID == run.id && $0.step == step }) else { continue }
                let tread = patch.treadCenter
                let match = GroundMatch(height: tread.y, source: .detected)
                result.placements.append(ArrowPlacement(id: "\(segment.startID)-\(segment.endID)-tread-\(step)",
                    segment: segment.index, position: tread + [0, clearance, 0], direction: direction,
                    isActive: navigating && current.index == segment.index, ground: match, scale: 0.72,
                    style: .stairs))
            }
        }
        guard changed else { return flat }
        let sources = result.placements.map(\.ground.source)
        result.statistics.placed = sources.count
        result.statistics.visible = sources.count
        result.statistics.fallback = sources.filter { $0 == .fallback }.count
        result.statistics.bridged = sources.filter { $0 == .bridged }.count
        result.statistics.extended = sources.filter { $0 == .extended }.count
        result.statistics.edge = sources.filter { $0 == .edge }.count
        result.statistics.coverage = result.statistics.candidate == 0 ? "noCandidates" :
            (sources.isEmpty ? "unavailable" : (result.statistics.missing == 0 ? "complete" : "partial"))
        return result
    }

    func stairCue(for route: RouteModel) -> SimulatorStairCue? {
        guard route.phase == .navigating, !route.isOffRoute, route.navigationBlockReason == .none,
              let active = route.segment(at: route.targetIndex), let position = route.currentPosition else { return nil }
        if let run = scene.stairRun(for: active) {
            let ascent = active.b.y > active.a.y
            if !visiblePatches.contains(where: { $0.runID == run.id }) {
                let message = ascent ? "楼梯平台 · 低头查看踏面" : "下行楼梯 · 低头查看踏面"
                return SimulatorStairCue(message: message, point: active.b)
            }
            if let next = route.segment(at: active.index + 1), abs(next.b.x - next.a.x) > 0.5,
               abs(next.b.y - next.a.y) < 0.16, horizontalDistance(position, active.b) < 1.5 {
                let turnRight = (next.b.x - next.a.x) * (active.a.z - active.b.z) > 0
                return SimulatorStairCue(message: turnRight ? "到平台后右转" : "到平台后左转", point: active.b)
            }
            return SimulatorStairCue(message: ascent ? "沿踏面上楼" : "沿踏面下楼", point: active.b)
        }
        if let next = route.segment(at: active.index + 1), scene.stairRun(for: next) != nil,
           horizontalDistance(position, active.b) < 2 {
            let isLandingTurn = route.segment(at: active.index - 1).flatMap(scene.stairRun(for:)) != nil
            let message = next.b.y > next.a.y ? (isLandingTurn ? "折返继续上楼" : "前方上楼") : "前方下楼"
            return SimulatorStairCue(message: message, point: next.b)
        }
        return nil
    }
}
#endif
