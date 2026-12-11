import Foundation
import simd
import Testing
@testable import WearerIDCore

struct SkeletonTests {
    @Test("27 个关节、24 段骨头，名字不重复")
    func jointAndBoneCounts() {
        #expect(HandJoint.allCases.count == HandJoint.count)
        #expect(BoneSegment.all.count == 24)
        #expect(BoneSegment.all.filter { $0.finger == .thumb }.count == 4)
        #expect(Set(BoneSegment.all.map(\.name)).count == 24)
    }

    @Test("统计工具：中位数、分位数、IQR、标准差")
    func stats() {
        #expect(Stats.median([3, 1, 2]) == 2)
        #expect(Stats.median([1, 2, 3, 4]) == 2.5)
        #expect(Stats.iqr([1, 2, 3, 4, 5]) == 2)
        #expect(abs(Stats.standardDeviation([2, 4, 4, 4, 5, 5, 7, 9]) - 2.138) < 0.001)
        #expect(Stats.median([]).isNaN)
    }
}

struct HandFeatureTests {
    let config = CaptureConfiguration()
    let person = SyntheticPerson(exactScale: 1.0, eyeHeight: 1.55)

    func frames(_ chirality: Chirality, count: Int = 10, bend: [Finger: Float] = [:]) -> [HandFrame] {
        (0..<count).map {
            HandPoseBuilder.frame(chirality, at: Double($0) / 90, boneLengths: person.boneLengths,
                                  eyeHeight: person.standingEyeHeight, bendDegrees: bend)
        }
    }

    @Test("无噪声时，骨长、尺寸、形状比例都能精确还原")
    func recoversExactGeometry() throws {
        let hand = try #require(FeatureExtractor.features(fromValidFrames: frames(.right), configuration: config))
        for bone in BoneSegment.all {
            let measured = try #require(hand.bones[bone.name]).median
            #expect(abs(measured - Double(person.boneLengths[bone.name]!)) < 1e-5, "\(bone.name)")
        }
        let middle = (0..<5).map { Double(person.boneLengths["middle.\($0)"]!) }
        let palmLength = middle[0] + middle[1]
        #expect(abs(hand.size["palmLength"]!.median - palmLength) < 1e-5)
        #expect(abs(hand.size["handLength"]!.median - middle.reduce(0, +)) < 1e-5)
        #expect(hand.size["palmWidth"]!.median > 0.03)
        let indexTwo = Double(person.boneLengths["index.2"]!)
        #expect(abs(hand.shape["index.2"]!.median - indexTwo / palmLength) < 1e-5)
        #expect(hand.validFrames == 10)
    }

    @Test("手指弯曲不改变骨段长度；弯曲角被记录下来")
    func boneLengthsInvariantToBending() throws {
        let straight = try #require(FeatureExtractor.features(fromValidFrames: frames(.left), configuration: config))
        let bent = try #require(FeatureExtractor.features(
            fromValidFrames: frames(.left, bend: [.index: 40, .middle: 30]), configuration: config))
        for bone in BoneSegment.all {
            #expect(abs(straight.bones[bone.name]!.median - bent.bones[bone.name]!.median) < 1e-5)
        }
        #expect(abs(bent.fingerBendDegrees["index"]!.median - 40) < 0.1)
        #expect(straight.fingerBendDegrees["index"]!.median < 0.1)
    }

    @Test("设了弯曲上限时，只丢掉超限手指的骨段")
    func bendLimitDropsOnlyThatFinger() throws {
        var limited = config
        limited.maxFingerBendDegrees = 25
        let hand = try #require(FeatureExtractor.features(
            fromValidFrames: frames(.right, bend: [.ring: 40]), configuration: limited))
        #expect(hand.bones["ring.2"] == nil)
        #expect(hand.shape["ring.2"] == nil)
        #expect(hand.bones["index.2"] != nil)
        #expect(hand.size["handLength"] != nil)
    }

    @Test("没有有效帧时返回 nil")
    func noValidFrames() {
        #expect(FeatureExtractor.features(fromValidFrames: [], configuration: config) == nil)
    }
}

struct HandFrameFilterTests {
    let config = CaptureConfiguration()
    let lengths = SyntheticPerson(exactScale: 1.0, eyeHeight: 1.55).boneLengths
    let head = HeadFrame(timestamp: 0.1, position: SIMD3(0, 1.55, 0), forward: SIMD3(0, 0, -1))

    func frame(at t: TimeInterval, offset: SIMD3<Float> = .zero) -> HandFrame {
        HandPoseBuilder.frame(.right, at: t, boneLengths: lengths, eyeHeight: 1.55, wristOffset: offset)
    }

    @Test("佩戴者自己举在胸前的手是有效帧")
    func acceptsOwnHand() {
        #expect(HandFrameFilter.evaluate(frame(at: 0.1), previous: frame(at: 0), head: head,
                                         configuration: config) == nil)
    }

    @Test("有关节没被追踪到 → untracked")
    func rejectsUntracked() {
        var current = frame(at: 0.1)
        current.isTracked[HandJoint.littleFingerTip.rawValue] = false
        #expect(HandFrameFilter.evaluate(current, previous: frame(at: 0), head: head,
                                         configuration: config) == .untracked)
    }

    @Test("第一帧没法算速度 → noPreviousFrame")
    func rejectsFirstFrame() {
        #expect(HandFrameFilter.evaluate(frame(at: 0.1), previous: nil, head: head,
                                         configuration: config) == .noPreviousFrame)
    }

    @Test("手在动 → moving")
    func rejectsMovingHand() {
        // 0.1 秒移动 5 cm = 0.5 m/s
        #expect(HandFrameFilter.evaluate(frame(at: 0.1, offset: SIMD3(0.05, 0, 0)), previous: frame(at: 0),
                                         head: head, configuration: config) == .moving)
    }

    @Test("旁边护工的手离得太远 → outOfReach")
    func rejectsCaregiverHand() {
        let far = SIMD3<Float>(0.3, 0, -0.6) // 头前方约 1 m
        #expect(HandFrameFilter.evaluate(frame(at: 0.1, offset: far), previous: frame(at: 0, offset: far),
                                         head: head, configuration: config) == .outOfReach)
    }

    @Test("前臂指向别处（从对面伸过来的手）→ forearmNotTowardBody")
    func rejectsForearmPointingAway() {
        func reversed(_ f: HandFrame) -> HandFrame {
            var f = f
            let wrist = f[.wrist]
            f.positions[HandJoint.forearmArm.rawValue] = wrist + SIMD3(0, -0.12, -0.15)
            return f
        }
        #expect(HandFrameFilter.evaluate(reversed(frame(at: 0.1)), previous: reversed(frame(at: 0)),
                                         head: head, configuration: config) == .forearmNotTowardBody)
    }

    @Test("同一时刻没有头部位姿 → noHeadPose")
    func rejectsWithoutHead() {
        #expect(HandFrameFilter.evaluate(frame(at: 0.1), previous: frame(at: 0), head: nil,
                                         configuration: config) == .noHeadPose)
    }

    @Test("按时间戳匹配最近的头部位姿，相差太久视为没有")
    func headLookup() {
        let lookup = HeadLookup([0.0, 0.5, 1.0].map {
            HeadFrame(timestamp: $0, position: SIMD3(0, Float($0), 0), forward: SIMD3(0, 0, -1))
        })
        #expect(lookup.nearest(to: 0.52)?.timestamp == 0.5)
        #expect(lookup.nearest(to: 0.98)?.timestamp == 1.0)
        #expect(lookup.nearest(to: 0.25) == nil)
        #expect(lookup.nearest(to: 5) == nil)
    }
}

struct HeightTests {
    let config = CaptureConfiguration()
    let forward = SIMD3<Float>(0, 0, -1)

    func steady(_ y: Float, count: Int = 20, start: Double = 0) -> [HeadFrame] {
        (0..<count).map { HeadFrame(timestamp: start + Double($0) / 90, position: SIMD3(0, y, 0), forward: forward) }
    }

    @Test("取有效帧的中位数，并给出 IQR")
    func medianOfSteadyFrames() throws {
        let height = try #require(FeatureExtractor.measureHeight(headFrames: steady(1.56), floorPlaneY: nil,
                                                                 configuration: config))
        #expect(abs(height.median - 1.56) < 1e-6)
        #expect(height.iqr < 1e-6)
        #expect(height.validFrames == 19)
        #expect(height.warnings.isEmpty)
    }

    @Test("低头看地面和走动的帧被排除")
    func excludesPitchedAndMovingFrames() throws {
        var frames = steady(1.56)
        // 低头 40°
        let down = SIMD3<Float>(0, -sin(40 * .pi / 180), -cos(40 * .pi / 180))
        frames += (0..<20).map {
            HeadFrame(timestamp: 1 + Double($0) / 90, position: SIMD3(0, 1.40, 0), forward: down)
        }
        // 走动：每帧 1 cm（0.9 m/s）
        frames += (0..<20).map {
            HeadFrame(timestamp: 2 + Double($0) / 90, position: SIMD3(Float($0) * 0.01, 1.30, 0), forward: forward)
        }
        let height = try #require(FeatureExtractor.measureHeight(headFrames: frames, floorPlaneY: nil,
                                                                 configuration: config))
        #expect(abs(height.median - 1.56) < 1e-6)
    }

    @Test("地面平面与原点相差超过 3 cm 时以平面为准，并记警告")
    func floorPlaneOverridesOrigin() throws {
        let height = try #require(FeatureExtractor.measureHeight(headFrames: steady(1.60), floorPlaneY: 0.05,
                                                                 configuration: config))
        #expect(abs(height.median - 1.55) < 1e-6)
        #expect(height.warnings.count == 1)

        let small = try #require(FeatureExtractor.measureHeight(headFrames: steady(1.60), floorPlaneY: 0.02,
                                                                configuration: config))
        #expect(abs(small.median - 1.60) < 1e-6)
        #expect(small.warnings.isEmpty)
    }

    @Test("没有有效帧时返回 nil")
    func noValidFrames() {
        #expect(FeatureExtractor.measureHeight(headFrames: [], floorPlaneY: nil, configuration: config) == nil)
    }
}

struct CaptureProgressTests {
    let config = CaptureConfiguration()

    @Test("两只手各采满 120 帧即完成；超时按采到的手处理")
    func statuses() {
        #expect(HandCaptureProgress.status(validFrames: [.left: 120, .right: 130], elapsed: 2,
                                           configuration: config) == .complete)
        #expect(HandCaptureProgress.status(validFrames: [.left: 50], elapsed: 5,
                                           configuration: config) == .inProgress)
        #expect(HandCaptureProgress.status(validFrames: [.left: 50, .right: 0], elapsed: 10,
                                           configuration: config) == .timedOut(hands: [.left]))
        #expect(HandCaptureProgress.status(validFrames: [:], elapsed: 10, configuration: config) == .failed)
    }
}

struct FullCaptureTests {
    @Test("合成的完整采集：两只手各约 120 个有效帧，身高和骨长都接近真值")
    func extractsFromSyntheticCapture() throws {
        var rng = SeededRandom(seed: 1)
        let person = SyntheticPerson(scale: 1.0, eyeHeight: 1.58, rng: &rng)
        let capture = SyntheticCapture.make(person: person, noise: .init(sessionScale: 0, sessionBone: 0,
                                                                          sessionHeight: 0, frameJitter: 0.0003),
                                            rng: &rng)
        let features = FeatureExtractor.extract(from: capture)

        let height = try #require(features.height)
        #expect(abs(height.median - 1.58) < 0.002)
        for chirality in Chirality.allCases {
            let hand = try #require(features.hand(chirality))
            #expect(hand.validFrames >= 110, "\(chirality): \(hand.validFrames)")
            for bone in BoneSegment.all {
                #expect(abs(hand.bones[bone.name]!.median - Double(person.boneLengths[bone.name]!)) < 0.001)
            }
        }
        // 3 个尺寸 + 24 个形状比例，左右手各一份，再加 1 个身高
        #expect(features.matchValues.count == 2 * (3 + 24) + 1)
    }

    @Test("原始帧 JSON 编码后能原样读回")
    func rawCaptureRoundTrip() throws {
        var rng = SeededRandom(seed: 2)
        let person = SyntheticPerson(scale: 1.0, eyeHeight: 1.5, rng: &rng)
        let capture = SyntheticCapture.make(person: person, handFramesPerHand: 5, rng: &rng)
        let data = try CaptureResult.makeEncoder().encode(capture)
        let decoded = try CaptureResult.makeDecoder().decode(CaptureResult.self, from: data)
        #expect(decoded == capture)
    }
}
