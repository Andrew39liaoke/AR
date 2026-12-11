import QuartzCore
import RealityKit
import simd
import UIKit

/// Consumes the same layout result used by diagnostics and tests.
@MainActor
final class RouteRenderer {
    let root = Entity()
    private var glyphs: [ArrowGlyph] = []
    private var markers: [MarkerGlyph] = []
    private static var registeredSystems = false
    private let rejoinRing = ModelEntity()
    private var lastTick: Int?
    var enabledArrowCount: Int { glyphs.filter { $0.entity.isEnabled }.count }
    var visibleTurnCueCount: Int { markers.filter { $0.entity.isEnabled && $0.showsTurnCue }.count }

    init() {
        if !Self.registeredSystems {
            Self.registeredSystems = true
            CoreBreathingComponent.registerComponent()
            CoreBreathingSystem.registerSystem()
            TurnCueComponent.registerComponent()
            TurnCueSystem.registerSystem()
            TurnMorphComponent.registerComponent()
            TurnMorphSystem.registerSystem()
        }
        // Horizontal annulus, with the front faces pointing up.
        let sides = 48
        var vertices: [SIMD3<Float>] = []
        var triangles: [UInt32] = []
        for i in 0..<sides {
            let angle = 2 * Float.pi * Float(i) / Float(sides)
            let radial = SIMD3(cos(angle), 0, sin(angle))
            vertices.append(radial * 0.15)
            vertices.append(radial * 0.19)
            let a = UInt32(2 * i), b = UInt32(2 * ((i + 1) % sides))
            triangles += [a, b + 1, a + 1, a, b, b + 1]
        }
        var descriptor = MeshDescriptor(name: "Rejoin ring")
        descriptor.positions = MeshBuffers.Positions(vertices)
        descriptor.primitives = .triangles(triangles)
        if let mesh = try? MeshResource.generate(from: [descriptor]) {
            rejoinRing.model = ModelComponent(mesh: mesh, materials: [UnlitMaterial(color: .systemOrange)])
        }
        rejoinRing.name = "rejoinRing"
        rejoinRing.isEnabled = false
        root.addChild(rejoinRing)
        // 模型异步加载；加载完成后让已经显示的箭头和标记换成模型外观。
        WayfindingModels.prepare { [weak self] in
            guard let self else { return }
            for glyph in self.glyphs { glyph.refresh() }
            for marker in self.markers { marker.refresh() }
        }
    }

    func sync(with route: RouteModel) {
        guard lastTick != route.renderTick else { return }
        lastTick = route.renderTick
        let placements = route.layout.placements
        while glyphs.count < placements.count {
            let glyph = ArrowGlyph()
            root.addChild(glyph.entity)
            glyphs.append(glyph)
        }
        for (index, glyph) in glyphs.enumerated() {
            glyph.entity.isEnabled = index < placements.count
            if index < placements.count {
                let placement = placements[index]
                glyph.entity.name = placement.id
                glyph.entity.position = placement.position
                if let normal = placement.surfaceNormal {
                    let right = simd_normalize(simd_cross(placement.direction, normal))
                    glyph.entity.orientation = simd_quatf(simd_float3x3(columns: (right, normal, -placement.direction)))
                } else {
                    glyph.entity.orientation = simd_quatf(from: [0, 0, -1], to: placement.direction)
                }
                glyph.entity.scale = SIMD3(repeating: placement.scale)
                glyph.show(style: placement.style, active: placement.isActive)
            }
        }
        if let target = route.directionTarget, target.key.kind == .rejoin,
           let height = route.reliableFloorHeight(at: target.point, segment: target.key.segment) {
            rejoinRing.position = [target.point.x, height + Float(route.arrowGroundClearance), target.point.z]
            rejoinRing.isEnabled = true
        } else { rejoinRing.isEnabled = false }
        var visible: [(position: SIMD3<Float>, waypoint: RouteWaypoint)] = []
        let block = route.navigationBlockReason
        let device = route.currentPosition
        if block == .none || block == .offRoute, route.phase != .arrived, let device {
            var shown: Set<Int> = []
            for segment in route.activeSegmentIndices() {
                for index in [segment - 1, segment] where !shown.contains(index) {
                    guard let point = route.usablePosition(for: index), horizontalDistance(device, point) <= route.configuration.lookAhead,
                          let height = route.reliableFloorHeight(at: point, segment: segment) else { continue }
                    visible.append(([point.x, height + Float(route.arrowGroundClearance), point.z], route.waypoints[index]))
                    shown.insert(index)
                }
            }
        }
        while markers.count < visible.count {
            let marker = MarkerGlyph()
            root.addChild(marker.entity)
            markers.append(marker)
        }
        // 转弯提示挂在拐点那个路点的地标上方：地标不显示时转弯箭头也不显示。
        let cues = Dictionary(route.layout.turnCues.map { ($0.waypointID, $0) }, uniquingKeysWith: { first, _ in first })
        for (index, marker) in markers.enumerated() {
            marker.entity.isEnabled = index < visible.count
            if index < visible.count {
                let waypoint = visible[index].waypoint
                marker.entity.position = visible[index].position
                marker.show(waypointID: waypoint.id, isDestination: waypoint.kind == .end, turn: cues[waypoint.id])
                if let device { marker.face(toward: device) }
            }
        }
    }
}

/// Arrow.blend 导出的导航素材（见 Tools/export_arrow_usdz.py）。
/// 每个模型统一中心对齐原点、底面贴 y = 0、前进方向朝 -Z，再缩放到各自的目标尺寸。
enum WayfindingAsset: CaseIterable {
    case straight, turnLeft, turnRight, stairs, waypoint, destination

    init(_ style: ArrowStyle) {
        switch style {
        case .straight: self = .straight
        case .turnLeft: self = .turnLeft
        case .turnRight: self = .turnRight
        case .stairs: self = .stairs
        }
    }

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

    /// 箭头按水平最长边缩放（米），路点/终点信标按高度缩放（米）。
    /// 路点标记（MarkerChevron.usdz，设计稿“箭头”：三个渐变 V 形 + 三层地面光环 + 光晕）原高约 1.18 m，按 0.7 m 高显示，
    /// 缩放约 0.59，V 形在离地约 0.37–0.7 m；光环另外缩到 0.6 倍，直径约 0.53 m（见 `WaypointMarkerSetup.ringScale`）。
    var targetSize: Float {
        switch self {
        case .straight, .turnLeft, .turnRight, .stairs: 0.3
        case .waypoint: 0.7
        case .destination: 1.0
        }
    }

    /// 箭头横向加宽倍数：直行箭头的箭杆和箭头一起变宽；转弯和 V 形横向拉伸会让弯折、夹角变形，保持原样。
    /// 转弯箭头（设计稿箭头6，Arrow6.blend）是平面纯色箭头叠 3 层柔光，静止时是直的，按尺寸缩放时以直的形态为准。
    var widthFactor: Float { self == .straight ? 1.3 : 1 }

    /// 箭头板厚度（米，乘以布局里的 scale 之前）：素材原厚度按比例缩小后只有约 0.8 cm，加厚让它更有立体感。
    static let arrowThickness: Float = 0.015

    var isMarker: Bool { self == .waypoint || self == .destination }
}

@MainActor
private enum WayfindingModels {
    private static var prototypes: [WayfindingAsset: Entity] = [:]
    private static var loading: Task<Void, Never>?

    static func prototype(_ asset: WayfindingAsset) -> Entity? { prototypes[asset] }

    /// 所有模型只加载一次；完成后回调。资源缺失的素材保持为空，调用方继续用简易几何兜底。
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
              let loaded = try? await Entity(contentsOf: url) else { return nil }
        let model = loaded
        if asset == .waypoint { await WaypointMarkerSetup.prepare(model) }
        let bounds = model.visualBounds(relativeTo: nil)
        let reference = asset.isMarker ? bounds.extents.y : max(bounds.extents.x * asset.widthFactor, bounds.extents.z)
        guard reference > 0 else { return nil }
        let scale = asset.targetSize / reference
        var scales = SIMD3<Float>(repeating: scale)
        if !asset.isMarker {
            // 只在厚度和宽度方向做非等比缩放，箭头长度和形状比例不变。
            scales.x *= asset.widthFactor
            if bounds.extents.y > 0 { scales.y = WayfindingAsset.arrowThickness / bounds.extents.y }
        }
        model.scale = scales
        model.position = [-bounds.center.x * scales.x, -bounds.min.y * scales.y, -bounds.center.z * scales.z]
        if !asset.isMarker {
            // Blender 里只有箭头内芯（*_Core）带呼吸动画，交给 CoreBreathingSystem 复刻。
            for part in modelEntities(in: model) where part.name.contains("Core") {
                part.components.set(CoreBreathingComponent())
            }
            // 转弯箭头（设计稿箭头6）每个网格带 Bend 形态，交给 TurnMorphSystem 做“直→弯→直”变形。
            for part in modelEntities(in: model) {
                if part.components[BlendShapeWeightsComponent.self] == nil, let mesh = part.model?.mesh {
                    part.components.set(BlendShapeWeightsComponent(weightsMapping: BlendShapeWeightsMapping(meshResource: mesh)))
                }
                guard let weights = part.components[BlendShapeWeightsComponent.self],
                      weights.weightSet.contains(where: { $0.weightNames.contains(where: { $0.contains(TurnMorphSystem.shapeName) }) })
                else { continue }
                part.components.set(TurnMorphComponent())
            }
        }
        let wrapper = Entity()
        wrapper.name = asset.resourceName
        wrapper.addChild(model)
        return wrapper
    }

    /// 复制一份模型实例；网格和贴图在副本之间共享。
    static func instance(_ asset: WayfindingAsset) -> Entity? {
        prototypes[asset]?.clone(recursive: true)
    }

    static func modelEntities(in root: Entity) -> [ModelEntity] {
        ((root as? ModelEntity).map { [$0] } ?? []) + root.children.flatMap(modelEntities)
    }

    /// 循环播放模型自带的动画（路点光柱、菱形浮动、终点冲击波等）。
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

/// 路线上的单个箭头。按布局给出的类型显示直行、左转、右转或楼梯 V 形模型；
/// 模型未加载完成或资源缺失时，用三个方块拼出的简易箭头兜底。
@MainActor
private final class ArrowGlyph {
    private struct Variant {
        let entity: Entity
        let parts: [(entity: ModelEntity, active: [any Material], inactive: [any Material])]
    }

    let entity = Entity()
    private var variants: [WayfindingAsset: Variant] = [:]
    private var fallback: [ModelEntity] = []
    private let fallbackRoot = Entity()
    private var style: ArrowStyle = .straight
    private var isActive = false
    private var shown: (asset: WayfindingAsset?, style: ArrowStyle, active: Bool)?

    init() {
        // 中间是箭身，另外两个旋转 45° 的方块组成箭头尖端。
        entity.addChild(fallbackRoot)
        addBar(size: [0.025, 0.008, 0.18], position: [0, 0, 0.015], angle: 0)
        addBar(size: [0.025, 0.008, 0.11], position: [-0.038, 0, -0.085], angle: -.pi / 4)
        addBar(size: [0.025, 0.008, 0.11], position: [0.038, 0, -0.085], angle: .pi / 4)
        refresh()
    }

    func show(style: ArrowStyle, active: Bool) {
        self.style = style
        isActive = active
        refresh()
    }

    /// 根据当前类型和激活状态切换可见的模型；同一类型的模型只复制一次，之后复用。
    func refresh() {
        let asset = variant(for: WayfindingAsset(style)) != nil ? WayfindingAsset(style)
            : (variant(for: .straight) != nil ? .straight : nil)
        guard shown.map({ $0.asset != asset || $0.style != style || $0.active != isActive }) ?? true else { return }
        shown = (asset, style, isActive)
        for (key, variant) in variants { variant.entity.isEnabled = key == asset }
        fallbackRoot.isEnabled = asset == nil
        // 兜底的直箭头在转弯时斜向 45° 指向转出方向。
        let yaw: Float = style == .turnLeft ? .pi / 4 : (style == .turnRight ? -.pi / 4 : 0)
        fallbackRoot.orientation = simd_quatf(angle: yaw, axis: [0, 1, 0])
        if let asset, let variant = variants[asset] {
            // 当前导航路段保持模型原本的发光颜色，其余已记录路段显示半透明灰色。
            for part in variant.parts { part.entity.model?.materials = isActive ? part.active : part.inactive }
        } else {
            let material = SimpleMaterial(color: isActive ? .cyan : .gray, isMetallic: false)
            for part in fallback { part.model?.materials = [material] }
        }
    }

    private func variant(for asset: WayfindingAsset) -> Variant? {
        if let existing = variants[asset] { return existing }
        guard let model = WayfindingModels.instance(asset) else { return nil }
        entity.addChild(model)
        let parts = WayfindingModels.modelEntities(in: model).compactMap { part -> (ModelEntity, [any Material], [any Material])? in
            guard let materials = part.model?.materials else { return nil }
            return (part, materials, materials.map(Self.dimmed))
        }
        // 转弯箭头的 3 层柔光和主箭头只差 1–2 mm，交给 RealityKit 按距离排序会闪烁；固定从最外层画到主箭头。
        if parts.contains(where: { Self.softLayer($0.0.name) != nil }) {
            let group = ModelSortGroup()
            for part in parts {
                part.0.components.set(ModelSortGroupComponent(group: group, order: Int32(10 - (Self.softLayer(part.0.name) ?? 0))))
            }
        }
        let variant = Variant(entity: model, parts: parts)
        variants[asset] = variant
        return variant
    }

    /// 柔光层序号：名字里带 `_Soft_N` 的网格返回 N（1 最贴近主箭头，3 最外层最淡）。
    static func softLayer(_ name: String) -> Int? {
        guard let range = name.range(of: "_Soft_") else { return nil }
        return Int(name[range.upperBound...].prefix { $0.isNumber })
    }

    /// 去掉颜色贴图和发光，只保留透明度贴图，让箭头形状不变但颜色变灰。
    private static func dimmed(_ material: any Material) -> any Material {
        guard var pbr = material as? PhysicallyBasedMaterial else {
            return SimpleMaterial(color: .gray, isMetallic: false)
        }
        pbr.baseColor = .init(tint: .gray, texture: nil)
        pbr.emissiveColor = .init(color: .black, texture: nil)
        pbr.emissiveIntensity = 0
        return pbr
    }

    /// 创建一个长方体部件，并挂到箭头根实体下。
    private func addBar(size: SIMD3<Float>, position: SIMD3<Float>, angle: Float) {
        let bar = ModelEntity(mesh: .generateBox(size: size),
                              materials: [SimpleMaterial(color: .gray, isMetallic: false)])
        bar.position = position
        bar.orientation = simd_quatf(angle: angle, axis: [0, 1, 0])
        fallbackRoot.addChild(bar)
        fallback.append(bar)
    }
}

/// 路点 / 终点标记：模型加载后显示三层光环 + V 形路点标记或绿色终点徽章（都带模型自带的循环动画），
/// 否则用黄色（路点）/ 绿色（终点）的圆台加小球兜底。
/// 拐点路点的地标上方悬停一支竖立的转弯箭头，像路口指示牌一样随地标一起转向用户。
@MainActor
private final class MarkerGlyph {
    /// 转弯箭头中心离地高度（米）：路点信标高 0.7 m，箭头放大后约 0.45 m 高（约 0.73–1.18 m），
    /// 悬在信标顶端上方、明显低于视线，走近时稍微低头就能看到。
    static let turnCueHeight: Float = 0.95
    /// 转弯箭头相对普通地面箭头的放大倍数。
    static let turnCueScale: Float = 1.5

    let entity = Entity()
    private var models: [WayfindingAsset: Entity] = [:]
    private let fallbackBase: ModelEntity
    private let fallbackSphere: ModelEntity
    private let turnPivot = Entity()
    private let turnArrow = ArrowGlyph()
    private var waypointID: UUID?
    private var isDestination = false
    private var shown: (asset: WayfindingAsset?, destination: Bool)?

    init() {
        let material = SimpleMaterial(color: .yellow, isMetallic: false)
        fallbackBase = ModelEntity(mesh: .generateCylinder(height: 0.008, radius: 0.07), materials: [material])
        fallbackSphere = ModelEntity(mesh: .generateSphere(radius: 0.045), materials: [material])
        fallbackSphere.position.y = 0.045
        fallbackBase.addChild(fallbackSphere)
        entity.addChild(fallbackBase)
        // 箭头模型平躺时尖端朝 -Z；绕 X 轴转 90° 后尖端朝上、正面朝 +Z（即朝向用户），左转弯头仍在用户左侧。
        turnArrow.entity.orientation = simd_quatf(angle: .pi / 2, axis: [1, 0, 0])
        turnArrow.entity.scale = SIMD3(repeating: Self.turnCueScale)
        turnPivot.name = "turnCue"
        turnPivot.position.y = Self.turnCueHeight
        turnPivot.components.set(TurnCueComponent(height: Self.turnCueHeight))
        turnPivot.components.set(OpacityComponent(opacity: 0))
        turnPivot.addChild(turnArrow.entity)
        entity.addChild(turnPivot)
        refresh()
    }

    /// `turn` 为 nil 时转弯箭头淡出（保留最后的左右方向直到完全消失）。
    func show(waypointID: UUID, isDestination: Bool, turn: TurnCue?) {
        var cue = turnPivot.components[TurnCueComponent.self] ?? TurnCueComponent(height: Self.turnCueHeight)
        if waypointID != self.waypointID {
            // 地标对象被复用到另一个路点时，不沿用上一个路点的淡入淡出进度。
            self.waypointID = waypointID
            cue.opacity = 0
            turnPivot.components.set(OpacityComponent(opacity: 0))
        }
        cue.visible = turn != nil
        turnPivot.components.set(cue)
        if let turn { turnArrow.show(style: turn.style, active: turn.isActive) }
        self.isDestination = isDestination
        refresh()
    }

    /// 转弯箭头当前是否应当显示（淡入中或已显示）。
    var showsTurnCue: Bool { turnPivot.components[TurnCueComponent.self]?.visible ?? false }

    /// 只绕竖直轴转动，让终点徽章（模型正面朝 +Z）正对走过来的用户；站得太近时保持上一次的朝向，避免原地乱转。
    func face(toward device: SIMD3<Float>) {
        let offset = SIMD3<Float>(device.x - entity.position.x, 0, device.z - entity.position.z)
        guard simd_length(offset) > 0.3 else { return }
        // 用偏航角而不是 from/to 四元数：用户正好在 -Z 方向时 from/to 可能绕水平轴翻转，把徽章倒过来。
        entity.orientation = simd_quatf(angle: atan2(offset.x, offset.z), axis: [0, 1, 0])
    }

    func refresh() {
        turnArrow.refresh()
        let wanted: WayfindingAsset = isDestination ? .destination : .waypoint
        let asset = model(for: wanted) != nil ? wanted : nil
        guard shown.map({ $0.asset != asset || $0.destination != isDestination }) ?? true else { return }
        shown = (asset, isDestination)
        for (key, model) in models { model.isEnabled = key == asset }
        fallbackBase.isEnabled = asset == nil
        if asset == nil {
            let material = SimpleMaterial(color: isDestination ? .green : .yellow, isMetallic: false)
            fallbackBase.model?.materials = [material]
            fallbackSphere.model?.materials = [material]
        }
    }

    private func model(for asset: WayfindingAsset) -> Entity? {
        if let existing = models[asset] { return existing }
        guard let model = WayfindingModels.instance(asset) else { return nil }
        entity.addChild(model)
        WayfindingModels.playLoopingAnimation(in: model)
        models[asset] = model
        return model
    }
}

/// 标记箭头内芯网格，由 `CoreBreathingSystem` 每帧调节发光强度。
struct CoreBreathingComponent: Component {}

/// 复刻 Arrow.blend 内芯材质的呼吸动画（导出 USD 时会丢失）：
/// Blender 里 InnerGlow 发光强度按 0.85 ± 0.45 起伏，周期 60 帧 @ 24 fps = 2.5 s，所有箭头同相位。
/// 导出的 emissiveColor 已乘上 Blender 当前帧的强度 1.295，所以这里换算成相对倍率写进 emissiveIntensity。
/// 非当前路段的灰色材质发光颜色为黑色，乘任何倍率都不会亮。
struct CoreBreathingSystem: System {
    static let query = EntityQuery(where: .has(CoreBreathingComponent.self) && .has(ModelComponent.self))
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

/// 地标上方转弯箭头的显示状态：`visible` 由布局决定，`TurnCueSystem` 每帧让不透明度向它靠拢并上下浮动。
struct TurnCueComponent: Component {
    var visible = false
    var opacity: Float = 0
    var height: Float
    /// 本次淡入开始的时间（CACurrentMediaTime）：转弯箭头每次出现都从“直”开始变形。
    var morphStart: Double = 0
}

/// 转弯箭头淡入淡出（0.3 s）并以 2.5 s 周期上下浮动 ±3 cm，与内芯呼吸节奏一致。
struct TurnCueSystem: System {
    static let query = EntityQuery(where: .has(TurnCueComponent.self))
    static let fadeDuration: Float = 0.3
    static let bobAmplitude: Float = 0.03

    init(scene: RealityKit.Scene) {}

    func update(context: SceneUpdateContext) {
        let step = Float(context.deltaTime) / Self.fadeDuration
        let bob = Self.bobAmplitude * Float(sin(2 * Double.pi * CACurrentMediaTime() / CoreBreathingSystem.period))
        for entity in context.entities(matching: Self.query, updatingSystemWhen: .rendering) {
            guard var cue = entity.components[TurnCueComponent.self] else { continue }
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

/// 标记带 Bend 形态的转弯箭头网格，由 `TurnMorphSystem` 每帧写形态权重。
struct TurnMorphComponent: Component {}

/// 复刻设计稿箭头6 的形态键动画（Tools/export_arrow_usdz.py --rest-key Straight 导出，Straight 为静止形态、Bend 为权重 1）。
/// Blender 里是 5 s 一圈“直→弯→直”循环；真机测试后改为只播前半段：每次转弯箭头淡入，先直着停第 1–12 帧（24 fps），
/// 再用第 12→38 帧弯向转弯方向，之后一直保持弯着，不再变回直箭头（否则回直时看起来像直行）。
/// 关键帧是自动钳制的贝塞尔曲线，两帧之间正好是 smoothstep。
struct TurnMorphSystem: System {
    static let query = EntityQuery(where: .has(TurnMorphComponent.self) && .has(BlendShapeWeightsComponent.self))
    static let shapeName = "Bend"
    static let keys: (bendStart: Double, bent: Double) = (11.0 / 24, 37.0 / 24)

    /// 出现后第 `elapsed` 秒的弯曲程度：0 = 直箭头，1 = 完全弯成 90°（之后保持）。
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
            while let current = ancestor, current.components[TurnCueComponent.self] == nil { ancestor = current.parent }
            let value = Self.bend(at: now - (ancestor?.components[TurnCueComponent.self]?.morphStart ?? 0))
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

/// 路点标记（MarkerChevron.usdz，设计稿“箭头”/ MARKER_Point_Chevron，由 Tools/prepare_marker_usdz.py 生成）。
/// 动画烘焙在文件里（30 fps，4 s 一圈：三个 V 形上下浮动 ±1.2 cm、光环缩放 1.00–1.03），由 `playLoopingAnimation` 播放，
/// 不再用代码驱动。这里只处理材质：
/// - 地面三层光环（暗色对比底、青色外壳、冰白内芯）和 V 形旁的光晕都是透明面片。PBR 透明材质在完全透明处仍会反射环境高光，
///   真机上会显出一块灰色方板，所以换成不受光照、不做色调映射的 UnlitMaterial，颜色和透明度照设计稿的贴图与底色。
/// - 这几层面片的正面朝下，必须关掉背面剔除，否则从上往下看整个光环都不显示。
/// - 几层面片只差 1–3 mm，而且关掉了深度写入，放进同一个排序组固定自下而上绘制，避免闪烁和互相遮挡。
/// V 形本体（Core 不透明发光、Shell 半透明外壳）保留设计稿的 PBR 发光材质。
@MainActor
enum WaypointMarkerSetup {
    /// 自下而上的绘制顺序。暗色对比底是设计稿为真实地面加的衬托层，不想要时从这里删掉 "MARKER_Ring_Contrast"
    /// 并在 `hiddenLayers` 里加上它。
    static let planeLayers = ["MARKER_Ring_Contrast", "MARKER_Ring_Shell", "MARKER_Ring_Core", "MARKER_Chevron_Halo_Plane"]
    static let hiddenLayers: [String] = []
    /// 地面三层光环相对设计稿的缩放：设计稿光环直径 1.5 m，标记按 0.7 m 高显示后约 0.9 m，真机上偏大；
    /// 缩到 0.6 倍后光环约 0.53 m（暗色对比底约 0.62 m）。V 形和光晕不变。
    /// 缩放加在三层光环各自的节点上，不碰 MARKER_RingPulse（它带烘焙的缩放脉冲动画，设了也会被动画覆盖）。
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
            // 设计稿里三层光环和光晕的正面朝下（法线 -Y），从上往下看到的是背面；默认剔除背面时整个光环会消失，所以两面都画。
            unlit.faceCulling = .none
            return unlit
        }
        part.model = model
    }
}
