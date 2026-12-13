import Foundation
import simd

// One storey of the miniature laid out flat facing the user, and the magnifier (放大镜) over part of it.
//
// On both, right is the user's right and up is away from them: `away` is the map direction (X, Z) pointing up.

extension StackedFloorModel {
    /// A storey turned upright as large as fits.
    public struct Sheet: Sendable, Equatable {
        /// Shown metres per model metre.
        public let scale: Float
        /// What is in the middle (model metres to the right and away from the model's origin).
        public let middle: SIMD2<Float>
        /// Shown size of the storey's floor (m).
        public let size: SIMD2<Float>
    }

    /// - Parameter maxScale: shown metres per map metre at most, for small buildings.
    public func sheet(storey index: Int, away: SIMD2<Float>, within size: SIMD2<Float>, maxScale: Float = 0.034) -> Sheet {
        let e = extent(storey: index, away: away)
        let border = 0.6 * scale   // the walls stand outside the walkable floor
        let span = e.hi - e.lo + SIMD2(repeating: 2 * border)
        let fit = min(size.x / max(span.x, 1e-4), size.y / max(span.y, 1e-4), maxScale / scale)
        return Sheet(scale: fit, middle: (e.lo + e.hi) / 2, size: span * fit)
    }

    /// Where a map X, Z is on a sheet (m from its middle).
    public func point(_ xz: SIMD2<Float>, on sheet: Sheet, away: SIMD2<Float>) -> SIMD2<Float> {
        let p = (xz - center) * scale
        return (SIMD2(simd_dot(p, SIMD2(-away.y, away.x)), simd_dot(p, away)) - sheet.middle) * sheet.scale
    }
}

/// The part of a storey seen in the magnifier.
public struct LoupeView: Sendable, Equatable {
    /// Map X, Z in the middle.
    public var center: SIMD2<Float>
    public var away: SIMD2<Float>
    /// Shown metres per map metre.
    public let scale: Float

    public init(center: SIMD2<Float>, away: SIMD2<Float>, scale: Float) {
        self.center = center
        self.away = away
        self.scale = scale
    }

    /// The map X, Z at a point of the magnifier (m from its middle), and the other way round.
    public func map(_ p: SIMD2<Float>) -> SIMD2<Float> {
        center + (SIMD2(-away.y, away.x) * p.x + away * p.y) / scale
    }

    public func point(_ xz: SIMD2<Float>) -> SIMD2<Float> {
        let d = xz - center
        return SIMD2(simd_dot(d, SIMD2(-away.y, away.x)), simd_dot(d, away)) * scale
    }
}

/// A storey of the scanned building drawn from straight above, for the magnifier: one picture made once, instead of
/// drawing the whole model a second time.
public struct StoreyImage: Sendable, Equatable {
    /// Map X, Z of the picture's corner; rows run along +Z, columns along +X.
    public let origin: SIMD2<Float>
    public let metersPerPixel: Float
    public let width: Int
    public let height: Int
    /// RGBA, 8 bits each.
    public let pixels: [UInt8]

    static let background = SIMD3<Float>(0.09, 0.115, 0.13)
    static let scannedFloor = SIMD3<Float>(0.27, 0.47, 0.45)
    static let walkable = SIMD3<Float>(0.50, 0.88, 0.80)
    /// Half the width walls are drawn with (m): seen from straight above a scanned wall has no thickness of its own.
    static let wallWidth: Float = 0.03

    /// Picture coordinates (0…1 along X and Z) of a map X, Z.
    public func uv(_ xz: SIMD2<Float>) -> SIMD2<Float> {
        (xz - origin) / (SIMD2(Float(width), Float(height)) * metersPerPixel)
    }

    /// Nil for a storey without floor.
    public init?(sandbox: StoreySandbox, storey index: Int, model: StackedFloorModel, region: NavMeshWalkableRegion, metersPerPixel: Float = 0.015) {
        let storey = model.storeys[index], baseY = storey.baseY
        let floor = storey.polygonIDs.sorted().map { region.polygons[$0].vertices }
        var lo = SIMD2<Float>(repeating: .greatestFiniteMagnitude), hi = -lo
        for p in floor.joined() {
            lo = simd_min(lo, SIMD2(p.x, p.z))
            hi = simd_max(hi, SIMD2(p.x, p.z))
        }
        guard lo.x < hi.x, lo.y < hi.y else { return nil }
        // Some room beyond what `StoreySandbox` keeps around the floor, so that the edge is always empty.
        let border = StoreySandbox.reach + 0.5
        lo -= SIMD2(repeating: border)
        hi += SIMD2(repeating: border)
        // A very large building is drawn coarser rather than not at all.
        let step = max(metersPerPixel, max(hi.x - lo.x, hi.y - lo.y) / 4000)
        let w = Int(((hi.x - lo.x) / step).rounded(.up)), h = Int(((hi.y - lo.y) / step).rounded(.up))
        var canvas = Canvas(width: w, height: h, origin: lo, step: step)

        for part in sandbox.storeys[index].layers {
            canvas.fill(part.mesh, color: part.layer == .floor ? Self.scannedFloor : part.layer.rgbColor)
            if [.wall, .door, .window].contains(part.layer) {
                canvas.outline(part.mesh, above: baseY + 0.3, color: part.layer.rgbColor, halfWidth: Self.wallWidth)
            }
        }
        canvas.fill(sandbox.stairs(at: index, of: model), color: MapVisualLayer.stairs.rgbColor)
        // Just above the scanned floor, which is not quite level, and below everything standing on it.
        for polygon in floor where polygon.count >= 3 {
            let level = polygon.map { SIMD3($0.x, baseY + 0.12, $0.z) }
            for k in 1..<(level.count - 1) { canvas.triangle(level[0], level[k], level[k + 1], color: Self.walkable) }
        }
        origin = lo
        self.metersPerPixel = step
        width = w
        height = h
        pixels = canvas.pixels
    }

    /// Draws what is highest at every pixel.
    private struct Canvas {
        let width: Int, height: Int
        let origin: SIMD2<Float>
        let step: Float
        var pixels: [UInt8]
        private var top: [Float]

        init(width: Int, height: Int, origin: SIMD2<Float>, step: Float) {
            self.width = width
            self.height = height
            self.origin = origin
            self.step = step
            top = Array(repeating: -.greatestFiniteMagnitude, count: width * height)
            pixels = Array(repeating: 255, count: width * height * 4)
            let c = Self.bytes(StoreyImage.background)
            for i in 0..<(width * height) { for k in 0..<3 { pixels[i * 4 + k] = c[k] } }
        }

        private static func bytes(_ c: SIMD3<Float>) -> SIMD3<UInt8> {
            SIMD3<UInt8>(clamping: SIMD3<Int32>((simd_clamp(c, SIMD3(repeating: 0), SIMD3(repeating: 1)) * 255).rounded(.toNearestOrEven)))
        }

        /// Light from above and one side, so that steps and furniture show.
        private static func lit(_ color: SIMD3<Float>, normal n: SIMD3<Float>) -> SIMD3<UInt8> {
            let up = n.y < 0 ? -n : n
            return bytes(color * (0.62 + 0.40 * max(0, simd_dot(up, SIMD3(-0.45, 0.80, -0.40)))))
        }

        private func place(_ p: SIMD3<Float>) -> SIMD2<Float> { (SIMD2(p.x, p.z) - origin) / step }

        private mutating func put(_ x: Int, _ y: Int, _ height: Float, _ c: SIMD3<UInt8>) {
            let i = y * width + x
            guard height > top[i] else { return }
            top[i] = height
            pixels[i * 4] = c.x
            pixels[i * 4 + 1] = c.y
            pixels[i * 4 + 2] = c.z
        }

        mutating func fill(_ mesh: SmoothMeshBuffers, color: SIMD3<Float>) {
            for t in stride(from: 0, to: mesh.triangleIndices.count - 2, by: 3) {
                triangle(mesh.vertices[Int(mesh.triangleIndices[t])], mesh.vertices[Int(mesh.triangleIndices[t + 1])],
                         mesh.vertices[Int(mesh.triangleIndices[t + 2])], color: color)
            }
        }

        mutating func triangle(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ c: SIMD3<Float>, color: SIMD3<Float>) {
            let p = place(a), q = place(b), r = place(c)
            let area = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)
            guard abs(area) > 1e-6 else { return }
            let n = simd_cross(b - a, c - a), shade = Self.lit(color, normal: simd_normalize(n))
            let lo = simd_min(p, simd_min(q, r)), hi = simd_max(p, simd_max(q, r))
            let x0 = max(0, Int(lo.x.rounded(.down))), x1 = min(width - 1, Int(hi.x.rounded(.up)))
            let y0 = max(0, Int(lo.y.rounded(.down))), y1 = min(height - 1, Int(hi.y.rounded(.up)))
            guard x0 <= x1, y0 <= y1 else { return }
            for y in y0...y1 {
                for x in x0...x1 {
                    let s = SIMD2(Float(x) + 0.5, Float(y) + 0.5)
                    let u = ((q.x - s.x) * (r.y - s.y) - (q.y - s.y) * (r.x - s.x)) / area
                    let v = ((r.x - s.x) * (p.y - s.y) - (r.y - s.y) * (p.x - s.x)) / area
                    let w = 1 - u - v
                    guard u >= -1e-4, v >= -1e-4, w >= -1e-4 else { continue }
                    put(x, y, u * a.y + v * b.y + w * c.y, shade)
                }
            }
        }

        /// Draws the edges of everything standing higher than `above`, `halfWidth` (m) to either side.
        mutating func outline(_ mesh: SmoothMeshBuffers, above: Float, color: SIMD3<Float>, halfWidth: Float) {
            let radius = max(1, Int((halfWidth / step).rounded())), shade = Self.bytes(color)
            for t in stride(from: 0, to: mesh.triangleIndices.count - 2, by: 3) {
                let corners = (0..<3).map { mesh.vertices[Int(mesh.triangleIndices[t + $0])] }
                for k in 0..<3 {
                    let a = corners[k], b = corners[(k + 1) % 3]
                    guard max(a.y, b.y) > above else { continue }
                    let p = place(a), q = place(b)
                    let n = max(1, Int(simd_distance(p, q).rounded(.up)))
                    for i in 0...n {
                        let s = p + (q - p) * (Float(i) / Float(n))
                        let cx = Int(s.x), cy = Int(s.y)
                        guard cx >= radius + 1, cy >= radius + 1, cx < width - radius - 1, cy < height - radius - 1 else { continue }
                        for dy in -radius...radius {
                            for dx in -radius...radius where dx * dx + dy * dy <= radius * radius { put(cx + dx, cy + dy, max(a.y, b.y), shade) }
                        }
                    }
                }
            }
        }
    }
}

extension StoreySandbox {
    /// The stairs as seen standing on a storey: the flights down to the one below, and up as far as walls are cut.
    public func stairs(at index: Int, of model: StackedFloorModel) -> SmoothMeshBuffers {
        let bottom = index > 0 ? model.storeys[index - 1].baseY - Self.below : model.storeys[index].baseY - Self.below
        return Self.cut(stairs, from: bottom, to: model.storeys[index].baseY + Self.wallHeight, near: nil)
    }
}
