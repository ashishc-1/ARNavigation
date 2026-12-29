import CoreLocation
import CoreVideo
import Metal
import simd

/// Everything needed to draw one frame of guidance on the road.
struct RoadScene {
    var path: [LinePoint]
    /// The band as wide as the car that it runs in.
    var band: [LinePoint] = []
    static let bandHalf = 0.88
    /// How thin the band may look, as a share of the picture's height, and metres shown of it from where it gets thinner.
    static let edgeOn = 0.008, beyond = 5.0
    /// Middle of the lane to move into, following the line.
    var lane: [LinePoint] = []
    var laneSide = 0
    var laneCue = 0.0
    var sign: TurnSign?
    /// Place of the stop bar along the line, how strongly the light holds the car back, and the bar's look.
    var stop: Double?, stopFace = 0.0
    var hold = 0.0, bar = 0.0, red = 0.0
    var lead: SIMD2<Double>?
    /// Radians the car has turned since the outlines of vehicles were made, clockwise.
    var swing = 0.0
    var projector: GroundProjector
    var range = 110.0
    /// Metres along the line to where it ends: behind the first vehicle, or where the way is no longer known.
    var end = Double.infinity

    init?(state: RenderState, projector: GroundProjector) {
        self.projector = projector
        path = Self.laid(state.points(range: range), from: state.start, projector)
        band = Self.laid(state.points(range: range, wide: true), from: state.start, projector)
        for i in band.indices { band[i].half = Self.bandHalf }
        if band.count < 4 { band = [] }
        sign = state.turnSign
        stop = state.stop
        stopFace = state.stopFace
        hold = state.hold
        bar = state.bar
        red = state.red
        lead = state.lead
        swing = state.swing
        // The line is as wide as a painted one, the same everywhere, so it narrows into the distance the way the road does.
        // Only where it lies across the view far away, thinner than a pixel, does it get some width to stay visible.
        let f = projector.focal, high = max(0.8, projector.pose.height)
        for i in path.indices {
            let d = max(4, path[i].y), upright = f * high / (d * d) * abs(path[i].ny) + f / d * abs(path[i].nx)
            path[i].half = max(0.17, min(0.5, 1.1 / max(0.01, upright)))
        }
        // Round a bend far ahead the road is seen edge-on, and what stands beside it hides it: there the line would be a thread
        // across pavement and walls. The first metres show which way it goes; the rest comes into view as the car nears.
        if let bend = path.first(where: { p in
            let d = max(4, p.y)
            return (f * high / (d * d) * abs(p.ny) + f / d * abs(p.nx)) * 2 * Self.bandHalf < Self.edgeOn * Double(projector.viewSize.height)
        })?.ahead {
            func fade(_ p: LinePoint) -> Double { p.seen * max(0, min(1, (bend + Self.beyond + 5 - p.ahead) / 5)) }
            for i in path.indices { path[i].seen = fade(path[i]) }
            for i in band.indices { band[i].seen = fade(band[i]) }
        }
        if path.count < 4 { path = [] }
        guard !path.isEmpty || sign != nil else { return nil }
        guard state.laneCue > 0.01 else { return }
        laneSide = state.laneSide
        laneCue = state.laneCue
        let aside = Double(state.laneSide) * state.laneWidth
        lane = state.points(range: 60).filter { $0.ahead > 5 && $0.ahead < 60 }.map { p in
            var p = p
            p.x += p.nx * aside
            p.y += p.ny * aside
            return p
        }
    }
}

extension RoadScene {
    /// How much of the picture's height is left free between the hood and the line, and the metres it takes to join the way.
    static let gap = 0.035, join = 9.0

    /// Lets the line begin at a fixed place in the picture, on the road a step beyond the hood, and join the way from there.
    /// The car can only leave from where it stands, so whatever the way does, it begins straight in front of the driver.
    static func laid(_ way: [LinePoint], from start: SIMD2<Double>, _ p: GroundProjector) -> [LinePoint] {
        let edge = Double(p.viewSize.height) / 2 / p.focal, low = min(start.y, edge) - 2 * edge * gap
        guard way.count > 3, let g = p.ground(x: start.x, y: max(0.08, low)), g.y > 1, g.y < 14,
              let i = way.indices.dropFirst().first(where: { way[$0].ahead >= g.y }) else { return way }
        // Counted along the way, not straight ahead: in a sharp turn it never gets that far forward.
        let a = way[i - 1], b = way[i], t = max(0, min(1, (g.y - a.ahead) / max(0.01, b.ahead - a.ahead)))
        var first = a
        first.x += (b.x - a.x) * t; first.y += (b.y - a.y) * t; first.z += (b.z - a.z) * t
        first.s += (b.s - a.s) * t; first.ahead += (b.ahead - a.ahead) * t; first.seen += (b.seen - a.seen) * t
        var out = [first] + way[i...].filter { $0.ahead > first.ahead + 0.2 }
        let off = g - first.place
        for k in out.indices {
            let u = min(1, (out[k].ahead - first.ahead) / join), w = 1 - u * u * u * (u * (6 * u - 15) + 10)
            out[k].x += off.x * w; out[k].y += off.y * w
            out[k].fresh = out[k].ahead - first.ahead
        }
        // Where it leaves the picture at the side, it does not come in again further on: that would look like a second line.
        let wide = Double(p.viewSize.width)
        if let k = out.indices.dropFirst().first(where: { k in p.project(right: out[k].x, forward: out[k].y, up: out[k].z).map { $0.x < -0.08 * wide || $0.x > 1.08 * wide } ?? true }) {
            out.removeSubrange((k + 1)...)
            out[k].leaves = true
        }
        for k in out.indices {
            let v = out[min(out.count - 1, k + 1)].place - out[max(0, k - 1)].place
            if simd_length(v) > 0.05 { let d = simd_normalize(v); out[k].nx = d.y; out[k].ny = -d.x }
        }
        return out
    }
}

/// Draws the scene with Metal onto a transparent target.
final class RoadRenderer {
    private struct Vertex { var position, normal, info: SIMD4<Float> }
    private struct Uniforms { var matrix: simd_float4x4; var sun, screen, params, tone, lead, scene, tip: SIMD4<Float> }

    let device: MTLDevice
    private let queue: MTLCommandQueue
    private let pipeline: MTLRenderPipelineState
    private let decal: MTLDepthStencilState
    private let picture: MTLRenderPipelineState
    private var textures: CVMetalTextureCache?
    private let empty: MTLTexture
    /// How bright the picture is, place by place: 32 by 24 over the whole camera image.
    private let light: MTLTexture
    /// Where the line was last drawn to begin and end. Both glide to a new place instead of jumping there.
    private var shown: (ends: SIMD4<Float>, time: Double)?
    static let samples = 4

    init?(device: MTLDevice) {
        guard let queue = device.makeCommandQueue(), let library = try? device.makeLibrary(source: roadShaderSource, options: nil) else { return nil }
        self.device = device
        self.queue = queue
        let d = MTLRenderPipelineDescriptor()
        d.vertexFunction = library.makeFunction(name: "roadVertex")
        d.fragmentFunction = library.makeFunction(name: "roadFragment")
        d.rasterSampleCount = Self.samples
        d.depthAttachmentPixelFormat = .depth32Float
        let c = d.colorAttachments[0]!
        c.pixelFormat = .bgra8Unorm
        c.isBlendingEnabled = true
        c.sourceRGBBlendFactor = .one
        c.sourceAlphaBlendFactor = .one
        c.destinationRGBBlendFactor = .oneMinusSourceAlpha
        c.destinationAlphaBlendFactor = .oneMinusSourceAlpha
        func depth(write: Bool, _ f: MTLCompareFunction) -> MTLDepthStencilState? {
            let s = MTLDepthStencilDescriptor()
            s.isDepthWriteEnabled = write
            s.depthCompareFunction = f
            return device.makeDepthStencilState(descriptor: s)
        }
        let t = MTLTextureDescriptor.texture2DDescriptor(pixelFormat: .rgba8Unorm, width: 1, height: 1, mipmapped: false)
        let b = MTLRenderPipelineDescriptor()
        b.vertexFunction = library.makeFunction(name: "pictureVertex")
        b.fragmentFunction = library.makeFunction(name: "pictureFragment")
        b.rasterSampleCount = Self.samples
        b.depthAttachmentPixelFormat = .depth32Float
        b.colorAttachments[0].pixelFormat = .bgra8Unorm
        guard let video = try? device.makeRenderPipelineState(descriptor: b) else { return nil }
        picture = video
        let l = MTLTextureDescriptor.texture2DDescriptor(pixelFormat: .r8Unorm, width: 32, height: 24, mipmapped: false)
        guard let p = try? device.makeRenderPipelineState(descriptor: d), let g = depth(write: false, .always), let e = device.makeTexture(descriptor: t),
              let lit = device.makeTexture(descriptor: l) else { return nil }
        pipeline = p; decal = g; empty = e; light = lit
        CVMetalTextureCacheCreate(nil, nil, device, nil, &textures)
    }

    /// The line ends where the first thing hides it. The outlines hide what lies behind them anyway, but on the far side of
    /// a car the rest would come out again, as if the way jumped over it. The end is only noted here: the line rounds off
    /// and dissolves toward it instead of being cut.
    private static func trimmed(_ scene: RoadScene, _ cars: MTLTexture?, _ cover: CGSize) -> RoadScene {
        guard let cars, cars.storageMode == .shared, cars.pixelFormat == .rgba8Unorm else { return scene }
        var scene = scene, since: Double?
        let p = scene.projector, slid = tan(scene.swing) * p.focal / Double(p.viewSize.width) * Double(cover.width)
        var column = [UInt8](repeating: 0, count: 20)
        /// Does a vehicle stand here, or so close beyond that the next moment it will?
        func hidden(_ q: SIMD4<Double>) -> Bool {
            guard let at = p.project(right: q.x, forward: q.y, up: q.z) else { return false }
            let x = Int(((Double(at.x / p.viewSize.width) - 0.5) * Double(cover.width) + 0.5 + slid) * Double(cars.width))
            let y = Int(((Double(at.y / p.viewSize.height) - 0.5) * Double(cover.height) + 0.5) * Double(cars.height))
            guard x >= 0, y >= 3, x < cars.width, y < cars.height - 2 else { return false }
            cars.getBytes(&column, bytesPerRow: 4, from: MTLRegionMake2D(x, y - 3, 1, 5), mipmapLevel: 0)
            return (0..<5).contains { k in
                let foot = Double(column[k * 4 + 1]) / 255 * 200
                return column[k * 4] > 0 && foot > 4.2 && q.y > foot * 0.5
            }
        }
        for i in scene.path.indices.dropFirst() where scene.path[i].ahead > 9 {
            let a = scene.path[i - 1], b = scene.path[i]
            for k in 1...4 {
                let t = Double(k) / 4, ahead = a.ahead + (b.ahead - a.ahead) * t
                guard hidden([a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, 0]) else { since = nil; continue }
                if since == nil { since = ahead }
                guard let since, ahead - since > 0.4 else { continue }
                scene.end = since
                return scene
            }
        }
        return scene
    }

    /// `cars` covers the whole camera image; `cover` is the visible share of it in each direction.
    /// `frame` is drawn first, so the picture and everything on it always belong to the same moment.
    func draw(_ scene: RoadScene?, frame: CVPixelBuffer? = nil, cars: MTLTexture?, cover: CGSize, time: Double,
              pass: MTLRenderPassDescriptor, finish: (MTLCommandBuffer) -> Void) {
        guard let buffer = queue.makeCommandBuffer(), let encoder = buffer.makeRenderCommandEncoder(descriptor: pass) else { return }
        var held: [CVMetalTexture] = [], planes: (MTLTexture, MTLTexture)?, old = false
        if let frame, let textures {
            func plane(_ i: Int, _ f: MTLPixelFormat) -> MTLTexture? {
                var t: CVMetalTexture?
                CVMetalTextureCacheCreateTextureFromImage(nil, textures, frame, nil, f, CVPixelBufferGetWidthOfPlane(frame, i), CVPixelBufferGetHeightOfPlane(frame, i), i, &t)
                if let t { held.append(t) }
                return t.flatMap(CVMetalTextureGetTexture)
            }
            if CVPixelBufferGetPlaneCount(frame) == 2, let y = plane(0, .r8Unorm), let c = plane(1, .rg8Unorm) {
                let matrix = CVBufferCopyAttachment(frame, kCVImageBufferYCbCrMatrixKey, nil) as? String
                var shape = SIMD4<Float>(Float(cover.width), Float(cover.height), matrix == (kCVImageBufferYCbCrMatrix_ITU_R_601_4 as String) ? 1 : 0, 0)
                encoder.setRenderPipelineState(picture)
                encoder.setDepthStencilState(decal)
                encoder.setVertexBytes(&shape, length: 16, index: 0)
                encoder.setFragmentBytes(&shape, length: 16, index: 0)
                encoder.setFragmentTexture(y, index: 0)
                encoder.setFragmentTexture(c, index: 1)
                encoder.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
                planes = (y, c); old = shape.z > 0.5
            }
        }
        if let scene = scene.map({ Self.trimmed($0, cars, cover) }) {
            let size = pass.colorAttachments[0].texture.map { SIMD2(Float($0.width), Float($0.height)) } ?? [1, 1]
            if let frame, planes != nil, !scene.path.isEmpty { measure(frame) }
            var tip = Self.ends(scene, cars, cover) ?? [1000, 1, 5, 1]
            if scene.path.isEmpty { shown = nil }
            if let last = shown, time > last.time, time - last.time < 0.5 {
                // It draws back at once from whatever comes to hide it, and grows out again unhurried.
                let dt = Float(time - last.time), slow = 1 - exp(-dt / 0.2), end = 1 - exp(-dt / (tip.x < last.ends.x ? 0.08 : 0.25))
                tip = last.ends + (tip - last.ends) * (scene.path[0].fresh == 0 ? SIMD4(end, slow, 1, 1) : SIMD4(end, slow, slow, slow))
            }
            if !scene.path.isEmpty { shown = (tip, time) }
            var u = Uniforms(matrix: Self.matrix(scene.projector), sun: SIMD4(simd_normalize(SIMD3<Float>(-0.35, -0.6, 0.75)), 0),
                             screen: [Float(cover.width), Float(cover.height), size.x, size.y],
                             params: [Float(time.truncatingRemainder(dividingBy: 600)), Float(scene.range), cars == nil ? 0 : 1, Float(scene.lead?.y ?? 0)],
                             tone: [Float(scene.hold), Float(scene.red), Float(tan(scene.swing) * scene.projector.focal / scene.projector.viewSize.width * cover.width), 0], lead: Self.outline(scene),
                             scene: [planes == nil ? 0 : 1, old ? 1 : 0, 0, 0], tip: tip)
            encoder.setRenderPipelineState(pipeline)
            encoder.setVertexBytes(&u, length: MemoryLayout<Uniforms>.stride, index: 1)
            encoder.setFragmentBytes(&u, length: MemoryLayout<Uniforms>.stride, index: 1)
            encoder.setFragmentTexture(cars ?? empty, index: 0)
            // The line takes its light from the picture it lies on.
            encoder.setFragmentTexture(planes?.0 ?? empty, index: 1)
            encoder.setFragmentTexture(planes?.1 ?? empty, index: 2)
            encoder.setFragmentTexture(light, index: 3)
            encoder.setDepthStencilState(decal)
            let vertices = Self.ground(scene, until: Double(tip.x))
            if !vertices.isEmpty, let b = device.makeBuffer(bytes: vertices, length: vertices.count * MemoryLayout<Vertex>.stride) {
                encoder.setVertexBuffer(b, offset: 0, index: 0)
                encoder.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: vertices.count)
            }
        }
        encoder.endEncoding()
        finish(buffer)
        buffer.addCompletedHandler { _ in _ = held }
        buffer.commit()
    }

    /// The brightness of the picture on a coarse grid, so the line can take on the light of the place where it lies.
    private func measure(_ frame: CVPixelBuffer) {
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(frame, 0) else { return }
        let w = CVPixelBufferGetWidthOfPlane(frame, 0), h = CVPixelBufferGetHeightOfPlane(frame, 0), row = CVPixelBufferGetBytesPerRowOfPlane(frame, 0)
        let p = base.assumingMemoryBound(to: UInt8.self), n = 8
        var grid = [UInt8](repeating: 0, count: 32 * 24)
        for gy in 0..<24 {
            for gx in 0..<32 {
                var sum = 0
                for j in 0..<n {
                    let line = p + ((gy * n + j) * 2 + 1) * h / (48 * n) * row
                    for i in 0..<n { sum += Int(line[((gx * n + i) * 2 + 1) * w / (64 * n)]) }
                }
                grid[gy * 32 + gx] = UInt8(sum / (n * n))
            }
        }
        light.replace(region: MTLRegionMake2D(0, 0, 32, 24), mipmapLevel: 0, withBytes: grid, bytesPerRow: 32)
    }

    /// How many times longer a metre across the line looks on screen than a metre along it, at this place. Seen flat, an
    /// end that looks round has to be that much longer on the road.
    private static func flat(_ e: LinePoint, _ p: GroundProjector) -> Double {
        guard let a = p.project(right: e.x - e.nx * 0.5, forward: e.y - e.ny * 0.5, up: e.z), let b = p.project(right: e.x + e.nx * 0.5, forward: e.y + e.ny * 0.5, up: e.z),
              let c = p.project(right: e.x + e.ny * 0.5, forward: e.y - e.nx * 0.5, up: e.z), let d = p.project(right: e.x - e.ny * 0.5, forward: e.y + e.nx * 0.5, up: e.z) else { return 4 }
        return hypot(Double(b.x - a.x), Double(b.y - a.y)) / max(hypot(Double(d.x - c.x), Double(d.y - c.y)), 0.01)
    }

    /// Where the line ends and begins, metres along it, each with the length of its rounded end.
    /// It begins on the road a clear step beyond the hood (or the lower edge of the picture), so it lies on the ground in
    /// front of the car and neither touches the hood nor is cut off by it. The far end looks round on screen, which
    /// makes it long on the road; the start is round on the road itself.
    private static func ends(_ scene: RoadScene, _ cars: MTLTexture?, _ cover: CGSize) -> SIMD4<Float>? {
        let p = scene.projector, path = scene.path
        guard path.count > 1, let last = path.last else { return nil }
        let mask = cars.flatMap { $0.storageMode == .shared && $0.pixelFormat == .rgba8Unorm ? $0 : nil }
        var pixel = [UInt8](repeating: 0, count: 4)
        func place(_ ahead: Double) -> LinePoint {
            // The points lie a metre apart, so the pair around this distance is found almost at once.
            var j = max(1, min(path.count - 1, Int(ahead - path[0].ahead) + 1))
            while j < path.count - 1, path[j].ahead < ahead { j += 1 }
            while j > 1, path[j - 1].ahead > ahead { j -= 1 }
            let a = path[j - 1], b = path[j], t = (ahead - a.ahead) / max(0.01, b.ahead - a.ahead)
            var q = b
            q.x = a.x + (b.x - a.x) * t; q.y = a.y + (b.y - a.y) * t; q.z = a.z + (b.z - a.z) * t
            return q
        }
        /// Is the road at this distance along the line in the picture, and clear of the hood?
        func free(_ ahead: Double) -> Bool {
            let q = place(ahead)
            guard let at = p.project(right: q.x, forward: q.y, up: q.z), at.y < p.viewSize.height - 2 else { return false }
            guard let mask else { return true }
            let x = Int(((Double(at.x / p.viewSize.width) - 0.5) * Double(cover.width) + 0.5) * Double(mask.width))
            let y = Int(((Double(at.y / p.viewSize.height) - 0.5) * Double(cover.height) + 0.5) * Double(mask.height))
            guard x >= 0, y >= 0, x < mask.width, y < mask.height else { return true }
            mask.getBytes(&pixel, bytesPerRow: 4, from: MTLRegionMake2D(x, y, 1, 1), mipmapLevel: 0)
            return pixel[3] < 128
        }
        var far = 2.0
        while far < 14, !free(far) { far += 0.5 }
        var near = far - 0.5
        for _ in 0..<5 { let middle = (near + far) / 2; if free(middle) { far = middle } else { near = middle } }
        // Normally the line already starts at its fixed place there; this is for when that place could not be worked out.
        let begin = path[0].fresh == 0 ? path[0].ahead : max(far + 0.8, path[0].ahead), first = place(begin)
        // Out at the side it runs on beyond the picture, so there it has no end.
        var end = min(scene.end, last.leaves ? last.ahead + 30 : last.ahead)
        if let gone = path.first(where: { $0.seen <= 0 }) { end = min(end, gone.ahead) }
        // The back of the car ahead hides the line as well, and would cut it straight across: it ends just before.
        if let lead = scene.lead {
            let box = outline(scene), w = Float(p.viewSize.width), h = Float(p.viewSize.height), back = lead.y + 0.3
            for i in path.indices.dropFirst() where path[i].ahead > begin && path[i].ahead < end + 1 && path[i].y > back {
                let a = path[i - 1], q = path[i]
                guard let at = p.project(right: q.x, forward: q.y, up: q.z), Float(at.x) / w > box.x, Float(at.x) / w < box.z,
                      Float(at.y) / h > box.y, Float(at.y) / h < box.w else { continue }
                end = min(end, a.y < back ? a.ahead + (q.ahead - a.ahead) * (back - a.y) / max(0.01, q.y - a.y) : a.ahead)
                break
            }
        }
        let tip = place(end)
        return [Float(end), Float(max(0.5, min(tip.half * flat(tip, p), 14, (end - begin) * 0.45))),
                Float(begin), Float(first.half * 2.2)]
    }

    /// The same line as a smooth curve: the metre points steer a cubic B-spline, cut finer where it bends and near the car.
    /// It stays within a few centimetres of the points and its bend changes evenly, so no corners show.
    private static func smooth(_ p: [LinePoint], until end: Double = .infinity) -> [LinePoint] {
        guard p.count > 3 else { return p }
        func at(_ i: Int) -> LinePoint {
            if i >= 0 && i < p.count { return p[i] }
            let a = i < 0 ? p[0] : p[p.count - 1], b = i < 0 ? p[1] : p[p.count - 2]
            var q = a
            q.x = 2 * a.x - b.x; q.y = 2 * a.y - b.y; q.z = 2 * a.z - b.z; q.s = 2 * a.s - b.s; q.ahead = 2 * a.ahead - b.ahead
            return q
        }
        func bend(_ m: SIMD2<Double>, _ n: SIMD2<Double>) -> Double { abs(atan2(m.x * n.y - m.y * n.x, m.x * n.x + m.y * n.y)) }
        var out: [LinePoint] = []
        for i in 0..<(p.count - 1) {
            let a = at(i - 1), b = p[i], c = p[i + 1], d = at(i + 2)
            guard b.ahead <= end + 1 else { break }
            // A piece for every degree and a half the way turns here, and never long pieces close to the car.
            let turn = max(bend([b.x - a.x, b.y - a.y], [c.x - b.x, c.y - b.y]), bend([c.x - b.x, c.y - b.y], [d.x - c.x, d.y - c.y])) * 180 / .pi
            let parts = max(b.ahead < 12 ? 3 : b.ahead < 30 ? 2 : 1, min(8, Int((turn / 1.5).rounded(.up))))
            for k in 0..<(i == p.count - 2 ? parts + 1 : parts) {
                let t = Double(k) / Double(parts), r = 1 - t
                let wa = r * r * r / 6, wb = (3 * t * t * t - 6 * t * t + 4) / 6, wc = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, wd = t * t * t / 6
                let da = -r * r / 2, db = (3 * t * t - 4 * t) / 2, dc = (-3 * t * t + 2 * t + 1) / 2, dd = t * t / 2
                func mix(_ f: (LinePoint) -> Double) -> Double { wa * f(a) + wb * f(b) + wc * f(c) + wd * f(d) }
                let tx = da * a.x + db * b.x + dc * c.x + dd * d.x, ty = da * a.y + db * b.y + dc * c.y + dd * d.y, l = max(hypot(tx, ty), 1e-6)
                out.append(LinePoint(x: mix { $0.x }, y: mix { $0.y }, z: mix { $0.z }, nx: ty / l, ny: -tx / l, s: mix { $0.s }, ahead: mix { $0.ahead },
                                     seen: max(0, min(1, mix { $0.seen })), half: mix { $0.half }))
            }
        }
        return out
    }

    private static func matrix(_ p: GroundProjector) -> simd_float4x4 {
        let o = p.camera(right: 0, forward: 0, up: 0)
        let axes = [p.camera(right: 1, forward: 0, up: 0), p.camera(right: 0, forward: 1, up: 0), p.camera(right: 0, forward: 0, up: 1)]
        let sx = 2 * p.focal / p.viewSize.width, sy = 2 * p.focal / p.viewSize.height
        let near = 0.4, far = 400.0, zs = far / (far - near)
        func column(_ x: Double, _ y: Double, _ d: Double, _ w: Double) -> SIMD4<Float> {
            [Float(x * sx), Float(y * sy), Float(d * zs - w * near * zs), Float(d)]
        }
        return simd_float4x4(columns: (column(axes[0].x - o.x, axes[0].y - o.y, axes[0].depth - o.depth, 0),
                                       column(axes[1].x - o.x, axes[1].y - o.y, axes[1].depth - o.depth, 0),
                                       column(axes[2].x - o.x, axes[2].y - o.y, axes[2].depth - o.depth, 0),
                                       column(o.x, o.y, o.depth, 1)))
    }

    /// Flat band along `points`, out to the end of its glow. `info` carries the sideways distance in metres and the half
    /// width goes in `normal.x`; the shader shapes sides and glow from those.
    private static func strip(_ points: [LinePoint], mode: Float, halfWidth: (LinePoint) -> Double,
                              glow: (LinePoint) -> Double, extra: (LinePoint) -> Double) -> [Vertex] {
        guard points.count > 1 else { return [] }
        let grid = points.map { p in
            let w = halfWidth(p), g = glow(p)
            return [-w - g, w + g].map { a in
                Vertex(position: [Float(p.x + p.nx * a), Float(p.y + p.ny * a), Float(p.z), mode],
                       normal: [Float(w), Float(p.y), 0, Float(max(0, p.seen))],
                       info: [Float(a), Float(p.s.truncatingRemainder(dividingBy: 1800)), Float(p.ahead), Float(extra(p))])
            }
        }
        var out: [Vertex] = []
        // Far to near, so nearer road covers road beyond a crest.
        for i in stride(from: points.count - 2, through: 0, by: -1) {
            let a = grid[i][0], b = grid[i][1], c = grid[i + 1][0], d = grid[i + 1][1]
            out += [a, b, c, b, d, c]
        }
        return out
    }

    /// The back of the vehicle ahead as a rectangle on screen, 0 to 1 each way, so the line can pass behind it. The
    /// driving model reports it ten times a second, long before the slower outline of all vehicles catches up.
    private static func outline(_ scene: RoadScene) -> SIMD4<Float> {
        // The road shows under the bumper as far as the wheels.
        guard let l = scene.lead, let a = scene.projector.project(right: l.x - 0.98, forward: l.y + 0.7, up: 0),
              let b = scene.projector.project(right: l.x + 0.98, forward: l.y, up: 1.6) else { return .zero }
        let w = scene.projector.viewSize.width, h = scene.projector.viewSize.height
        return [Float(a.x / w), Float(b.y / h), Float(b.x / w), Float(a.y / h)]
    }

    /// A bar across the lane where the car should wait.
    private static func stopBar(_ scene: RoadScene) -> [Vertex] {
        guard let stop = scene.stop, scene.bar > 0.01, let i = scene.path.firstIndex(where: { $0.s >= stop }), i > 0 else { return [] }
        let b = scene.path[i], a = scene.path[i - 1], t = b.s > a.s ? (stop - a.s) / (b.s - a.s) : 0
        let x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t, ahead = a.ahead + (b.ahead - a.ahead) * t
        let half = 1.45, deep = 0.17 + ahead * 0.006, corners: [(Double, Double)] = [(-1.2, -1.6), (1.2, -1.6), (-1.2, 1.6), (1.2, -1.6), (1.2, 1.6), (-1.2, 1.6)]
        let way = SIMD2(sin(scene.stopFace), cos(scene.stopFace))
        return corners.map { u, v in
            let across = u * half, along = v * deep
            return Vertex(position: [Float(x + way.y * across + way.x * along), Float(y - way.x * across + way.y * along), Float(z), 3],
                          normal: [Float(half), Float(y), 0, Float(scene.bar)], info: [Float(u), Float(v), Float(ahead), 0])
        }
    }

    /// Three chevrons on slim posts, standing on the road at the far side of the junction, and the shade at their feet.
    private static func sign(_ scene: RoadScene) -> [Vertex] {
        guard let s = scene.sign else { return [] }
        let foot = SIMD3(s.x, s.y, s.z), away = simd_cross(s.up, s.across)
        // A sign of a real size in a real place, so it grows as the car comes closer.
        let half = 0.85, low = -s.high / half
        func corner(_ p: SIMD3<Double>, _ mode: Float, _ u: Double, _ v: Double) -> Vertex {
            Vertex(position: [Float(p.x), Float(p.y), Float(p.z), mode], normal: [Float(s.posts.x), Float(s.posts.y), Float(low), Float(s.strength)],
                   info: [Float(u), Float(v), Float(s.y), Float(s.side * (s.bent ? 2 : 1))])
        }
        func sheet(_ l: Double, _ r: Double, _ b: Double, _ t: Double, _ make: (Double, Double) -> Vertex) -> [Vertex] {
            [(l, b), (r, b), (l, t), (r, b), (r, t), (l, t)].map(make)
        }
        return sheet(-1, 1, -1, 1) { u, v in corner(foot + s.across * (u * 2.9) + away * (v * 0.9), 4, u, v) }
            + sheet(-2.7, 2.7, low - 0.1, 1.3) { u, v in corner(foot + s.across * (u * half) + s.up * (s.high + v * half), 2, u, v) }
    }

    private static func ground(_ scene: RoadScene, until end: Double) -> [Vertex] {
        strip(smooth(scene.lane), mode: 1, halfWidth: { _ in 1.6 }, glow: { _ in 0.25 }, extra: { _ in Double(scene.laneSide) * scene.laneCue })
            + sign(scene)
            + strip(smooth(scene.band, until: end), mode: 5, halfWidth: { $0.half }, glow: { _ in 0.25 }, extra: { p in
                scene.stop.map { max(0, min(1, (p.s - $0) / 1.5)) * max(0, min(1, (p.ahead - 7) / 3)) } ?? 0 })
            + strip(smooth(scene.path, until: end), mode: 0, halfWidth: { $0.half }, glow: { _ in 0.45 }, extra: { p in
                // The first metres stay as they are: with the way right in front of the car gone, all seems switched off.
                scene.stop.map { max(0, min(1, (p.s - $0) / 1.5)) * max(0, min(1, (p.ahead - 7) / 3)) } ?? 0 })
            + stopBar(scene)
    }
}
