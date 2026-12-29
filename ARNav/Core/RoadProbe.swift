import simd

/// Finds how high the road lies at a spot ahead, where a sign is to stand, by comparing how the spot looks from here and
/// how it looked from further back: only at the right height do the two agree.
struct RoadProbe {
    /// A piece of an earlier picture, where the camera was, how far off the spot was, and the parts a vehicle was in.
    private struct View {
        var camera: CameraPlace, left, top, width, height: Int, tones: [UInt8], far: Double, hidden: [ClosedRange<Double>]
    }
    private var views: [View] = [], looks = 0
    /// How well each height has done, from `lowest` up, in metres above what was first believed.
    private var marks = [Double](repeating: 0, count: 61)
    private var base = SIMD3<Double>.zero, up = SIMD3(0.0, 0, 1)
    private var last: SIMD3<Double>?
    private static let step = 0.12, lowest = -3.6
    /// The ground that is compared: so many spots across and along, and the metres between them.
    private static let columns = 33, rows = 9, gap = 0.2, row = 0.7

    /// `spot` is where the sign should stand, by the best guess so far. `road` lies under the camera, and `now` is up from it.
    /// `hidden` are the parts of the view with a vehicle in the way, as metres right for every metre ahead.
    mutating func look(_ picture: LumaFrame, camera: CameraPlace, up now: SIMD3<Double>, road: SIMD3<Double>, spot: SIMD3<Double>, hidden: [ClosedRange<Double>]) {
        if last == nil { up = now; base = spot }
        // Standing still nothing new can be seen.
        if let l = last, simd_length(camera.at - l) < 0.4 { return }
        last = camera.at
        let far = simd_length(spot - camera.at), across = simd_normalize(simd_cross(spot - road, up))
        // The nearest earlier view that is far enough back to tell heights apart.
        if let was = views.last(where: { $0.far > far * 1.22 }) ?? views.first(where: { $0.far > far * 1.1 }) {
            compare(was, picture, camera, across: across, spot: spot, hidden)
        }
        keep(picture, camera, spot, far, hidden)
    }

    /// Lays the ground of an earlier view over the present one, for every height that is thinkable.
    private mutating func compare(_ was: View, _ picture: LumaFrame, _ camera: CameraPlace, across: SIMD3<Double>, spot: SIMD3<Double>, _ hidden: [ClosedRange<Double>]) {
        let f = picture.focal, x0 = Double(picture.width) / 2, y0 = Double(picture.height) / 2, n = Self.columns * Self.rows
        let guess = simd_dot(spot - base, up), eye = simd_dot(camera.at - base, up), along = simd_cross(up, across)
        var likeness = [Double](repeating: -1, count: marks.count), best = -1.0
        for m in marks.indices {
            let z = Self.lowest + Double(m) * Self.step
            // Seen nearly edge on, ground at the height of the camera looks like anything.
            guard abs(z - guess) < 1.8, eye - z > 0.55 else { continue }
            var a = 0.0, b = 0.0, aa = 0.0, bb = 0.0, ab = 0.0, count = 0
            let middle = spot + up * (z - guess)
            let c0 = camera.view(middle), cu = camera.turn * across * Self.gap, cv = camera.turn * along * Self.row
            let o0 = was.camera.view(middle), ou = was.camera.turn * across * Self.gap, ov = was.camera.turn * along * Self.row
            for j in 0..<Self.rows {
                for i in 0..<Self.columns {
                    let u = Double(i - Self.columns / 2), v = Double(j - Self.rows / 2), p = c0 + cu * u + cv * v, q = o0 + ou * u + ov * v
                    guard p.z > 3, q.z > 3, !hidden.contains(where: { $0.contains(p.x / p.z) }), !was.hidden.contains(where: { $0.contains(q.x / q.z) }) else { continue }
                    let px = x0 + f * p.x / p.z, py = y0 - f * p.y / p.z, qx = x0 + f * q.x / q.z - Double(was.left), qy = y0 - f * q.y / q.z - Double(was.top)
                    guard px >= 1, py >= 1, px < x0 * 2 - 2, py < y0 * 2 - 2, qx >= 0, qy >= 0, qx < Double(was.width - 1), qy < Double(was.height - 1) else { continue }
                    let s = Self.tone(picture.luma, picture.row, px, py), t = was.tones.withUnsafeBufferPointer { Self.tone($0.baseAddress!, was.width, qx, qy) }
                    a += s; b += t; aa += s * s; bb += t * t; ab += s * t; count += 1
                }
            }
            guard count > n / 4 else { continue }
            let k = Double(count), va = aa - a * a / k, vb = bb - b * b / k
            guard va > 9 * k, vb > 9 * k else { continue }
            likeness[m] = (ab - a * b / k) / (va * vb).squareRoot()
            best = max(best, likeness[m])
        }
        guard best > 0.6 else { return }
        looks += 1
        for m in marks.indices { marks[m] = marks[m] * 0.94 + max(-0.6, likeness[m] - best) }
    }

    /// Metres by which the road there lies higher than `guess`, a height that is good to `sigma` metres.
    func rise(over guess: SIMD3<Double>, sigma: Double) -> Double {
        guard looks > 3 else { return 0 }
        let g = simd_dot(guess - base, up)
        // The pictures are only believed so far: what looks alike may be something else.
        let scores = marks.indices.map { m in marks[m] - pow((Self.lowest + Double(m) * Self.step - g) / sigma, 2) / 2 }, top = scores.max()!
        var sum = 0.0, mean = 0.0
        for (m, s) in scores.enumerated() { let p = exp(s - top); sum += p; mean += p * (Self.lowest + Double(m) * Self.step) }
        return max(-1.1, min(1.1, mean / sum - g))
    }

    private mutating func keep(_ picture: LumaFrame, _ camera: CameraPlace, _ spot: SIMD3<Double>, _ far: Double, _ hidden: [ClosedRange<Double>]) {
        if let l = views.last, l.far - far < max(1.5, far * 0.06) { return }
        let c = camera.view(spot), f = picture.focal
        guard c.z > 5 else { return }
        let x = Double(picture.width) / 2 + f * c.x / c.z, y = Double(picture.height) / 2 - f * c.y / c.z, wide = f * 9 / c.z, high = f * 3.2 / c.z + 4
        guard x > -1e4, x < 1e4, y > -1e4, y < 1e4 else { return }
        let left = max(0, Int(x - wide)), right = min(picture.width, Int(x + wide)), top = max(0, Int(y - high)), bottom = min(picture.height, Int(y + high))
        guard right - left > 40, bottom - top > 8 else { return }
        var tones = [UInt8](repeating: 0, count: (right - left) * (bottom - top))
        tones.withUnsafeMutableBufferPointer { t in
            for j in 0..<(bottom - top) { (t.baseAddress! + j * (right - left)).update(from: picture.luma + (top + j) * picture.row + left, count: right - left) }
        }
        views.append(View(camera: camera, left: left, top: top, width: right - left, height: bottom - top, tones: tones, far: far, hidden: hidden))
        if views.count > 8 { views.removeFirst() }
    }

    @inline(__always) private static func tone(_ p: UnsafePointer<UInt8>, _ row: Int, _ x: Double, _ y: Double) -> Double {
        let i = Int(x), j = Int(y), a = x - Double(i), b = y - Double(j), q = p + j * row + i
        let above = Double(q[0]) * (1 - a) + Double(q[1]) * a, below = Double(q[row]) * (1 - a) + Double(q[row + 1]) * a
        return above * (1 - b) + below * b
    }
}
