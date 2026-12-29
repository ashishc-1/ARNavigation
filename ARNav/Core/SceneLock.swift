import CoreVideo
import simd

/// Brightness of a camera frame, read in small averaged blocks.
struct LumaFrame {
    let luma: UnsafePointer<UInt8>
    let width, height, row: Int
    /// Pixels per radian at the middle.
    let focal: Double
    /// Frame pixels to one step of the fine and the coarse look: the same angle whatever the camera's resolution.
    let fine: Int
    var coarse: Int { fine * 3 }

    init(luma: UnsafePointer<UInt8>, width: Int, height: Int, row: Int, focal: Double) {
        (self.luma, self.width, self.height, self.row, self.focal) = (luma, width, height, row, focal)
        fine = max(1, Int((focal / 455).rounded()))
    }

    /// Averages of `box` by `box` pixels, `count` each way, the first centred on `x`, `y`. Nil outside the frame.
    func read(_ box: Int, x: Int, y: Int, count: Int, into out: UnsafeMutablePointer<Float>) -> Bool {
        let left = x - box / 2, top = y - box / 2, span = box * count
        guard left >= 0, top >= 0, left + span <= width, top + span <= height else { return false }
        // Big blocks are sampled at every other pixel; that is plenty to tell where things are.
        let step = box > 3 ? 2 : 1, n = (box + step - 1) / step, scale = 1 / Float(n * n)
        for j in 0..<count {
            for i in 0..<count {
                var p = luma + (top + j * box) * row + left + i * box, sum = 0
                for _ in 0..<n {
                    for k in 0..<n { sum += Int(p[k * step]) }
                    p += row * step
                }
                out[j * count + i] = Float(sum) * scale
            }
        }
        return true
    }
}

/// Where the camera is in the still world and which way it looks. The world's axes are metres right, ahead and up as
/// the odometer has them; the camera's are right, up and out through the lens.
struct CameraPlace {
    var at: SIMD3<Double>
    /// Turns the world's axes into the camera's.
    var turn: simd_double3x3

    init(at: SIMD3<Double>, facing: Double, pitch: Double, roll: Double) {
        self.at = at
        let s = sin(facing), c = cos(facing)
        let ahead = SIMD3(s, c, 0), right = SIMD3(c, -s, 0), up = SIMD3(0.0, 0, 1)
        let out = ahead * cos(pitch) + up * sin(pitch), v = up * cos(pitch) - ahead * sin(pitch)
        turn = simd_double3x3(rows: [right * cos(roll) - v * sin(roll), v * cos(roll) + right * sin(roll), out])
    }

    func view(_ p: SIMD3<Double>) -> SIMD3<Double> { turn * (p - at) }
    func world(_ c: SIMD3<Double>) -> SIMD3<Double> { at + c * turn }
    /// The way it looks over the ground, clockwise radians.
    var facing: Double { atan2(turn[0][2], turn[1][2]) }

    /// Turned by small angles as felt by the camera: to the right, upward, and clockwise about the lens.
    mutating func rotate(yaw a: Double, pitch b: Double, roll g: Double) {
        let y = simd_double3x3(rows: [SIMD3(cos(a), 0, -sin(a)), SIMD3(0, 1, 0), SIMD3(sin(a), 0, cos(a))])
        let p = simd_double3x3(rows: [SIMD3(1, 0, 0), SIMD3(0, cos(b), -sin(b)), SIMD3(0, sin(b), cos(b))])
        let r = simd_double3x3(rows: [SIMD3(cos(g), -sin(g), 0), SIMD3(sin(g), cos(g), 0), SIMD3(0, 0, 1)])
        turn = r * p * y * turn
    }

    /// Takes out what rounding has bent.
    mutating func straighten() {
        let t = turn.transpose, out = simd_normalize(t[2]), right = simd_normalize(t[0] - out * simd_dot(t[0], out))
        turn = simd_double3x3(rows: [right, simd_cross(right, out), out])
    }
}

/// Follows small still spots of the picture from frame to frame, works out how far away they are, and from that how the
/// camera really moved: to a fraction of a pixel, where gyro and speed alone wander off by metres. Gyro and speed say
/// where to look, and carry on alone where nothing can be followed.
struct SceneLock {
    private struct Spot {
        /// Where the camera stood when the spot was first seen, and the way to it: right, up and one metre ahead.
        var from, way: SIMD3<Double>
        /// One over its distance, and how unsure that is.
        var near, doubt: Double
        /// What it looks like, coarse and fine, and how far off it was then.
        var coarse, fine: Patch
        var looked: Double
        var strikes = 0
        var seen = SIMD2<Double>.zero, found = false
    }

    /// A piece of the picture, nine steps square, ready to be found again.
    private struct Patch {
        var tone = [Float](repeating: 0, count: 81), dx = [Float](repeating: 0, count: 81), dy = [Float](repeating: 0, count: 81)
        var energy: Float = 0
        /// The inverse of how it changes when moved.
        var a: Float = 0, b: Float = 0, c: Float = 0, tx: Float = 0, ty: Float = 0
    }

    private(set) var camera: CameraPlace?
    /// How many spots agreed on the last move.
    private(set) var agreed = 0
    /// Radians a second by which the gyro is off.
    private(set) var gyroOff = 0.0
    /// Seconds of good looks it has been learned from.
    private var gyroKnown = 0.0
    private var spots: [Spot] = []
    private var cell = 0
    private static let most = 56
    private static let columns = 12, rows = 6

    mutating func reset() { camera = nil; spots = []; agreed = 0; cell = 0; moved = 0; waited = 0 }

    /// How far it has moved by its sensors since the last picture, and for how long.
    private var moved = 0.0, waited = 0.0
    private var tilt = CameraPose()
    /// The parts of the picture taken up by vehicles, as metres right and up for every metre ahead.
    private var cars: [(left: Double, right: Double, top: Double, bottom: Double)] = []
    private func moves(_ p: SIMD2<Double>) -> Bool { cars.contains { p.x > $0.left && p.x < $0.right && p.y < $0.top && p.y > $0.bottom } }

    mutating func start(pose: CameraPose, facing: Double) {
        reset()
        tilt = pose
        camera = CameraPlace(at: SIMD3(0, 0, pose.height), facing: facing, pitch: pose.pitch, roll: pose.roll)
    }

    /// Moves on by the car's sensors alone: metres right and ahead as it faced before, then clockwise radians.
    mutating func carry(right: Double, ahead: Double, turned: Double, dt: Double) {
        guard var now = camera else { return }
        // Along the road, however the camera is tilted.
        let level = CameraPlace(at: .zero, facing: 0, pitch: tilt.pitch, roll: tilt.roll).turn
        now.at += level * SIMD3(right, ahead, 0) * now.turn
        let a = turned + gyroOff * dt
        now.turn = level * simd_double3x3(rows: [SIMD3(cos(a), -sin(a), 0), SIMD3(sin(a), cos(a), 0), SIMD3(0, 0, 1)]) * level.transpose * now.turn
        camera = now
        moved += (right * right + ahead * ahead).squareRoot()
        waited += dt
    }

    /// Takes in the next picture, after `carry` has brought the camera to its moment. `pose` is what the rest of the app
    /// believes: it gives the start, and the distance of the road for spots not yet measured. `vehicles` are metres right of and ahead of the car; what moves shows nothing.
    mutating func follow(_ picture: LumaFrame, pose: CameraPose, facing: Double, vehicles: [SIMD2<Double>] = []) {
        defer { tilt = pose; moved = 0; waited = 0 }
        if camera == nil { start(pose: pose, facing: facing) }
        guard var now = camera, waited > 0 else { return }
        now.rotate(yaw: 0, pitch: pose.pitch - tilt.pitch, roll: pose.roll - tilt.roll)
        cars = vehicles.filter { $0.y > 2 }.map { v in
            (left: (v.x - 1.1) / v.y, right: (v.x + 1.1) / v.y, top: (1.8 - pose.height) / v.y - tan(pose.pitch), bottom: -(pose.height + 0.3) / v.y - tan(pose.pitch))
        }
        let guess = now
        look(picture, from: now)
        let yaw = settle(&now, picture.focal)
        now.straighten()
        // When most of what was found disagrees, it was the wrong things: then the sensors know better.
        guard agreed >= max(5, spots.reduce(0) { $0 + ($1.found ? 1 : 0) } * 2 / 5), now.at.x.isFinite, now.turn[0].x.isFinite else {
            camera = guess
            agreed = 0
            for i in spots.indices { spots[i].strikes += 1 }
            spots.removeAll { $0.strikes > 5 }
            find(picture, pose, many: 12)
            return
        }
        camera = now
        if agreed > 12 {
            // An average over the last seconds: one look's difference says little about the gyro.
            gyroKnown = min(4, gyroKnown + waited)
            gyroOff = max(-0.08, min(0.08, gyroOff + max(-0.05, min(0.05, yaw / waited)) * waited / (gyroKnown + 0.3)))
        }
        measure(now, picture, pose)
        find(picture, pose, many: spots.count < Self.most * 2 / 3 ? 12 : 4)
    }

    // MARK: Finding the spots again

    private mutating func look(_ picture: LumaFrame, from now: CameraPlace) {
        let f = picture.focal, cx = Double(picture.width) / 2, cy = Double(picture.height) / 2
        withUnsafeTemporaryAllocation(of: Float.self, capacity: 27 * 27) { room in
            for i in spots.indices {
                spots[i].found = false
                let h = now.turn * (spots[i].way + (spots[i].from - now.at) * spots[i].near)
                guard h.z > 0.05 else { spots[i].strikes = 9; continue }
                // Closer than when it was learned, it is that much larger.
                let size = max(0.6, min(1.7, spots[i].looked / (h.z / spots[i].near)))
                var x = cx + f * h.x / h.z, y = cy - f * h.y / h.z
                guard let rough = Self.match(spots[i].coarse, picture, picture.coarse, size, &x, &y, room.baseAddress!, 21), rough > 0.6,
                      let good = Self.match(spots[i].fine, picture, picture.fine, size, &x, &y, room.baseAddress!, 19), good > 0.8 else { continue }
                spots[i].seen = SIMD2((x - cx) / f, (cy - y) / f)
                spots[i].found = !moves(spots[i].seen)
            }
        }
    }

    /// Slides a patch over the picture until it fits. Returns how alike they are, 1 at best.
    private static func match(_ p: Patch, _ picture: LumaFrame, _ box: Int, _ size: Double, _ x: inout Double, _ y: inout Double,
                              _ room: UnsafeMutablePointer<Float>, _ count: Int) -> Float? {
        guard p.energy > 0, x > 0, y > 0, x < Double(picture.width), y < Double(picture.height) else { return nil }
        let left = Int(x.rounded()) - count / 2 * box, top = Int(y.rounded()) - count / 2 * box
        guard picture.read(box, x: left, y: top, count: count, into: room) else { return nil }
        // Place of the patch's middle within what was read, in steps. A block's value belongs to its middle.
        let middle = Double(box / 2) - Double(box - 1) / 2
        var u = Float((x - Double(left) + middle) / Double(box)), v = Float((y - Double(top) + middle) / Double(box))
        let s = Float(size), reach = 4 * s, last = Float(count - 1) - 0.01
        var likeness: Float = 0
        for round in 0..<8 {
            guard u - reach >= 0, v - reach >= 0, u + reach < last, v + reach < last else { return nil }
            var sum: Float = 0, square: Float = 0, cross: Float = 0, gx: Float = 0, gy: Float = 0, k = 0
            p.tone.withUnsafeBufferPointer { tone in p.dx.withUnsafeBufferPointer { dx in p.dy.withUnsafeBufferPointer { dy in
                for j in -4...4 {
                    let b = v + Float(j) * s, r = Int(b), fb = b - Float(r)
                    for i in -4...4 {
                        let a = u + Float(i) * s, q = Int(a), fa = a - Float(q), at = room + r * count + q
                        let above = at[0] + (at[1] - at[0]) * fa, below = at[count] + (at[count + 1] - at[count]) * fa
                        let t = above + (below - above) * fb
                        sum += t; square += t * t; cross += t * tone[k]; gx += t * dx[k]; gy += t * dy[k]
                        k += 1
                    }
                }
            } } }
            let spread = square - sum * sum / 81
            guard spread > 1 else { return nil }
            likeness = cross / (spread * p.energy).squareRoot()
            // The slopes have no mean, so the overall brightness drops out; the contrast is evened out too.
            let gain = (p.energy / spread).squareRoot(), ex = gx * gain - p.tx, ey = gy * gain - p.ty
            let mx = (p.a * ex + p.b * ey) * s, my = (p.b * ex + p.c * ey) * s
            u -= mx; v -= my
            if abs(mx) + abs(my) < 0.02 || round == 7 { break }
        }
        guard u.isFinite, v.isFinite else { return nil }
        x = Double(left) - middle + Double(u) * Double(box)
        y = Double(top) - middle + Double(v) * Double(box)
        return likeness
    }

    // MARK: Working out the move

    /// The camera's place that fits what was found best, starting from the sensors' and not straying from it
    /// without reason. Returns how much further right it looks than they said.
    private mutating func settle(_ now: inout CameraPlace, _ focal: Double) -> Double {
        let found = spots.indices.filter { spots[$0].found }
        agreed = 0
        guard found.count > 4 else { return 0 }
        // Sensor doubts: yaw, pitch, roll, then right, up, ahead.
        let doubts = [0.004, 0.005, 0.004, 0.002 + moved * 0.04, 0.002 + moved * 0.05, 0.002 + moved * 0.12]
        let pixel = 0.6 / focal
        var gone = [Double](repeating: 0, count: 6), m = [Double](repeating: 0, count: 36), v = [Double](repeating: 0, count: 6)
        for round in 0..<5 {
            for i in 0..<36 { m[i] = 0 }
            for i in 0..<6 { m[i * 7] = 1 / (doubts[i] * doubts[i]); v[i] = -gone[i] / (doubts[i] * doubts[i]) }
            agreed = 0
            for i in found {
                let s = spots[i], apart = now.turn * (s.from - now.at), h = now.turn * s.way + apart * s.near
                guard h.z > 0.05 else { continue }
                let x = h.x / h.z, y = h.y / h.z, n = s.near / h.z, r = s.seen - SIMD2(x, y)
                let jn = SIMD2(apart.x - x * apart.z, apart.y - y * apart.z) / h.z
                // Not knowing how far off it is blurs it along one line; across that line it still counts in full.
                let own = pixel * pixel, blur = s.doubt * s.doubt, k = blur / (own + blur * simd_length_squared(jn))
                func weigh(_ a: SIMD2<Double>) -> SIMD2<Double> { (a - jn * (k * simd_dot(jn, a))) / own }
                let wr = weigh(r), off = simd_dot(r, wr), w = 1 / (1 + off / 6)
                if off < 9 { agreed += 1 }
                let j = [SIMD2(-1 - x * x, -x * y), SIMD2(-x * y, -1 - y * y), SIMD2(-y, x), SIMD2(-n, 0), SIMD2(0, -n), SIMD2(x * n, y * n)]
                for a in 0..<6 {
                    let wa = weigh(j[a]) * w
                    v[a] += simd_dot(wa, r)
                    for b in a..<6 { m[a * 6 + b] += simd_dot(wa, j[b]) }
                }
            }
            let d = Self.solve(&m, v)
            for i in 0..<6 { gone[i] += d[i] }
            now.at += SIMD3(d[3], d[4], d[5]) * now.turn
            now.rotate(yaw: d[0], pitch: d[1], roll: d[2])
            if round > 0, d.reduce(0, { $0 + abs($1) }) < 1e-5 { break }
        }
        return gone[0]
    }

    /// Solves the symmetric system whose upper half is in `m`.
    private static func solve(_ m: inout [Double], _ v: [Double]) -> [Double] {
        var x = v
        for i in 0..<6 {
            for j in i..<6 {
                var s = m[i * 6 + j]
                for k in 0..<i { s -= m[k * 6 + i] * m[k * 6 + j] }
                m[i * 6 + j] = i == j ? max(s, 1e-12).squareRoot() : s / m[i * 7]
            }
        }
        for i in 0..<6 { for k in 0..<i { x[i] -= m[k * 6 + i] * x[k] }; x[i] /= m[i * 7] }
        for i in (0..<6).reversed() { for k in (i + 1)..<6 where k < 6 { x[i] -= m[i * 6 + k] * x[k] }; x[i] /= m[i * 7] }
        return x
    }

    // MARK: Distances

    /// With the camera's move known, every spot shows better how far away it is. Those that do not stand still are dropped.
    private mutating func measure(_ now: CameraPlace, _ picture: LumaFrame, _ pose: CameraPose) {
        let f = picture.focal, own = pow(0.7 / f, 2)
        let level = GroundProjector(viewSize: CGSize(width: picture.width, height: picture.height), focal: f, pose: pose)
        for i in spots.indices {
            guard spots[i].found else { spots[i].strikes += 1; continue }
            var s = spots[i]
            let apart = now.turn * (s.from - now.at), h = now.turn * s.way + apart * s.near
            let at = SIMD2(h.x, h.y) / h.z, r = s.seen - at, jn = SIMD2(apart.x - at.x * apart.z, apart.y - at.y * apart.z) / h.z
            let blur = s.doubt * s.doubt, l = simd_length_squared(jn), k = blur / (own + blur * l)
            let off = (simd_length_squared(r) - k * pow(simd_dot(jn, r), 2)) / own
            if off > 12 { s.strikes += 2 } else {
                s.near = max(0.0005, s.near + k * simd_dot(jn, r) * (off < 4 ? 1 : 0.4))
                s.doubt = max(0.01 * s.near + 0.0001, (blur * (1 - k * l)).squareRoot())
                s.strikes = max(0, s.strikes - 1)
                let z = (now.turn * s.way + (now.turn * (s.from - now.at)) * s.near).z / s.near
                // Grown noticeably, it is learned anew, so it always looks like its picture.
                if s.looked / z > 1.18 || s.looked / z < 0.85 {
                    let x = Double(picture.width) / 2 + f * s.seen.x, y = Double(picture.height) / 2 - f * s.seen.y
                    if !Self.learn(&s, picture, x, y) { s.strikes = 9 } else { s.looked = z }
                }
                // Nothing that stands still lies below the road: this is a vehicle, or its reflection.
                let x = Double(picture.width) / 2 + f * s.seen.x, y = Double(picture.height) / 2 - f * s.seen.y
                if let road = level.groundDistance(x: x, y: y), road < 60, s.near + 2 * s.doubt < 0.6 / road { s.strikes = 9 }
            }
            spots[i] = s
        }
        spots.removeAll { $0.strikes > 5 }
    }

    /// Takes the picture of a spot, both ways.
    private static func learn(_ s: inout Spot, _ picture: LumaFrame, _ x: Double, _ y: Double) -> Bool {
        withUnsafeTemporaryAllocation(of: Float.self, capacity: 14 * 14) { room in
            guard let c = patch(picture, picture.coarse, x, y, room.baseAddress!), let f = patch(picture, picture.fine, x, y, room.baseAddress!) else { return false }
            s.coarse = c
            s.fine = f
            return true
        }
    }

    private static func patch(_ picture: LumaFrame, _ box: Int, _ x: Double, _ y: Double, _ room: UnsafeMutablePointer<Float>) -> Patch? {
        let n = 13, left = Int(x.rounded()) - n / 2 * box, top = Int(y.rounded()) - n / 2 * box
        guard picture.read(box, x: left, y: top, count: n, into: room) else { return nil }
        let middle = Double(box / 2) - Double(box - 1) / 2
        let u = Float((x - Double(left) + middle) / Double(box)), v = Float((y - Double(top) + middle) / Double(box))
        func at(_ i: Int, _ j: Int) -> Float {
            let a = u + Float(i), b = v + Float(j), q = min(n - 2, max(0, Int(a))), r = min(n - 2, max(0, Int(b))), fa = a - Float(q), fb = b - Float(r), p = room + r * n + q
            let above = p[0] + (p[1] - p[0]) * fa, below = p[n] + (p[n + 1] - p[n]) * fa
            return above + (below - above) * fb
        }
        var out = Patch(), mean: Float = 0, mx: Float = 0, my: Float = 0
        for j in 0..<9 {
            for i in 0..<9 {
                let k = j * 9 + i, t = at(i - 4, j - 4)
                out.tone[k] = t; mean += t / 81
                out.dx[k] = (at(i - 3, j - 4) - at(i - 5, j - 4)) / 2; mx += out.dx[k] / 81
                out.dy[k] = (at(i - 4, j - 3) - at(i - 4, j - 5)) / 2; my += out.dy[k] / 81
            }
        }
        var xx: Float = 0, xy: Float = 0, yy: Float = 0
        for k in 0..<81 {
            out.tone[k] -= mean; out.dx[k] -= mx; out.dy[k] -= my
            out.energy += out.tone[k] * out.tone[k]
            xx += out.dx[k] * out.dx[k]; xy += out.dx[k] * out.dy[k]; yy += out.dy[k] * out.dy[k]
            out.tx += out.tone[k] * out.dx[k]; out.ty += out.tone[k] * out.dy[k]
        }
        let det = xx * yy - xy * xy
        guard det > 1, out.energy > 30 else { return nil }
        out.a = yy / det; out.b = -xy / det; out.c = xx / det
        return out
    }

    // MARK: New spots

    /// Looks for something worth following in the parts of the picture that have too little, a few parts at a time.
    private mutating func find(_ picture: LumaFrame, _ pose: CameraPose, many: Int) {
        guard let now = camera, spots.count < Self.most else { return }
        let f = picture.focal, w = Double(picture.width), h = Double(picture.height), box = picture.coarse, n = 27
        let level = GroundProjector(viewSize: CGSize(width: picture.width, height: picture.height), focal: f, pose: pose)
        let horizon = h / 2 + f * tan(pose.pitch)
        // From well above the horizon down to the road some metres ahead.
        let top = max(Double(box * 8), horizon - f * 0.3), bottom = min(h - Double(box * 8), horizon + f * 0.17)
        guard bottom > top + Double(n * box) / 2 else { return }
        var tries = 0
        withUnsafeTemporaryAllocation(of: Float.self, capacity: n * n) { room in
            let p = room.baseAddress!
            while tries < many {
                tries += 1
                cell = (cell + 29) % (Self.columns * Self.rows)
                let c = cell % Self.columns, r = cell / Self.columns
                let wide = w / Double(Self.columns), high = (bottom - top) / Double(Self.rows), left = Double(c) * wide, up = top + Double(r) * high
                let taken = spots.contains { s in
                    let x = w / 2 + f * s.seen.x, y = h / 2 - f * s.seen.y
                    return x >= left && x < left + wide && y >= up && y < up + high
                }
                guard !taken, picture.read(box, x: Int(left + wide / 2) - n / 2 * box, y: Int(up + high / 2) - n / 2 * box, count: n, into: p) else { continue }
                let i0 = max(2, n / 2 - Int(wide / 2) / box), i1 = min(n - 3, n / 2 + Int(wide / 2) / box)
                let j0 = max(2, n / 2 - Int(high / 2) / box), j1 = min(n - 3, n / 2 + Int(high / 2) / box)
                guard i0 <= i1, j0 <= j1 else { continue }
                var best: (value: Float, i: Int, j: Int) = (24, 0, 0)
                for j in j0...j1 {
                    for i in i0...i1 {
                        var xx: Float = 0, xy: Float = 0, yy: Float = 0
                        for b in -1...1 { for a in -1...1 {
                            let q = p + (j + b) * n + i + a, dx = q[1] - q[-1], dy = q[n] - q[-n]
                            xx += dx * dx; xy += dx * dy; yy += dy * dy
                        } }
                        // The weaker of its two directions decides: an edge can slide along itself.
                        let value = ((xx + yy) - ((xx - yy) * (xx - yy) + 4 * xy * xy).squareRoot()) / 2 / 9
                        if value > best.value { best = (value, i, j) }
                    }
                }
                guard best.i > 0 else { continue }
                let x = left + wide / 2 + Double((best.i - n / 2) * box), y = up + high / 2 + Double((best.j - n / 2) * box)
                var s = Spot(from: now.at, way: SIMD3((x - w / 2) / f, (h / 2 - y) / f, 1) * now.turn, near: 0.02, doubt: 0.02, coarse: Patch(), fine: Patch(), looked: 1)
                // Below the horizon it is no further than the road there.
                if let road = level.groundDistance(x: x, y: y), road < 80 { s.near = 1.1 / road; s.doubt = 0.3 / road + 0.003 }
                s.looked = 1 / s.near
                s.seen = SIMD2((x - w / 2) / f, (h / 2 - y) / f)
                guard !moves(s.seen), Self.learn(&s, picture, x, y) else { continue }
                spots.append(s)
                if spots.count >= Self.most { return }
            }
        }
    }
}

extension LumaFrame {
    /// Calls `body` with the brightness of a camera frame.
    static func of(_ frame: CVPixelBuffer, focal: Double, _ body: (LumaFrame) -> Void) {
        guard CVPixelBufferGetPlaneCount(frame) == 2 else { return }
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(frame, 0) else { return }
        body(LumaFrame(luma: UnsafePointer(base.assumingMemoryBound(to: UInt8.self)), width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame),
                     row: CVPixelBufferGetBytesPerRowOfPlane(frame, 0), focal: focal))
    }
}
