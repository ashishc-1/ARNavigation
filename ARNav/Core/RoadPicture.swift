import Foundation
import CoreGraphics
import CoreLocation
import simd

/// A picture from above of one junction on the route: where paint shows on the ground, and the lane the turn comes out in.
struct RoadPicture {
    /// Metres between grid points, for the picture and for what the camera sees.
    static let step = 0.2
    /// The middle of the picture is the start of the new road.
    let corner: RouteCorner
    /// Metres from the middle to each edge, and grid points along a side.
    let half: Double, count: Int
    /// How much each spot stands out from the road around it, as a share of the road's brightness. Row 0 is south.
    let paint: [Float], squares: [Float]
    /// How yellow each spot is: grey road is not, yellow lines, dirt, dry grass and medians are.
    private let tint: [Float], bright: [Float]
    /// The lane of the new road, right of the map's line at the corner, and how much it slants off the map's way.
    /// `known` when the map leaves no doubt where it is.
    /// `more` lanes lie beyond it, further into the road.
    struct Lane { var right = 0.0, slant = 0.0, known = false, more = 0 }
    var lane: Lane

    /// `colour` gives red, green and blue, 0 to 255, at metres east and north of the start of the new road.
    init(corner: RouteCorner, half: Double, colour: (Double, Double) -> SIMD3<Float>) {
        self.corner = corner
        self.half = half
        let n = Int(2 * half / Self.step)
        count = n
        // Yellow paint counts as bright, so blue is left out.
        var bright = [Float](repeating: 0, count: n * n), tint = bright
        for r in 0..<n { for c in 0..<n {
            let q = colour((Double(c) + 0.5) * Self.step - half, (Double(r) + 0.5) * Self.step - half)
            bright[r * n + c] = min(q.x, q.y)
            tint[r * n + c] = (q.x + q.y) / 2 - q.z
        } }
        paint = Self.stripes(bright, width: n, height: n)
        squares = paint.map { $0 * $0 }
        self.tint = tint
        self.bright = bright
        lane = Lane(right: RouteCorner.usualShift(corner.angle))
    }

    /// How bright and how yellow a spot is, by metres east and north of the picture's middle. Nil outside it.
    func colour(at p: SIMD2<Double>) -> (bright: Float, tint: Float)? {
        let c = Int((p.x + half) / Self.step), r = Int((p.y + half) / Self.step)
        guard p.x > -half, p.y > -half, c < count, r < count else { return nil }
        return (bright[r * count + c], tint[r * count + c])
    }

    /// Metres from the edge of a road to the middle of the lane beside it.
    static let halfLane = 1.9

    /// The left edge of a road: in America always a yellow line, a kerb with a median behind it, or dirt, all yellower than the
    /// road. A map's own line can lie metres beside the real lanes; this edge does not. `lane` is where the map has the leftmost
    /// lane, one spot a metre. Returns how far right of it the edge lies halfway along (so mostly less than 0), and how much
    /// further right with every metre.
    func leftEdge(along lane: [(at: SIMD2<Double>, right: SIMD2<Double>)]) -> (right: Double, slant: Double)? { edge(along: lane, side: -1) }

    /// The right edge of a road, `lane` being the map's rightmost lane. Trees hang over this side, and cars park along it, so only
    /// an edge that is clear and looks the same all along counts: a kerb, a verge, or the paint of a bicycle lane.
    func rightEdge(along lane: [(at: SIMD2<Double>, right: SIMD2<Double>)]) -> (right: Double, slant: Double)? {
        edge(along: lane.map { ($0.at, -$0.right) }, side: 1).map { (-$0.right, -$0.slant) }
    }

    /// Seen from the lane, the edge lies on its left; for a right edge everything is turned round.
    private func edge(along lane: [(at: SIMD2<Double>, right: SIMD2<Double>)], side: Int) -> (right: Double, slant: Double)? {
        guard lane.count >= 16 else { return nil }
        let step = Self.step, reach = 50, wide = 2 * reach + 1, middle = Double(lane.count) / 2
        // Colours across the road for every metre of it, summed up from the left for quick means.
        var sums = [Float](repeating: 0, count: lane.count * (wide + 1))
        for (i, l) in lane.enumerated() { for k in 0..<wide {
            let p = l.at + l.right * (Double(k - reach) * step), c = Int((p.x + half) / step), r = Int((p.y + half) / step)
            guard c >= 0, r >= 0, c < count, r < count else { return nil }
            sums[i * (wide + 1) + k + 1] = sums[i * (wide + 1) + k] + tint[r * count + c]
        } }
        func mean(_ i: Int, _ a: Int, _ b: Int) -> Float { (sums[i * (wide + 1) + b] - sums[i * (wide + 1) + a]) / Float(b - a) }
        // For every place the slant at which just outside is clearest yellower than just inside.
        var best: [Int: (value: Float, slant: Double, step: Float)] = [:]
        for t in -6...6 { for k in (side < 0 ? -32 : -36)...3 {
            let slant = Double(t) * 0.02
            var sum: Float = 0, whole: Float = 0, hits = 0
            for i in lane.indices {
                let e = k + reach + Int((slant * (Double(i) - middle) / step).rounded())
                guard e >= 4, e + 11 <= wide else { continue }
                let d = mean(i, e - 4, e) - mean(i, e + 2, e + 11)
                sum += max(-14, min(14, d))
                whole += max(-14, min(80, d))
                if d > 2 { hits += 1 }
            }
            let v = sum / Float(lane.count), w = whole / Float(lane.count)
            guard v > 3, Double(hits) > 0.65 * Double(lane.count) else { continue }
            if let b = best[k], (v, w) <= (b.value, b.step) { continue }
            best[k] = (v, slant, w)
        } }
        // Of several, the one nearest to where the map would have it; a clear one counts more.
        let peaks = best.filter { k, b in !best.contains { abs($0.key - k) < 5 && $0.value.value > b.value } }
        func cost(_ k: Int, _ v: Float) -> Double { abs(Double(k) * step + Self.halfLane) - 0.12 * Double(min(v, 10)) }
        /// How much the brightness just outside varies along the road, as a share of it: little beside a kerb, a lot under trees.
        func uneven(_ k: Int, _ slant: Double) -> Double {
            let tones = lane.indices.map { i -> Double in
                let e = Double(k) * step + slant * (Double(i) - middle)
                return (1...5).reduce(0) { sum, d in
                    let p = lane[i].at + lane[i].right * (e - Double(d) * step), c = Int((p.x + half) / step), r = Int((p.y + half) / step)
                    return sum + (c >= 0 && r >= 0 && c < count && r < count ? Double(bright[r * count + c]) : 0) / 5
                }
            }
            let mean = tones.reduce(0, +) / Double(tones.count)
            return (tones.reduce(0) { $0 + ($1 - mean) * ($1 - mean) } / Double(tones.count)).squareRoot() / max(1, mean)
        }
        let clear = side < 0 ? peaks : peaks.filter { $0.value.value > 7.5 && abs($0.value.slant) < 0.11 && uneven($0.key, $0.value.slant) < 0.12 }
        guard let peak = side < 0 ? clear.min(by: { cost($0.key, $0.value.value) < cost($1.key, $1.value.value) }) : clear.max(by: { $0.value.value < $1.value.value }) else { return nil }
        // Beside dirt or grass many places in a row look clear enough. The edge is where the step in colour is whole.
        func around(_ side: Int) -> [Int] { Array(sequence(first: peak.key) { $0 + side }.prefix { abs($0 - peak.key) <= 12 && best[$0]?.value ?? 0 > peak.value.value * 0.9 }) }
        let near = Set(around(-1) + around(1)), most = near.compactMap { best[$0]?.step }.max() ?? 0
        let sharp = near.filter { best[$0]!.step > most * 0.97 }, slants = sharp.map { best[$0]!.slant }
        return (Double(sharp.reduce(0, +)) / Double(sharp.count) * step, slants.reduce(0, +) / Double(slants.count))
    }

    /// Bright things too narrow to be cars, roofs or pavement: what is lost by wiping them out and filling back in.
    /// Unknown spots are NaN and stay so.
    static func stripes(_ v: [Float], width w: Int, height h: Int) -> [Float] {
        func pass(_ a: [Float], across: Bool, low: Bool) -> [Float] {
            var out = a
            for r in 0..<h { for c in 0..<w where a[r * w + c].isFinite {
                var m = a[r * w + c]
                for d in -2...2 {
                    let x = across ? c + d : c, y = across ? r : r + d
                    guard x >= 0, y >= 0, x < w, y < h, case let q = a[y * w + x], q.isFinite else { continue }
                    m = low ? min(m, q) : max(m, q)
                }
                out[r * w + c] = m
            } }
            return out
        }
        let floor = pass(pass(pass(pass(v, across: true, low: true), across: false, low: true), across: true, low: false), across: false, low: false)
        return zip(v, floor).map { a, b in a.isFinite ? min(0.3, max(0, a - b) / max(25, b - 10)) : .nan }
    }
}

/// Where the car is on a picture from above, found by laying the paint the camera sees on the paint in the picture.
/// The last few metres of road are put together to a small map first: one look shows a stop line or an arrow only in part.
/// Every place near where GPS puts the car gathers evidence as the car drives on, so a road with nothing but dashes
/// stays undecided until an arrow or a stop line settles it.
struct PicturePlace {
    let picture: RoadPicture
    /// Headings tried, radians beside the one the compass gives.
    private static let turns = [-0.03, 0, 0.03]
    /// Metres GPS is usually off, each way, with the map's help.
    static let gps = 3.5
    private static let reach = 50, wide = 2 * reach + 1
    /// Metres of road put together, and metres after which old evidence has mostly faded: the odometer drifts.
    private static let kept = 12.0, memory = 60.0
    /// For each heading: the middle of the places tried, moving with the car, and the evidence for those around it.
    private var base: [SIMD2<Double>], score: [[Float]]
    private(set) var last: SIMD2<Double>, north: Double, guess: SIMD2<Double>
    private var gone = 0.0, driven = 2.0
    /// Looks at the road just driven, in the odometer's frame.
    private var looks: [(gone: Double, spots: [Spot])] = []
    /// The likeliest place of the car, metres east and north of the picture's middle, what turns the odometer's frame to
    /// north there, and how likely the place is right to within a metre.
    private(set) var car: SIMD2<Double>, turn: Double, sure = 0.0
    /// The middle of all places it may be, and how far they spread across the new road: what the turn's end depends on.
    private(set) var middle: SIMD2<Double>, spread = 99.0
    /// The same for every direction: how the places spread east and north.
    private(set) var spreads = simd_double2x2(diagonal: SIMD2(repeating: 99 * 99))
    /// How sure `guess` is, as one over the square of its error, east and north.
    private var hold = simd_double2x2(diagonal: SIMD2(repeating: 1 / (gps * gps)))
    /// How many looks in a row have found it equally far from the new road.
    private(set) var agreed = 0
    /// GPS is part of the guess, so the middle is worth more than GPS alone long before the place is certain.
    var isTrusted: Bool { spread < 2.4 && agreed > 0 }

    init(_ picture: RoadPicture, car: SIMD2<Double>, turn: Double, here: SIMD2<Double>) {
        self.picture = picture
        self.car = car
        middle = car
        self.turn = turn
        guess = car
        north = turn
        last = here
        base = Self.turns.map { _ in car }
        score = Self.turns.map { _ in [Float](repeating: 0, count: Self.wide * Self.wide) }
    }

    /// Follows the car to `here`, the odometer's place. `guess` is where GPS and the map have it by now.
    mutating func move(to here: SIMD2<Double>, guess: SIMD2<Double>, sure hold: simd_double2x2? = nil, turn now: Double) {
        if let hold { self.hold = hold }
        let step = here - last
        last = here
        driven += simd_length(step)
        gone += simd_length(step)
        turn += remainder(now - north, 2 * .pi)
        north = now
        self.guess = guess
        for k in Self.turns.indices { base[k] += Self.rotate(step, now + Self.turns[k]) }
        car += Self.rotate(step, turn)
        middle += Self.rotate(step, turn)
    }

    /// A spot of road ahead: its place from the car in the odometer's frame, how much it stands out, and how much it counts.
    struct Spot { var at: SIMD2<Double>, paint: Float, weight: Float }

    /// Puts the looks at the last metres of road together, one spot for every 20 cm. Places are from the car as it is now.
    private func ground() -> [Spot] {
        let step = RoadPicture.step, half = 32.0, n = Int(2 * half / step)
        var sum = [Float](repeating: 0, count: n * n), weight = sum
        for look in looks { for s in look.spots {
            let q = s.at - last, c = Int((q.x + half) / step), r = Int((q.y + half) / step)
            guard c >= 0, r >= 0, c < n, r < n else { continue }
            sum[r * n + c] += s.weight * s.paint
            weight[r * n + c] += s.weight
        } }
        return weight.indices.filter { weight[$0] > 0.05 }.map {
            Spot(at: SIMD2((Double($0 % n) + 0.5) * step - half, (Double($0 / n) + 0.5) * step - half), paint: sum[$0] / weight[$0], weight: min(1, weight[$0]))
        }
    }

    /// Adds one look at the paint ahead. Takes some milliseconds.
    mutating func add(_ fresh: [Spot]) {
        looks.append((gone, fresh.map { Spot(at: $0.at + last, paint: $0.paint, weight: $0.weight) }))
        looks.removeAll { $0.gone < gone - Self.kept }
        let spots = ground(), n = picture.count, w = Self.wide, m = Self.reach
        guard spots.count > 300 else { return }
        centre()
        let whole = spots.reduce(Float(0)) { $0 + $1.weight }, mean = spots.reduce(Float(0)) { $0 + $1.weight * $1.paint } / whole
        let spread = spots.reduce(Float(0)) { $0 + $1.weight * ($1.paint - mean) * ($1.paint - mean) }
        // Little paint in view says little. And standing still tells nothing new.
        let force = 4 * Float(min(4, driven)) * min(1, Float(spots.filter { $0.paint > 0.08 }.count) / 150), fade = Float(exp(-driven / Self.memory))
        for k in Self.turns.indices {
            var paint: [(i: Int, v: Float)] = [], some = paint, part: Float = 0
            for (j, s) in spots.enumerated() {
                let q = base[k] + Self.rotate(s.at, north + Self.turns[k]), c = Int((q.x + picture.half) / RoadPicture.step), r = Int((q.y + picture.half) / RoadPicture.step)
                guard c >= m, r >= m, c < n - m, r < n - m else { continue }
                if s.paint > 0.02 { paint.append(((r - m) * n + c - m, s.paint * s.weight)) }
                // The picture's own mean and spread there hardly change from spot to spot.
                if j % 7 == 0 { some.append(((r - m) * n + c - m, s.weight)); part += s.weight }
            }
            guard part > whole / 14 else { return }
            // Row by row over all places at once, which the processor does many times faster than place by place.
            var sum = [Float](repeating: 0, count: w * w), one = sum, two = sum
            func lay(_ spots: [(i: Int, v: Float)], _ from: [Float], _ to: inout [Float]) {
                from.withUnsafeBufferPointer { p in to.withUnsafeMutableBufferPointer { t in
                    for s in spots { for y in 0..<w {
                        let a = p.baseAddress! + s.i + y * n, b = t.baseAddress! + y * w, v = s.v
                        for x in 0..<w { b[x] += v * a[x] }
                    } }
                } }
            }
            lay(paint, picture.paint, &sum)
            lay(some, picture.paint, &one)
            lay(some, picture.squares, &two)
            var evidence = creep(score[k], along: north + Self.turns[k])
            for i in evidence.indices {
                let middle = one[i] / part, other = max(0, two[i] * whole / part - middle * middle * whole)
                // How well the two agree, -1 to 1. Hardly any paint in the picture there counts as no agreement.
                evidence[i] = evidence[i] * fade + force * (sum[i] - mean * middle * whole) / (spread * (other + 0.0004 * whole)).squareRoot()
            }
            score[k] = evidence
        }
        driven = 0
        settle()
    }

    /// Keeps the places tried around where GPS has the car by now.
    private mutating func centre() {
        let w = Self.wide
        for k in Self.turns.indices {
            let x = Int(((guess.x - base[k].x) / RoadPicture.step).rounded()), y = Int(((guess.y - base[k].y) / RoadPicture.step).rounded())
            guard max(abs(x), abs(y)) > 10 else { continue }
            let old = score[k], least = old.min() ?? 0
            for r in 0..<w { for c in 0..<w {
                let a = r + y, b = c + x
                score[k][r * w + c] = a >= 0 && b >= 0 && a < w && b < w ? old[a * w + b] : least
            } }
            base[k] += SIMD2(Double(x), Double(y)) * RoadPicture.step
        }
    }

    /// Lets the car be a step further on or back than the odometer says, at a price: distance is known to a few percent.
    private func creep(_ old: [Float], along way: Double) -> [Float] {
        let w = Self.wide, long = 0.1 * max(0.3, driven), wide = 0.25 * long
        var steps: [(o: Int, cost: Float)] = []
        for y in -1...1 { for x in -1...1 where x != 0 || y != 0 {
            let on = (Double(x) * sin(way) + Double(y) * cos(way)) * RoadPicture.step, aside = (Double(x) * cos(way) - Double(y) * sin(way)) * RoadPicture.step
            let cost = on * on / (2 * long * long) + aside * aside / (2 * wide * wide)
            if cost < 12 { steps.append((y * w + x, Float(cost))) }
        } }
        guard !steps.isEmpty else { return old }
        var out = old
        for r in 1..<(w - 1) { for c in 1..<(w - 1) {
            let i = r * w + c
            for s in steps { out[i] = max(out[i], old[i + s.o] - s.cost) }
        } }
        return out
    }

    /// Picks the likeliest place: the evidence, with GPS and the compass as a light hand on it.
    private mutating func settle() {
        let w = Self.wide
        func spot(_ k: Int, _ i: Int) -> SIMD2<Double> { base[k] + SIMD2(Double(i % w - Self.reach), Double(i / w - Self.reach)) * RoadPicture.step }
        var whole = score, top: (v: Float, k: Int, i: Int) = (-.infinity, 0, 0)
        for k in Self.turns.indices { for i in whole[k].indices {
            let d = spot(k, i) - guess
            whole[k][i] -= Float(simd_dot(d, hold * d) / 2 + pow(Self.turns[k] / 0.03, 2) / 2)
            if whole[k][i] > top.v { top = (whole[k][i], k, i) }
        } }
        // The middle of what lies within a metre of the best place, and its share of everything.
        let at = spot(top.k, top.i)
        var near = 0.0, all = 0.0, sum = SIMD2<Double>.zero, way = 0.0, whole1 = SIMD2<Double>.zero, side2 = 0.0, square = simd_double2x2(0)
        let b = picture.corner.exit * .pi / 180, across = SIMD2(cos(b), -sin(b))
        for k in Self.turns.indices { for i in whole[k].indices where whole[k][i] > top.v - 12 {
            let p = exp(Double(whole[k][i] - top.v)), q = spot(k, i)
            all += p
            whole1 += q * p
            side2 += pow(simd_dot(q - at, across), 2) * p
            let d = q - at
            square += simd_double2x2(d * d.x, d * d.y) * p
            if simd_length(q - at) < 1 { near += p; sum += q * p; way += Self.turns[k] * p }
        } }
        car = sum / near
        turn = north + way / near
        sure = near / all
        // Which lane of the old road the car is in may stay open: for the turn only the way to the new road counts.
        agreed = abs(simd_dot(whole1 / all - middle, across)) < 1 ? agreed + 1 : 0
        middle = whole1 / all
        spread = max(0, side2 / all - pow(simd_dot(middle - at, across), 2)).squareRoot()
        let m = middle - at
        spreads = square * (1 / all) - simd_double2x2(m * m.x, m * m.y)
    }

    /// A spot of the picture, metres east and north of its middle, in the odometer's frame.
    func ground(_ spot: SIMD2<Double>) -> SIMD2<Double> { last + Self.rotate(spot - middle, -turn) }

    /// The new road's lane laid on the ground, in the odometer's frame.
    var road: (point: SIMD2<Double>, way: Double) {
        let a = picture.corner.exit * .pi / 180, spot = SIMD2(cos(a), -sin(a)) * picture.lane.right
        return (last + Self.rotate(spot - middle, -turn), a + picture.lane.slant - turn)
    }

    /// The road just ahead as seen from above, with only its paint left. Further out than this a tiny error in the
    /// camera's angle moves things by a metre. `bright` is NaN where something other than road is in view.
    static func look(_ p: GroundProjector, bright: (CGPoint) -> Float) -> [(right: Double, ahead: Double, paint: Float)] {
        let w = 70, h = 110, left = -7.0, near = 4.5
        var v = [Float](repeating: .nan, count: w * h)
        for r in 0..<h { for c in 0..<w {
            if let q = p.project(right: left + Double(c) * RoadPicture.step, forward: near + Double(r) * RoadPicture.step) { v[r * w + c] = bright(q) }
        } }
        let paint = RoadPicture.stripes(v, width: w, height: h)
        return paint.indices.filter { paint[$0].isFinite }.map { (left + Double($0 % w) * RoadPicture.step, near + Double($0 / w) * RoadPicture.step, paint[$0]) }
    }

    /// Turns a ground vector clockwise by `a`.
    static func rotate(_ p: SIMD2<Double>, _ a: Double) -> SIMD2<Double> { SIMD2(p.x * cos(a) + p.y * sin(a), p.y * cos(a) - p.x * sin(a)) }
}

extension RoadPicture {
    /// From a square picture with north up. `off` is where the corner lies on it, metres east and north of its middle.
    init?(_ image: CGImage, half: Double, corner: RouteCorner, off: SIMD2<Double> = .zero) {
        let n = image.width
        var px = [UInt8](repeating: 0, count: n * n * 4)
        guard n == image.height, let space = CGColorSpace(name: CGColorSpace.sRGB),
              let context = CGContext(data: &px, width: n, height: n, bitsPerComponent: 8, bytesPerRow: n * 4, space: space, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue) else { return nil }
        context.draw(image, in: CGRect(x: 0, y: 0, width: n, height: n))
        self.init(corner: corner, half: half) { east, north in
            // Between the four pixels around the spot.
            let k = Double(n) / (2 * half), x = max(0, min(Double(n) - 1.001, (east + off.x + half) * k - 0.5)), y = max(0, min(Double(n) - 1.001, (half - north - off.y) * k - 0.5))
            let a = Int(x), b = Int(y), u = Float(x - Double(a)), v = Float(y - Double(b))
            func at(_ x: Int, _ y: Int) -> SIMD3<Float> { let i = (y * n + x) * 4; return SIMD3(Float(px[i]), Float(px[i + 1]), Float(px[i + 2])) }
            return (at(a, b) * (1 - u) + at(a + 1, b) * u) * (1 - v) + (at(a, b + 1) * (1 - u) + at(a + 1, b + 1) * u) * v
        }
    }
}
