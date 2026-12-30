import CoreLocation
import Foundation
import simd

/// What lies round a junction, seen from above: road, or something beside it where a sign may stand. The map says roughly where
/// the roads are, the photo what they look like there, and so where they really end.
struct SignGround {
    static let step = 0.5
    /// Metres from the start of the new road to each edge.
    static let half = 60.0
    private static let count = Int(2 * half / step)
    /// How surely each spot is beside the road, 0 to 1. Row 0 is south.
    private let open: [Float]

    /// `route` is the way driven, metres east and north of the start of the new road, as are all places here.
    init(_ picture: RoadPicture?, map: LaneMap?, route: [SIMD2<Double>], corner: RouteCorner) {
        let n = Self.count, step = Self.step
        func place(_ i: Int) -> SIMD2<Double> { SIMD2((Double(i % n) + 0.5) * step - Self.half, (Double(i / n) + 0.5) * step - Self.half) }
        // Metres beyond the edge of the nearest road by the map; less than 0 is on it.
        var beyond = [Float](repeating: 30, count: n * n)
        func pave(_ a: SIMD2<Double>, _ b: SIMD2<Double>, _ wide: Double) {
            let l = simd_length_squared(b - a), low = simd_min(a, b) - wide - 14, high = simd_max(a, b) + wide + 14
            let c0 = max(0, Int((low.x + Self.half) / step)), c1 = min(n - 1, Int((high.x + Self.half) / step)), r0 = max(0, Int((low.y + Self.half) / step)), r1 = min(n - 1, Int((high.y + Self.half) / step))
            guard l > 0.01, c0 <= c1, r0 <= r1, high.x > -Self.half, high.y > -Self.half else { return }
            for r in r0...r1 { for c in c0...c1 {
                let p = place(r * n + c), t = max(0, min(1, simd_dot(p - a, b - a) / l)), d = Float(simd_length(p - a - (b - a) * t) - wide)
                if d < beyond[r * n + c] { beyond[r * n + c] = d }
            } }
        }
        for (a, b) in zip(route, route.dropFirst()) { pave(a, b, 2.5) }
        for w in map?.ways ?? [] {
            let tags = w.tags ?? [:], lanes = max(1, [true, false].reduce(0) { $0 + (LaneMap.lanes(tags, along: $1)?.count ?? 0) } + Int(Double(tags["lanes:both_ways"] ?? "") ?? 0))
            let p = w.geometry!.map { q -> SIMD2<Double> in let o = Geo.offset(from: corner.exitPoint, to: .init(latitude: q.lat, longitude: q.lon)); return [o.east, o.north] }
            for (a, b) in zip(p, p.dropFirst()) where min(simd_length(a), simd_length(b)) < 250 { pave(a, b, Double(lanes) * LaneMap.laneWidth / 2) }
        }
        var told = beyond.map { 1 / (1 + exp(-1.4 * ($0 - 1.2))) }
        if let picture {
            // What the road looks like is learned right here: every road and every light is different.
            let bins = 24
            func bin(_ i: Int) -> Int? {
                let p = place(i)
                guard let c = picture.colour(at: p) else { return nil }
                return min(bins - 1, max(0, Int(c.bright / 256 * Float(bins)))) * bins + min(bins - 1, max(0, Int((c.tint + 40) / 120 * Float(bins))))
            }
            let looks = (0..<(n * n)).map(bin)
            var road = [Float](repeating: 0, count: bins * bins), other = road
            for i in looks.indices { if let b = looks[i] { if beyond[i] < -1 { road[b] += 1 } else if beyond[i] > 3, beyond[i] < 25 { other[b] += 1 } } }
            func smooth(_ v: [Float]) -> [Float] {
                var out = v
                for y in 0..<bins { for x in 0..<bins {
                    var s: Float = 0, w: Float = 0
                    for b in max(0, y - 1)...min(bins - 1, y + 1) { for a in max(0, x - 1)...min(bins - 1, x + 1) { let k: Float = (a == x ? 2 : 1) * (b == y ? 2 : 1); s += v[b * bins + a] * k; w += k } }
                    out[y * bins + x] = s / w
                } }
                let all = max(1, out.reduce(0, +))
                return out.map { $0 / all }
            }
            let r = smooth(road), o = smooth(other)
            if road.reduce(0, +) > 200, other.reduce(0, +) > 200 {
                let says = looks.map { $0.map { b in max(-2.2, min(2.2, log((o[b] + 0.0005) / (r[b] + 0.0005)))) } ?? 0 }
                // Over a metre and a half, so that a painted line or a tar seam does not make an island.
                var sum = [Float](repeating: 0, count: (n + 1) * (n + 1))
                for y in 0..<n { var line: Float = 0; for x in 0..<n { line += says[y * n + x]; sum[(y + 1) * (n + 1) + x + 1] = sum[y * (n + 1) + x + 1] + line } }
                let soft = (0..<(n * n)).map { i -> Float in
                    let x = i % n, y = i / n, a = max(0, x - 1), b = min(n, x + 2), c = max(0, y - 1), d = min(n, y + 2)
                    return (sum[d * (n + 1) + b] - sum[c * (n + 1) + b] - sum[d * (n + 1) + a] + sum[c * (n + 1) + a]) / Float((b - a) * (d - c))
                }
                // Islands and medians may be narrow, but go on for a while at least one way. A car is five metres long and has
                // a gap before and behind it.
                let ways = (0..<8).map { k in (0..<9).map { j -> (Int, Int) in let r = Double(j - 4) * 1.4 / step, w = Double(k) * .pi / 8; return (Int((cos(w) * r).rounded()), Int((sin(w) * r).rounded())) } }
                for y in 0..<n { for x in 0..<n {
                    let along = ways.map { w -> Float in
                        // The two worst spots on the way count.
                        var low: (Float, Float) = (9, 9)
                        for (i, j) in w { let q = x + i, r = y + j; if q >= 0, r >= 0, q < n, r < n { let v = soft[r * n + q]; if v < low.0 { low = (v, low.0) } else if v < low.1 { low.1 = v } } }
                        return low.1 > 8 ? 0 : (low.0 + low.1) / 2
                    }.max()!
                    let own = soft[y * n + x], mean = own > 0 ? max(-0.6, min(own, along)) : own
                    let e = beyond[y * n + x]
                    // Deep inside a road only the map counts: a car or a patch of new tar is no island.
                    told[y * n + x] = 1 / (1 + exp(-(max(-5, min(5, 1.1 * (e - 0.8))) + 1.5 * mean)))
                } }
            }
        }
        open = told
    }

    /// How surely a spot is beside the road, 0 to 1; one half where nothing is known.
    func open(at p: SIMD2<Double>) -> Double {
        let n = Self.count, c = Int((p.x + Self.half) / Self.step), r = Int((p.y + Self.half) / Self.step)
        guard p.x > -Self.half, p.y > -Self.half, c < n, r < n else { return 0.5 }
        return Double(open[r * n + c])
    }
}

/// Finds the place for a turn's sign: beside the road, just beyond where the car turns, clear of the way it takes, and in plain
/// view of the driver all the way there.
enum SignSpot {
    /// `begin` is where along the way the turn starts.
    struct Choice { var place: SIMD2<Double>, face: Double, cost: Double, open: Double, begin: Double }
    /// The least distance between the sign's middle and the middle of the way driven: half the sign, half the band, and some room.
    static let room = 5.0

    /// Where the turn itself begins and ends: the road may bend a little long before it. `round` is how far round the way has come.
    static func bend(_ round: [Double]) -> (begin: Int, end: Int)? {
        guard let most = round.max(), most > 0.35 else { return nil }
        // The shortest piece that holds most of the turning, and what goes on turning like it on both sides.
        var core: (Int, Int)?, j = 0
        for i in round.indices {
            while j < round.count, round[j] - round[i] < most * 0.6 { j += 1 }
            guard j < round.count else { break }
            if core.map({ j - i < $0.1 - $0.0 }) ?? true { core = (i, j) }
        }
        guard var (a, b) = core, b > a else { return nil }
        let slope = (round[b] - round[a]) / Double(b - a) * 0.3
        while a >= 4, round[a] - round[a - 4] > slope * 4 { a -= 1 }
        while b + 4 < round.count, round[b + 4] - round[b] > slope * 4 { b += 1 }
        return (a, b)
    }

    /// `way` is the way driven from the car on, one spot a metre, metres right and ahead. `side` is -1 or 1, `turn` the degrees
    /// still to go. `open` says how surely a spot is beside the road. `kept` is the choice so far, left only for a plainly better one.
    /// `road` is how much road the camera sees right there, where it can tell. `trust` is how much `open` is worth, 0 to 1: less
    /// while it is not clear where on the photo the car is. `view` is how far to the left and the right the driver's screen reaches, in radians.
    static func choose(_ way: [SIMD2<Double>], side: Int, open: (SIMD2<Double>) -> Double, road: (SIMD2<Double>) -> Double? = { _ in nil }, trust: Double = 1, view: (left: Double, right: Double) = (0.57, 0.57), kept: SIMD2<Double>? = nil) -> Choice? {
        guard way.count > 12 else { return nil }
        func heading(_ i: Int) -> Double { let a = way[max(0, i - 1)], b = way[min(way.count - 1, i + 1)]; return atan2(b.x - a.x, b.y - a.y) }
        // How far round it has come at every metre, toward the side it turns to.
        var round = [0.0]
        for i in 1..<way.count { round.append(round[i - 1] + remainder(heading(i) - heading(i - 1), 2 * .pi) * Double(side)) }
        guard let (begin, end) = bend(round) else { return nil }
        let most = round[end] - round[begin]
        guard most > 0.35, let middle = round.indices.first(where: { $0 > begin && round[$0] - round[begin] > min(0.4, most * 0.3) }) else { return nil }
        // Where the driver looks at it from: some way back, and shortly before the wheel is turned. `wide` is how much of the screen's
        // reach to a side is still good from there.
        let eyes = [(back: 32, wide: 0.46), (18, 0.61), (5, 0.83)].compactMap { e -> (at: SIMD2<Double>, way: Double, wide: Double)? in
            begin - e.back >= 0 ? (way[begin - e.back], heading(begin - e.back), e.wide) : nil
        } + (begin < 18 ? [(way[0], heading(0), 0.67)] : [])
        let eye = way[max(0, begin - 20)], turning = way[begin], stretch = Array(way[0..<min(way.count, end + 30)])
        var best: Choice?
        func weigh(_ p: SIMD2<Double>) -> Choice? {
            // Beside which part of the way, and on which side of it.
            var near = 0, least = Double.infinity
            for (i, q) in stretch.enumerated() { let d = simd_length_squared(p - q); if d < least { least = d; near = i } }
            least = least.squareRoot()
            guard least > room - 0.8, least < 32, near >= middle else { return nil }
            let h = heading(near), off = p - way[near], right = off.x * cos(h) - off.y * sin(h)
            // On the outside of the bend: the way passes in front of it.
            guard right * Double(side) < 0 else { return nil }
            let far = simd_length(p - turning)
            guard far > 9 else { return nil }
            var cost = 0.0
            for e in eyes {
                let d = p - e.at, a = remainder(atan2(d.x, d.y) - e.way, 2 * .pi), view = a < 0 ? view.left : view.right, wide = e.wide * view
                if abs(a) > max(wide * 1.2, 0.45) { return nil }
                // Far to the side it costs, more so where not all of it would be on the screen, but off the road comes first.
                cost += min(1.3, pow(a / wide, 2)) + min(1.5, max(0, abs(a) + 2.6 / simd_length(d) - view) / 0.05)
            }
            // Square to where it is looked at from, for the most part.
            let look = p - eye, face = atan2(look.x, look.y), across = SIMD2(cos(face), -sin(face)), deep = SIMD2(sin(face), cos(face))
            // Both posts and the ground between them.
            let ground = [-1.3, 0, 1.3].flatMap { x in [-0.6, 0.6].map { y in open(p + across * x + deep * y) } }, worst = ground.min()!, mean = ground.reduce(0, +) / 6
            cost += (5 * (1 - worst) + 3 * (1 - mean)) * trust + (worst < 0.5 ? 9 : 0)
            cost += pow(max(0, room + 0.6 - least), 2) + max(0, least - 9) / 7 + max(0, far - 24) / 11
            if let kept, simd_length(p - kept) < 1.2 { cost -= 0.7 }
            // The camera's word: far off a pixel covers many metres of ground, and says little. The less the photo is worth, the more it
            // counts, and a place it cannot see is no better than an even chance.
            if cost < (best?.cost ?? .infinity) {
                let near = max(0.2, min(1, (60 - simd_length(p)) / 25))
                cost += (road(p) ?? (trust < 1 ? 0.4 : 0)) * near * (trust < 1 ? 8 : 5)
            }
            return Choice(place: p, face: face, cost: cost, open: worst, begin: Double(begin))
        }
        let reach = 46
        for y in stride(from: -reach, through: reach, by: 2) { for x in stride(from: -reach, through: reach, by: 2) {
            if let c = weigh(turning + SIMD2(Double(x), Double(y))), c.cost < best?.cost ?? .infinity { best = c }
        } }
        guard let rough = best else { return nil }
        for y in -4...4 { for x in -4...4 { if let c = weigh(rough.place + SIMD2(Double(x), Double(y)) * 0.5), c.cost < best!.cost { best = c } } }
        return best
    }
}
