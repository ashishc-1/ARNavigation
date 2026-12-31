import Foundation
import simd

/// One path chosen as a whole. Two things know where to go: the driving model sees the road and is right to a few
/// centimetres for the next seconds, but not which way the trip goes or which lane is wanted. The plan made from route,
/// map and photo knows that, but not to the centimetre. The path is the plan moved sideways, metre by metre: near the car
/// to where the model has it, further out less and less, each side counting by how sure it is, and always as one smooth bend.
struct PathPlan {
    /// How far off each may be, in metres: the model right away and after a second (it grows with the square of the time),
    /// the plan on open road, where it only gives the shape, and on the way up to a turn, and the lane it ends in by a guess, by GPS and by the photo.
    static let start = 0.064, growth = 0.037, openRoad = 100.0, approach = 15.0, guessed = 6.8, byGPS = 1.5, found = 1.8
    /// How little the model's choice of lane on the new road counts once the lane is known, by photo and by GPS alone.
    static let otherLane = 0.06, otherLaneByGPS = 0.17
    /// How stiff the path is, and metres over which neighbouring spots repeat each other.
    static let stiff = 500.0, repeated = 5.0
    /// Further apart than this, in metres and radians, the two mean different roads. Side by side and with the new road's place
    /// not found yet, it may be that place which is off.
    static let gap = 6.7, gapBeside = 12.0, angle = 1.18
    /// On open road they may point apart this far: there the camera sees the bends, and the map may have them wrong.
    static let openAngle = 0.7
    /// Seconds and metres for which the model is always taken at its word: that far the car is all but there.
    static let certain = 1.0, atOnce = 6
    /// How much faster the model's word loses its worth where it makes for another road than the plan.
    static let elsewhere = 3.0
    /// Metres from the kerb people drive up to a right turn (2.1 to 3.2 on the test drives), and how much that says.
    static let berth = 2.6, kerbSays = 0.5
    /// How little the model's lane counts where there is room to move over.
    static let laneLeft = 0.15

    /// What is known of the lane a turn ends in.
    enum Lane { case guessed, byGPS, found(spread: Double) }

    /// The plan's way, one spot a metre, beginning at the car.
    let way: [SIMD2<Double>]
    private let along: [SIMD2<Double>], heading: [Double]
    private var weight: [Double], pull: [Double]

    init?(way: [SIMD2<Double>]) {
        let p = way
        guard p.count > 8 else { return nil }
        self.way = p
        along = p.indices.map { i in
            let d = p[min(p.count - 1, i + 1)] - p[max(0, i - 1)], n = simd_length(d)
            return n > 1e-6 ? d / n : [0, 1]
        }
        var h = [atan2(along[0].x, along[0].y)]
        for a in along.dropFirst() { h.append(h.last! + remainder(atan2(a.x, a.y) - h.last!, 2 * .pi)) }
        heading = h
        weight = [Double](repeating: 0, count: p.count)
        pull = weight
    }

    /// The same way with one spot every metre.
    static func even(_ p: [SIMD2<Double>]) -> [SIMD2<Double>] {
        guard var at = p.first else { return [] }
        var out = [at], left = 1.0
        for next in p.dropFirst() {
            var l = simd_length(next - at)
            while l >= left, out.count < RoadLine.count { at += (next - at) * (left / l); l = simd_length(next - at); left = 1; out.append(at) }
            left -= l
            at = next
        }
        return out
    }

    func across(_ i: Int) -> SIMD2<Double> { SIMD2(along[i].y, -along[i].x) }

    /// The plan's own say on open road: hardly any, only the way the road goes on.
    mutating func keep() { for i in way.indices { weight[i] += 1 / (Self.openRoad * Self.openRoad) / Self.repeated } }

    /// The plan's say at a turn. `aside` is how far right of the way the wanted lane lies, for the metres on the new road.
    /// Comes after `follow`: which of the new road's lanes the model makes for says nothing about the one that is wanted.
    mutating func end(in lane: Lane, aside: [Int: Double]) {
        let share: Double, spread: Double
        switch lane {
        case .guessed: (share, spread) = (1, Self.guessed)
        case .byGPS: (share, spread) = (Self.otherLaneByGPS, Self.byGPS)
        case .found(let s): (share, spread) = (Self.otherLane, Self.found * max(0.4, s))
        }
        let from = aside.keys.min() ?? way.count
        for i in way.indices {
            if i >= from { weight[i] *= share; pull[i] *= share } else { weight[i] += 1 / (Self.approach * Self.approach) / Self.repeated }
            if let a = aside[i] {
                let w = 1 / (spread * spread) / Self.repeated
                weight[i] += w
                pull[i] += w * a
            }
        }
    }

    /// Takes in the model's path: spots seen from the car as it is now, and when each is reached.
    /// Only as far as both mean the same road, and at most `limit` metres. Returns how far that is.
    @discardableResult
    mutating func follow(_ path: [SIMD2<Double>], times: [Double], limit: Int = .max, open: Bool = false, found: Bool = false) -> Int {
        let most = open ? Self.openAngle : Self.angle
        // The stretch driven since the look lies behind the car.
        guard path.count > 5, path.count == times.count, let k = path.indices.dropLast().first(where: { path[$0 + 1].y > 0 }), path.count - k > 4 else { return 0 }
        let a = path[k], b = path[k + 1], f = max(0, min(1, -a.y / max(0.01, b.y - a.y)))
        let raw = [a + (b - a) * f] + path[(k + 1)...], when = [times[k] + (times[k + 1] - times[k]) * f] + times[(k + 1)...]
        let q = Self.even(raw)
        guard q.count > 4 else { return 0 }
        var lengths = [0.0]
        for (a, b) in zip(raw, raw.dropFirst()) { lengths.append(lengths.last! + simd_length(b - a)) }
        var spots: [(at: Double, off: Double, time: Double, angle: Double)] = [], close = 0, j = 0, m = 0, parted = false
        for i in q.indices {
            let near = (j..<min(way.count, j + 6)).min { simd_length_squared(q[i] - way[$0]) < simd_length_squared(q[i] - way[$1]) } ?? j
            j = near
            let e = q[i] - way[j], off = simd_dot(e, across(j)), d = q[min(q.count - 1, i + 1)] - q[max(0, i - 1)]
            let bent = remainder(atan2(d.x, d.y) - heading[j], 2 * .pi)
            guard open || abs(off) < (found || abs(bent) > 0.5 ? Self.gap : Self.gapBeside), abs(bent) < most || i < Self.atOnce, j <= limit else { parted = !open && j <= limit; break }
            while m < lengths.count - 2, lengths[m + 1] < Double(i) { m += 1 }
            let t = when[m] + (when[m + 1] - when[m]) * max(0, min(1, (Double(i) - lengths[m]) / max(1e-6, lengths[m + 1] - lengths[m]))) - when[0]
            spots.append((Double(j) + simd_dot(e, along[j]), off, t, bent))
            // Where they part for good, only what lies before counts.
            if open || abs(bent) < 0.35 || t < Self.certain || i < Self.atOnce || i == q.count - 1 { close = spots.count }
        }
        guard close > 3 else { return 0 }
        // It makes for another road than the one found on the photo: then even its first metres lead there, and only what is all but
        // driven already still counts in full. With the place not found, it may be the plan that is off, or the model steers round something.
        let growth = Self.growth * (found && (parted || close < spots.count) ? Self.elsewhere : 1)
        spots.removeLast(spots.count - close)
        var n = 0
        for i in 0...min(way.count - 1, max(0, Int(spots.map(\.at).max()!))) {
            let d = Double(i)
            while n < spots.count - 2, spots[n + 1].at < d { n += 1 }
            let a = spots[n], b = spots[n + 1], u = max(0, min(1, (d - a.at) / max(1e-6, b.at - a.at)))
            let off = a.off + (b.off - a.off) * u, t = a.time + (b.time - a.time) * u, bent = cos(min(1.4, abs(a.angle + (b.angle - a.angle) * u)))
            let w = bent * bent / (Self.start * Self.start + pow(growth * t * t, 2)) / Self.repeated
            weight[i] += w
            pull[i] += w * off
        }
        return close
    }

    /// From there on the plan alone knows the way, as round a U-turn.
    mutating func hold(from i: Int) { for k in way.indices where k >= i { weight[k] += 1 / (0.5 * 0.5) / Self.repeated } }

    /// Over into another lane, `off` metres right of the way, in one even sweep from here to there. The model would stay in the lane
    /// it is in, so from where the sweep begins it has hardly a say.
    mutating func shift(to off: Double, from: Int, until: Int) {
        guard until > from else { return }
        for i in way.indices where i > from {
            let t = min(1, Double(i - from) / Double(until - from)), share = max(0.01, 0.3 * (1 - 5 * t)), w = 1 / (0.5 * 0.5) / Self.repeated
            weight[i] = weight[i] * share + w
            pull[i] = pull[i] * share + w * off * t * t * (3 - 2 * t)
        }
    }

    /// Something at one spot that the path should pass at `off` metres right of the way, good to `spread` metres.
    mutating func pass(at i: Int, off: Double, spread: Double) {
        guard way.indices.contains(i) else { return }
        weight[i] += 1 / (spread * spread)
        pull[i] += off / (spread * spread)
    }

    /// Before a right turn the way leads along the kerb, where the road widens into a lane for it. The model stays with the lane
    /// that goes straight on. `until` is where the turn begins, `from` how far it takes to move over.
    mutating func lean(toKerb edge: [SIMD2<Double>], from: Int, until: Int) {
        let gaps = (8..<max(8, min(until, 36, way.count - 1))).compactMap { i -> (Int, Double)? in
            for (a, b) in zip(edge, edge.dropFirst()) {
                let u = simd_dot(a - way[i], along[i]), v = simd_dot(b - way[i], along[i])
                if u <= 0, v > 0 { return (i, simd_dot(a + (b - a) * (-u / max(0.01, v - u)) - way[i], across(i))) }
            }
            return nil
        }
        // The narrowest place on the way counts. At a side street the kerb is gone for a few metres, and moving over into that
        // gap and back again would look as if the way were not clear.
        guard gaps.count > 8 else { return }
        let room = gaps.map(\.1).sorted()[gaps.count / 10] - Self.berth
        guard room > 0.2 else { return }
        // Once over, it stays there up to the turn.
        for i in gaps[0].0..<max(gaps[0].0 + 1, min(until, way.count)) {
            if i > from { weight[i] *= Self.laneLeft; pull[i] *= Self.laneLeft }
            let w = 1 / (Self.kerbSays * Self.kerbSays) / Self.repeated
            weight[i] += w
            pull[i] += w * min(2.4, room)
        }
    }

    /// The path that fits all of it best and bends evenly, from the car on.
    func solve() -> [SIMD2<Double>] {
        let n = way.count
        var h = weight, r = pull, one = [Double](repeating: 0, count: n), two = one
        h[0] += 1e4
        r[0] -= 1e4 * simd_dot(way[0], across(0))
        // Bending costs: the squares of a - 2b + c for every three neighbours.
        for i in 0..<(n - 2) {
            h[i] += Self.stiff; h[i + 1] += 4 * Self.stiff; h[i + 2] += Self.stiff
            one[i + 1] -= 2 * Self.stiff; one[i + 2] -= 2 * Self.stiff
            two[i + 2] += Self.stiff
        }
        // A system with two diagonals beside the main one, solved in one sweep there and back.
        var d = h, l1 = one, l2 = two
        for i in 0..<n {
            if i > 1 { l2[i] = two[i] / d[i - 2]; l1[i] = (one[i] - l2[i] * d[i - 2] * l1[i - 1]) / d[i - 1]; d[i] -= l2[i] * l2[i] * d[i - 2] }
            else if i == 1 { l1[i] = one[i] / d[0] }
            if i > 0 { d[i] -= l1[i] * l1[i] * d[i - 1]; r[i] -= l1[i] * r[i - 1] }
            if i > 1 { r[i] -= l2[i] * r[i - 2] }
        }
        for i in 0..<n { r[i] /= d[i] }
        for i in stride(from: n - 1, through: 0, by: -1) {
            if i + 1 < n { r[i] -= l1[i + 1] * r[i + 1] }
            if i + 2 < n { r[i] -= l2[i + 2] * r[i + 2] }
        }
        return way.indices.map { way[$0] + across($0) * r[$0] }
    }
}
