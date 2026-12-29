import Foundation

/// Which of the lanes in the `LaneBook` the car is in. GPS alone cannot tell neighbouring lanes apart and the camera sees that it
/// is in a lane but not in which. Together, over a few seconds, they can: every place across the road gathers what speaks for it.
struct LaneSense {
    /// What is seen at one moment, metres right of the car.
    struct Signs {
        /// The lines of the car's own lane.
        var left: Double?, right: Double?
        /// How unsure the road's edges are, in metres.
        var blurLeft = 0.3, blurRight = 0.3
        /// Another line one lane further on.
        var beyondLeft = false, beyondRight = false
        /// Where the road ends.
        var edgeLeft: Double?, edgeRight: Double?
        /// Every line and edge with how blurred it is, for following how the car moves: even a faint one moves the right way.
        var tracks: [(at: Double, blur: Double)] = []
        /// The line on the left is yellow: nothing beyond it goes our way.
        var yellow = false
        /// Where GPS has the car, metres right of the route's line.
        var gps: Double?
    }

    private static let half = 14.0, step = 0.25, cells = 113
    /// What speaks for each place across the road, from 14 metres left of the route's line to 14 right of it.
    private var odds = [Double](repeating: 0, count: cells)
    private var slid = 0.0, clock: Double?, last: Signs?
    /// Metres right of the route's line, and how likely the lane it lies in is the right one.
    private(set) var place = 0.0, chance = 0.0
    /// Metres the car has moved to the right along the road's own way since the start: smooth, unlike `place`, which may jump by a lane
    /// when more is known.
    private(set) var moved = 0.0

    mutating func reset() { self = LaneSense() }

    /// `drift` is how fast the car moves to the right of the route's line, m/s, for when no lines are seen.
    mutating func look(_ s: Signs, on road: LaneBook.Spot, drift: Double, at time: Double) {
        let dt = min(1, max(0, time - (clock ?? time - 0.1)))
        clock = time
        // Lines seen moving show how far the car moved. A jump by a whole lane is the next lane's lines taking over.
        let now = s.left.flatMap { l in s.right.map { (l + $0) / 2 } }
        var step = drift * dt
        if let l = last {
            var sum = 0.0, all = 0.0
            for (a, b) in zip(l.tracks, s.tracks) where abs(b.at - a.at) < 0.5 {
                let blur = max(a.blur, b.blur)
                sum += (a.at - b.at) / (blur * blur)
                all += 1 / (blur * blur)
            }
            // What is seen counts by how sharp it is. The compass, always a little off to one side, has only a small say.
            if all > 0 { step = (sum + step) / (all + 1) }
        }
        slid += step
        moved += step
        last = s
        while abs(slid) >= Self.step {
            if slid > 0 { odds.insert(odds[0] - 1, at: 0); odds.removeLast(); slid -= Self.step } else { odds.append(odds[Self.cells - 1] - 1); odds.removeFirst(); slid += Self.step }
        }
        // It fades, and may be a little further to either side than thought.
        let fade = exp(-dt / 12), creep = 1.2 / max(0.02, dt)
        let old = odds
        for i in odds.indices {
            odds[i] = max(old[i], (i > 0 ? old[i - 1] : -.infinity) - creep * 0.05, (i + 1 < Self.cells ? old[i + 1] : -.infinity) - creep * 0.05) * fade
        }
        for i in odds.indices {
            let y = Double(i) * Self.step - Self.half
            var v = 0.0
            if let gps = s.gps { v -= min(6, pow((y - gps) / 2.2, 2) / 2) * dt / 5 }
            let k = Int(((y - road.left) / road.width).rounded(.down)), inside = k >= 0 && k < road.count
            if !inside { v -= 2.5 * dt }
            if let now, inside { v -= min(3, pow((y + now - road.middle(k)) / 0.6, 2) / 2) * dt / 1.5 }
            // A lane beside this one has to be there if its far line is seen, and cannot be there where the road ends.
            if s.beyondRight, k + 1 >= road.count { v -= 1.5 * dt }
            if s.beyondLeft, !s.yellow, k <= 0 { v -= 1.0 * dt }
            // The road reaches at least as far as its lanes. It may reach further: cars park along many kerbs.
            if let e = s.edgeRight {
                let more = y + e - road.left - Double(road.count) * road.width
                v -= min(2, pow(more / ((more < 0 ? 1 : 3) + s.blurRight), 2) / 2) * dt / 2
            }
            if let e = s.edgeLeft, !s.yellow {
                let more = road.left - y - e
                v -= min(2, pow(more / ((more < 0 ? 1 : 2) + s.blurLeft), 2) / 2) * dt / 2
            }
            if s.yellow, let l = s.left { v -= min(3, pow((y + l - road.left) / 0.9, 2) / 2) * dt / 1.5 }
            odds[i] += v
        }
        let top = odds.max()!
        for i in odds.indices { odds[i] = max(-30, odds[i] - top) }
        // The best place, and how much of all that is likely lies in the same lane.
        let best = odds.firstIndex(of: 0)!
        place = Double(best) * Self.step - Self.half + slid
        func lane(_ i: Int) -> Int { Int(((Double(i) * Self.step - Self.half - road.left) / road.width).rounded(.down)) }
        var all = 0.0, same = 0.0
        for i in odds.indices { let p = exp(odds[i]); all += p; if lane(i) == lane(best) { same += p } }
        chance = same / all
    }

    /// The mean of something that depends on where across the road the car is, over all places it may be.
    func mean(_ of: (Double) -> Double) -> Double {
        var sum = 0.0, all = 0.0
        for i in odds.indices where odds[i] > -7 {
            let p = exp(odds[i])
            all += p
            sum += p * of(Double(i) * Self.step - Self.half + slid)
        }
        return sum / max(1e-9, all)
    }
}
