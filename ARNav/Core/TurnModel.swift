import CoreLocation
import simd

/// A junction turn on the route, reduced to the straight road before it and the straight road after it.
/// The map draws corners square, or as small boxes at big junctions; drivers take one smooth curve between the two.
struct RouteCorner: Equatable {
    /// Distance along the route of the instruction, of the end of the old road and of the start of the new one.
    var at, start, end: Double
    var entry, exit: Double
    /// A point on the new road.
    var exitPoint: CLLocationCoordinate2D
    /// Degrees, right positive.
    var angle: Double

    static func == (a: RouteCorner, b: RouteCorner) -> Bool { a.at == b.at }

    /// How far from the corner the map itself starts to bend; large for slip lanes and sweeping ramps.
    var sweep = 0.0

    /// How far before the meeting point of the two roads the turn begins, where the map itself draws a curve or a slip lane and
    /// not just a corner; 0 where it does not. Even a slip lane drawn in two or three pieces is driven as one long bend.
    /// Right turns are tighter, however long the map's curve: beginning sooner would cut over the corner.
    var width: Double { min(angle > 0 ? 24 : 45, max(sweep > 22 ? sweep : 0, end - start > 20 ? (end - start) / 2 + 8 : 0)) }

    /// Finds the straight roads on either side of an instruction, or nil when there is no real corner there.
    /// Everything between them counts as one turn: the small box drawn at a big junction, or a slip lane in pieces.
    /// `side` is -1 or 1 when the instruction says so. A way back that runs beside the old road shows it too.
    init?(_ path: RoutePath, at s: Double, side told: Int? = nil) {
        func way(_ a: Double, _ b: Double) -> Double {
            Geo.bearing(path.coordinate(at: max(0, a)), path.coordinate(at: min(path.length, b)))
        }
        guard s > 14, s < path.length - 20 else { return nil }
        // A road is straight at a spot when the 18 m on this side of it and the 14 m beyond agree.
        let starts = stride(from: s - 3, through: max(12, s - 80), by: -2).filter { abs(Geo.wrap180(way($0 - 18, $0) - way($0 - 34, $0 - 18))) < 17 || $0 < 30 }
        let ends = stride(from: s + 3, through: min(path.length - 18, s + 75), by: 2).filter { e in
            e + 34 > path.length || abs(Geo.wrap180(way(e, e + 18) - way(e + 18, e + 34))) < 17
        }
        var best: (value: Double, start: Double, end: Double, entry: Double, exit: Double)?
        for a in starts {
            for b in ends {
                let entry = way(a - 18, a), exit = way(b, b + 18), turn = abs(Geo.wrap180(exit - entry))
                // The stretch just outside must already point the way of the road it belongs to.
                guard turn > 32, abs(Geo.wrap180(way(a - 6, a) - entry)) < 9, abs(Geo.wrap180(way(b, b + 6) - exit)) < 9 else { continue }
                // Take in all of a long bend, but not every slight curve on the way to it.
                let value = min(turn, 150) - 0.42 * (b - a)
                if best.map({ value > $0.value }) ?? true { best = (value, a, b, entry, exit) }
            }
        }
        guard let best else { return nil }
        var angle = Geo.wrap180(best.exit - best.entry)
        if abs(angle) >= Self.back {
            // Right about: which way round cannot be told from the directions. The way back lies to that side, or, where the
            // map draws both on one line, it is the side of the oncoming traffic.
            let o = Geo.offset(from: path.coordinate(at: best.start), to: path.coordinate(at: best.end + 4)), a = best.entry * .pi / 180
            let right = o.east * cos(a) - o.north * sin(a), side = abs(right) > 3.5 ? (right > 0 ? 1.0 : -1) : Double(told ?? -1)
            angle = angle * side > 0 ? angle : side * (360 - abs(angle))
        }
        at = s
        start = best.start
        end = best.end
        entry = best.entry
        exit = best.exit
        self.angle = angle
        exitPoint = path.coordinate(at: best.end + 4)
        // Where the two straights would meet, to see how early the map leaves the old road.
        let from = path.coordinate(at: best.start), o = Geo.offset(from: from, to: exitPoint)
        let u = SIMD2(sin(entry * .pi / 180), cos(entry * .pi / 180)), v = SIMD2(sin(exit * .pi / 180), cos(exit * .pi / 180))
        let cross = u.x * v.y - u.y * v.x
        if abs(cross) > 0.2 { sweep = max(0, (o.east * v.y - o.north * v.x) / cross) }
    }

    /// From here on it is a U-turn: the way back runs beside the way there, and the two never cross.
    static let back = 150.0
    var around: Bool { abs(angle) >= Self.back }
    /// Sharp enough to be shown as a bent arrow, not as one to the side.
    var hairpin: Bool { abs(angle) >= 118 }

    /// Degrees still to turn when facing `heading`, right positive. Just before and in a U-turn that can be more than half round.
    func left(from heading: Double) -> Double {
        let r = Geo.wrap180(exit - heading), side = angle < 0 ? -1.0 : 1.0
        return around && r * side < -90 ? r + 360 * side : r
    }

    /// How far before the corner a driver starts to turn, for the part of the turn still to come. Measured on 54
    /// real turns: at a right angle, left turns take about 18 m on each side and right turns about 13 m.
    static func tangent(for remaining: Double) -> Double {
        let half = min(abs(remaining), 140) * .pi / 360
        return (remaining < 0 ? 18 : 13) * tan(half)
    }

    /// Where the line comes out beside the map's line on the new road, right positive. Where that is the middle of a road for
    /// both directions, a little to the left would be the oncoming side, so it is always to the right.
    static func usualShift(_ angle: Double) -> Double { abs(angle) >= back ? 2.5 : angle < 0 ? 1.2 : 2.5 }
}

/// The curve from the car through a corner, in metres right of and ahead of the car.
struct TurnCurve {
    /// Point on the new road and its direction.
    var exit, way: SIMD2<Double>
    /// The direction the car would keep without turning.
    var ray: SIMD2<Double>
    /// Metres to the corner along `ray`, and to the spot where the new road is reached.
    private(set) var ahead: Double
    private(set) var straight = 0.0
    /// Metres of ordinary road before the curve's own starting point.
    var lead = 0.0
    private var bend = 0.0
    private var out = 0.0
    private let corner: SIMD2<Double>
    /// For a U-turn: the middle of the circle, toward it from where the turn begins, its radius and how far round, in radians.
    private var circle: (middle: SIMD2<Double>, inward: SIMD2<Double>, radius: Double, sweep: Double)?
    /// The tightest a big car goes round, and the widest anybody takes a U-turn, metres to the middle of the car.
    static let tightest = 5.8, widest = 14.0
    /// Length of the curved part.
    private(set) var length = 0.0

    init?(exit: SIMD2<Double>, way: SIMD2<Double>, ray: SIMD2<Double>, sweep: Double = 0) {
        let cross = ray.x * way.y - ray.y * way.x
        guard abs(cross) > 0.12 else { return nil }
        self.exit = exit
        self.way = way
        self.ray = ray
        ahead = (exit.x * way.y - exit.y * way.x) / cross
        let remaining = -asin(max(-1, min(1, cross))) * 180 / .pi, dot = simd_dot(ray, way)
        let angle = dot < 0 ? (remaining < 0 ? -180 - remaining : 180 - remaining) : remaining
        // A slip lane or ramp bends from further back, as long as the car has not already driven past its start.
        let wanted = max(RouteCorner.tangent(for: angle), min(45, sweep))
        // Closer than a comfortable turn needs: the curve tightens evenly on both sides, but never to a kink.
        let near = max(4, min(wanted, ahead))
        straight = max(0, ahead - near)
        bend = near
        out = max(near, min(wanted, 18) * 0.55)
        corner = ray * max(ahead, 4)
        let p0 = ray * straight, p2 = corner + way * out
        var last = p0
        for k in 1...12 { let p = Self.bezier(p0, corner, p2, Double(k) / 12); length += simd_length(p - last); last = p }
    }

    /// A U-turn: straight on for `until` metres, then round to the way back in one even circle, as wide as the way back
    /// is off to the side. `left` is how far still to turn, clockwise radians.
    init?(around exit: SIMD2<Double>, way: SIMD2<Double>, ray: SIMD2<Double>, left: Double, until: Double) {
        let s = left < 0 ? -1.0 : 1.0, inward = SIMD2(ray.y, -ray.x) * s, beyond = SIMD2(way.y, -way.x) * s
        let share = simd_dot(inward, beyond) - 1
        guard share < -0.15 else { return nil }
        let r = max(Self.tightest, min(Self.widest, (simd_dot(exit, beyond) - until * simd_dot(ray, beyond)) / share))
        self.exit = exit
        self.way = way
        self.ray = ray
        straight = max(0, until)
        ahead = straight + r
        let middle = ray * straight + inward * r
        circle = (middle, inward, r, abs(left))
        corner = middle - beyond * r
        length = r * abs(left)
    }

    private static func bezier(_ a: SIMD2<Double>, _ b: SIMD2<Double>, _ c: SIMD2<Double>, _ t: Double) -> SIMD2<Double> {
        a * ((1 - t) * (1 - t)) + b * (2 * t * (1 - t)) + c * (t * t)
    }

    /// Distance along the curve at which the new road is reached.
    var joins: Double { straight + length }

    /// Points every `step` metres up to the new road.
    func points(step: Double) -> [SIMD2<Double>] {
        if let c = circle {
            return stride(from: 0.0, through: joins, by: step).map { d in
                guard d > straight else { return ray * d }
                let a = (d - straight) / c.radius
                return c.middle + (ray * sin(a) - c.inward * cos(a)) * c.radius
            }
        }
        let p0 = ray * straight, p2 = corner + way * out
        var fine: [(d: Double, p: SIMD2<Double>)] = [(0, .zero)]
        if straight > 0.01 { fine.append((straight, p0)) }
        var d = straight, last = p0
        for k in 1...48 {
            let p = Self.bezier(p0, corner, p2, Double(k) / 48)
            d += simd_length(p - last)
            fine.append((d, p))
            last = p
        }
        var result: [SIMD2<Double>] = [], i = 0
        for want in stride(from: 0.0, through: d, by: step) {
            while i < fine.count - 2, fine[i + 1].d < want { i += 1 }
            let a = fine[i], b = fine[i + 1], t = b.d > a.d ? (want - a.d) / (b.d - a.d) : 0
            result.append(a.p + (b.p - a.p) * min(1, t))
        }
        return result
    }

    /// Where the new road starts to be followed.
    var landing: SIMD2<Double> { corner + way * out }
}

/// The lane of the new road at a corner, as a straight line lying still on the ground. It starts from the map and is
/// moved by whatever shows the road better; the surer it already is, the less it moves, so it settles.
struct NewRoad {
    /// A point on it, in the odometer's frame, and the way it runs, clockwise radians.
    var point: SIMD2<Double>
    var way: Double
    /// How well its sideways place is known: 1 / metres².
    var weight: Double

    var on: SIMD2<Double> { SIMD2(sin(way), cos(way)) }
    var across: SIMD2<Double> { SIMD2(cos(way), -sin(way)) }

    /// Moves the point along the line to be level with `spot`. The line itself stays.
    mutating func slide(to spot: SIMD2<Double>) { point += on * simd_dot(spot - point, on) }

    /// How far right of another line it runs, level with its own point.
    func right(of other: (point: SIMD2<Double>, way: Double)) -> Double {
        let t = SIMD2(sin(other.way), cos(other.way)), gap = point - other.point
        return simd_dot(gap - t * simd_dot(gap, t), across)
    }

    /// One piece of evidence of where the lane is: `off` metres right of where it is thought to be, good to `sigma`
    /// metres. `share` is how much of a whole fresh reading it is.
    mutating func place(_ off: Double, sigma: Double, share: Double = 1) {
        guard share > 0 else { return }
        // Far from what everything else says, it counts for less: one odd reading must not swing the turn.
        let room = 3 * (sigma * sigma + 1 / weight).squareRoot(), w = share / (sigma * sigma) * min(1, room / max(0.01, abs(off)))
        weight = min(4, weight + w)
        point += across * (off * w / weight)
    }
}
