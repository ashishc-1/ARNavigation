import CoreLocation
import Foundation
import simd

/// One spot on the drawn line, in metres right of, ahead of and above the road under the camera.
struct LinePoint: Equatable {
    var x, y, z, nx, ny: Double
    /// Distance along the route, and along the line from the car.
    var s, ahead: Double
    var seen = 1.0
    /// Half the drawn width, metres.
    var half = 0.17
    /// Metres from where the line begins.
    var fresh = 100.0
    /// Here it goes out of the picture at the side.
    var leaves = false
    var place: SIMD2<Double> { [x, y] }
}

/// The line as an evenly spaced curve. Kept from frame to frame so it can be steadied.
struct RoadLine: Equatable {
    static let step = 1.0, count = 111
    var points: [SIMD2<Double>]
    /// Distance along the route at each point.
    var along: [Double]

    /// Rounds off small kinks. The start stays put so the line keeps coming from the car.
    mutating func round(passes: Int) {
        guard points.count > 4 else { return }
        for _ in 0..<passes {
            var next = points
            for i in 1..<(points.count - 1) { next[i] = points[i - 1] * 0.25 + points[i] * 0.5 + points[i + 1] * 0.25 }
            points = next
        }
    }

    func at(_ d: Double) -> SIMD2<Double> {
        let p = max(0, d / Self.step), i = min(Int(p), points.count - 2)
        return points[i] + (points[i + 1] - points[i]) * (p - Double(i))
    }
}

/// Holds the line still on the road. Between frames the old line is moved by exactly how far the car drove and
/// turned, and new information only bends it gradually, so no single reading can make it jump.
struct LineSteadier {
    private(set) var line: RoadLine?
    static let leadOfRearWheels = 1.8
    /// How fast each metre of the line is moving over the ground, metres per second.
    private var pace: [SIMD2<Double>] = []
    private var rest = 0.0
    /// Seconds the line takes to come round to a new look; close to the car it is quicker, to keep up with the steering.
    /// Held longer, it lagged in every turn and swam like a snake. A little shake now and then is the smaller evil.
    static let usual = 0.2
    private let time: Double, near = 0.4
    /// Metres the line may lie beside a new look without moving at all, and the most it is ever left beside it.
    private let slack: Double, most: Double

    init(time: Double = LineSteadier.usual, slack: Double = 0, most: Double = .infinity) { self.time = time; self.slack = slack; self.most = most }

    mutating func reset() { line = nil; pace = [] }

    /// `turned` is clockwise radians and `moved` metres since the last update. `drift` is the angle between where
    /// the camera points and where the car is going.
    /// `still` means the car stands: there is nothing new to see, so no reason to think again.
    mutating func update(_ fresh: RoadLine, moved: Double, turned: Double, drift: Double, dt: Double, still: Bool = false) {
        // Rounded once on the way in. Doing it to the kept line would pile up frame after frame and cut every corner.
        var fresh = fresh
        fresh.round(passes: 2)
        guard let old = line, fresh.points.count > 2, old.points.count > 2 else { line = fresh; pace = []; return }
        // Where the car was, seen from where it is now.
        let c = cos(turned), s = sin(turned), way = turned / 2 + drift
        // The camera sits ahead of the rear wheels the car pivots about, so it also swings sideways.
        let origin = SIMD2(moved * sin(way) + turned * Self.leadOfRearWheels, moved * cos(way))
        let carried = old.points.map { p -> SIMD2<Double> in
            let q = p - origin
            return [q.x * c - q.y * s, q.x * s + q.y * c]
        }
        let kept = RoadLine(points: carried, along: old.along)
        // Standing still there is nothing new to see: after a moment to settle, the plan stays exactly as it is.
        rest = still ? rest + dt : 0
        var out = fresh, last: Int?, speeds = [SIMD2<Double>](repeating: .zero, count: fresh.points.count)
        for i in fresh.points.indices {
            let d = Double(i) * RoadLine.step, from = d + moved
            // Where there was no line yet, it carries on from the piece that was there, and comes round with it.
            guard from <= Double(old.points.count - 1) * RoadLine.step else {
                if i > 0, let l = last { out.points[i] += (out.points[l] - fresh.points[l]) * exp(-Double(i - l) / 10); speeds[i] = speeds[l] }
                continue
            }
            last = i
            let was = kept.at(from)
            if rest > 1.5 { out.points[i] = was; continue }
            // The line glides over the ground toward the newest look like a thing with weight: it never jumps, and never
            // changes its speed at once either. That is what the eye takes for shaking.
            let j = Int(from), f = from - Double(j)
            var v = j + 1 < pace.count ? pace[j] + (pace[j + 1] - pace[j]) * f : .zero
            v = [v.x * c - v.y * s, v.x * s + v.y * c]
            let w = 2 / (time * min(1, near + d / 20)), x = w * dt, k = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x)
            var gap = was - fresh.points[i]
            // What stays within the slack is none of its business: only the rest pulls at it.
            let far = simd_length(gap), rest = far > 0 ? gap * min(1, slack * min(1, d / 8) / far) : .zero
            gap -= rest
            let t = (v + gap * w) * dt
            speeds[i] = (v - t * w) * k
            var beside = rest + (gap + t) * k
            if simd_length(beside) > most { beside *= most / simd_length(beside) }
            out.points[i] = fresh.points[i] + beside
        }
        line = out
        pace = speeds
    }
}

/// Eases a number toward its target with no sudden change in speed.
struct Eased {
    private(set) var value: Double
    private var speed = 0.0
    init(_ v: Double) { value = v }

    mutating func move(to target: Double, time: Double, dt: Double) {
        guard dt > 0 else { return }
        // Critically damped spring.
        let w = 2 / time, x = w * dt, k = 1 / (1 + x + 0.48 * x * x + 0.235 * x * x * x)
        let change = value - target, t = (speed + w * change) * dt
        speed = (speed - w * t) * k
        value = target + (change + t) * k
    }
}
