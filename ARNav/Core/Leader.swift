import Foundation
import simd

/// The vehicle ahead, followed over the ground. Where it has just driven there is road, in the right lane, and a way
/// round the corner that a car can take, so as long as it goes where the route goes there is no better guide.
struct Leader {
    /// Where its middle has been, about every half metre, oldest first, in the odometer's ground frame.
    private(set) var trail: [SIMD2<Double>] = []
    private(set) var place = SIMD2<Double>.zero
    private(set) var pace = SIMD2<Double>.zero
    private(set) var seenAt = -Double.infinity

    /// The driving model gives a place about this far ahead of the rear bumper.
    static let tail = 1.2

    mutating func reset() { self = Leader() }

    func isSeen(at time: Double) -> Bool { time - seenAt < 0.8 }
    func now(at time: Double) -> SIMD2<Double> { place + pace * max(0, min(0.6, time - seenAt)) }

    /// `cars` are the vehicles the camera's outlines show, by where their middle stands on the ground, `eye` is the
    /// camera and `way` the line ahead. `hint` is where the driving model has the car ahead: it knows the distance
    /// better, but it also puts one where there is none, or on the line instead of where the car is. So it never counts
    /// alone.
    mutating func look(_ cars: [SIMD2<Double>], from eye: SIMD2<Double>, along way: [SIMD2<Double>], hint: SIMD2<Double>?, time: Double) {
        let dt = time - seenAt
        func beside(_ p: SIMD2<Double>) -> Double { way.map { simd_length($0 - p) }.min() ?? .infinity }
        func agrees(_ p: SIMD2<Double>, _ h: SIMD2<Double>) -> Bool {
            let a = p - eye, b = h - eye, far = max(1, simd_length(a))
            return abs(a.x * b.y - a.y * b.x) / far / max(1, simd_length(b)) < 0.08 && abs(simd_length(b) - far) < max(3, far * 0.35)
        }
        // Which way a car stands is seen exactly, how far only roughly. The driving model knows that better.
        let cars = cars.map { p in hint.map { agrees(p, $0) ? eye + (p - eye) * ((1 + simd_length($0 - eye) / max(1, simd_length(p - eye))) / 2) : p } ?? p }
        // The nearest one on the line is the one to go by.
        let next = cars.filter { p in beside(p) < 1.3 + simd_length(p - eye) * 0.05 || hint.map { agrees(p, $0) } ?? false }
            .min { simd_length_squared($0 - eye) < simd_length_squared($1 - eye) }
        var own: SIMD2<Double>?
        if dt < 1.5, dt > 0 {
            let guess = place + pace * dt, far = max(3, simd_length(guess - eye)), ray = (guess - eye) / far
            func miss(_ p: SIMD2<Double>) -> Double {
                let off = p - guess, out = simd_dot(off, ray), side = off.x * ray.y - off.y * ray.x
                return pow(out / (1.5 + far * 0.15 + dt), 2) + pow(side / (0.9 + far * 0.03 + dt), 2)
            }
            own = cars.min { miss($0) < miss($1) }.flatMap { miss($0) < 1 ? $0 : nil }
            if let p = own {
                let off = p - guess, out = ray * simd_dot(off, ray), side = off - out
                // Fresh on its heels, what is seen counts for more than what was thought.
                looks += 1
                let new = 1 / Double(looks)
                place = guess + out * max(0.3, new) + side * max(0.6, new)
                pace += (out * max(0.06, new * 0.5) + side * max(0.12, new * 0.5)) / max(0.1, dt)
                seenAt = time
                note()
            }
        }
        // Another one has come in between, or this one is gone. It has to be there for a few looks.
        guard let n = next, own == nil || simd_length(n - eye) < simd_length(place - eye) - 4 else { other = nil; return }
        if let o = other, time - o.time < 0.5, simd_length(o.place - n) < 2.5 + simd_length(n - eye) * 0.1 {
            other = (n, time, o.looks + 1, o.first, o.since)
            // How fast it goes shows from the first looks already. A car taken to stand would be lost again at once.
            if o.looks + 1 >= 3 { start(n, time, (n - o.first) / max(0.1, time - o.since)); other = nil }
        } else { other = (n, time, 1, n, time) }
    }

    private var other: (place: SIMD2<Double>, time: Double, looks: Int, first: SIMD2<Double>, since: Double)?
    private var looks = 0

    private mutating func note() {
        guard let last = trail.last else { trail = [place]; return }
        let step = place - last, way = trail.count > 2 ? last - trail[trail.count - 3] : pace
        // Its distance wavers; only real progress makes a track.
        if simd_length(step) > 0.5, simd_dot(step, way) > 0 {
            trail.append(place)
            if trail.count > 160 { trail.removeFirst(40) }
        }
    }

    private mutating func start(_ at: SIMD2<Double>, _ time: Double, _ speed: SIMD2<Double>) {
        trail = [at]; place = at; pace = speed; seenAt = time; looks = 1
    }

    /// The way it is heading, clockwise radians, once it has moved far enough to tell.
    var heading: Double? {
        guard let a = trail.last, let b = trail.last(where: { simd_length(a - $0) > 3 }) else { return nil }
        return atan2(a.x - b.x, a.y - b.y)
    }

    /// Its track from `ahead` metres in front of `spot` on, evened out. Nil when it did not come by here.
    func track(from spot: SIMD2<Double>, facing: Double, ahead: Double) -> [SIMD2<Double>]? {
        guard trail.count > 3 else { return nil }
        let front = SIMD2(sin(facing), cos(facing)), side = SIMD2(front.y, -front.x)
        var line = trail
        for _ in 0..<4 { for i in 1..<(line.count - 1) { line[i] = line[i - 1] * 0.25 + line[i] * 0.5 + line[i + 1] * 0.25 } }
        // The stretch behind the car, or beside it, has been driven already.
        let near = line.indices.min { simd_length_squared(line[$0] - spot) < simd_length_squared(line[$1] - spot) }!
        let gap = line[near] - spot
        if near > 0 || simd_dot(gap, front) < 2 { guard abs(simd_dot(gap, side)) < 3, simd_length(gap) < 4 else { return nil } }
        var i = near, run = near == 0 ? simd_length(gap) : 0
        while run < ahead, i < line.count - 1 { run += simd_length(line[i + 1] - line[i]); i += 1 }
        return i < line.count - 1 ? Array(line[i...]) : nil
    }
}
