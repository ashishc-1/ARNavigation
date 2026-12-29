import Foundation
import simd

/// Where the car has been since the start of the drive, by speed and gyro alone.
struct Odometer {
    private(set) var here = SIMD2<Double>.zero
    /// Clockwise radians.
    private(set) var facing = 0.0
    private(set) var gone = 0.0
    private var trail: [(time: Double, frame: Frame)] = []

    /// Converts between the view from the car at one moment and the fixed ground.
    struct Frame {
        var here: SIMD2<Double>, c: Double, s: Double, gone = 0.0
        var facing: Double { atan2(s, c) }
        func ground(_ p: SIMD2<Double>) -> SIMD2<Double> { here + SIMD2(p.x * c + p.y * s, p.y * c - p.x * s) }
        func view(_ q: SIMD2<Double>) -> SIMD2<Double> { let o = q - here; return SIMD2(o.x * c - o.y * s, o.x * s + o.y * c) }
    }
    var frame: Frame { Frame(here: here, c: cos(facing), s: sin(facing), gone: gone) }
    func frame(at time: Double) -> Frame { trail.last { $0.time <= time + 0.001 }?.frame ?? trail.first?.frame ?? frame }

    mutating func move(_ metres: Double, turned: Double, drift: Double, at time: Double) {
        let way = facing + turned / 2 + drift, across = facing + turned / 2
        here += SIMD2(sin(way), cos(way)) * metres + SIMD2(cos(across), -sin(across)) * turned * LineSteadier.leadOfRearWheels
        facing += turned
        gone += metres
        trail.append((time, frame))
        if trail.count > 120 { trail.removeFirst(40) }
    }
}
