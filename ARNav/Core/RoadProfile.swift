import Foundation

/// Height of the road surface ahead, relative to the road under the car.
struct RoadProfile: Equatable {
    static let step = 2.0
    /// Metres of rise at 0, 2, 4… metres ahead.
    var heights: [Double]
    static let flat = RoadProfile(heights: [0])

    init(heights: [Double]) { self.heights = heights }

    /// A hill that steepens evenly, reaching `rise` radians above the car's own slope as seen at `distance`.
    init(angle rise: Double, at distance: Double = 80) {
        heights = (0...80).map { i in
            let d = Double(i) * Self.step
            return d <= distance ? rise * d * d / distance : rise * (2 * d - distance)
        }
    }

    func height(at distance: Double) -> Double {
        guard heights.count > 1 else { return 0 }
        let p = max(0, distance / Self.step), i = min(Int(p), heights.count - 2)
        return heights[i] + (heights[i + 1] - heights[i]) * (p - Double(i))
    }
}

/// Splits the phone's gravity pitch into a fixed mounting angle and short bumps. The slow part of the
/// signal is the hill itself, which tilts the car and the road together, so it must not move the path.
struct RoadPitchFilter {
    private var slow = 0.0
    private var mount = 0.0
    private var shown: Eased?
    private var seen = 0
    private(set) var looks = 0
    /// True once lane lines have pinned down the camera angle.
    var locked: Bool { seen >= 5 }
    private var bump = 0.0
    /// Bounce of the moment.
    var bounce: Double { bump }
    var pitch: Double? { shown.map { $0.value + bump } }
    /// The mounting angle alone, without the bounce of the moment.
    var fixed: Double? { shown?.value }

    mutating func update(gravityPitch g: Double, moving: Bool, dt: Double) {
        guard shown != nil else { slow = g; mount = g; shown = Eased(g); return }
        slow += (g - slow) * (1 - exp(-dt / 0.4))
        // Roads are level on average, so the long-run mean is the mount. While stopped, trust gravity faster:
        // that is when the phone gets re-aimed.
        mount += (g - mount) * (1 - exp(-dt / (moving ? 240 : 20)))
        bump = g - slow
        shown?.move(to: mount, time: looks < 4 ? 0.15 : looks < 12 ? 0.4 : 1.1, dt: dt)
    }

    /// Takes in a direct measurement of the camera's angle to the road, made from the picture.
    mutating func observe(_ measured: Double, gain: Double) {
        guard shown != nil else { return }
        looks += 1
        // The first few looks are simply averaged, so the angle is right almost at once.
        let k = locked ? gain : max(gain > 0.05 ? 0.35 : 0.12, 1 / Double(looks))
        mount += (measured - bump - mount) * k
        if gain > 0.05 { seen += 1 }
    }
}

/// How far the camera leans sideways against the road. Gravity cannot say while driving: in a turn it points outward
/// with the pull, by ten degrees in a brisk one. The camera is fixed to the car and the car stands on its wheels, so
/// the lean hardly changes, and the driving model, which sees the road lines tilt, shows what it is.
struct RoadRoll {
    private(set) var value = 0.0
    private var looks = 0.0, started = false
    private var odd = 0.0
    /// How many looks at the road the first word of gravity is worth: a lot when parked, little when already driving.
    private var first = 2.0
    /// The model sees this much of a lean it is not told about. Measured on real drives.
    private static let share = 0.43

    mutating func reset() { looks = 0 }

    /// Counts until the road has been seen, and later only when the phone was plainly moved in its holder.
    mutating func gravity(_ g: Double, still: Bool, dt: Double) {
        guard started else {
            // Parked, gravity is right. Already driving it may be far off, and holders are mostly level.
            let most = still ? 0.35 : 0.04
            value = max(-most, min(most, g))
            first = still ? 10 : 4
            started = true
            return
        }
        if looks < 1, still {
            value += (max(-0.35, min(0.35, g)) - value) * (1 - exp(-dt / 0.5))
            first = 10
        }
        odd = still && abs(g - value) > 0.21 ? odd + dt : 0
        if odd > 4 { value = g; looks = 0; odd = 0; first = 10 }
    }

    /// `slope` is the sideways slope of the road in the model's answer to a picture that was levelled by `used`.
    mutating func see(slope: Double, used: Double, weight: Double) {
        guard started else { return }
        looks += weight
        value += (max(-0.35, min(0.35, used - slope / Self.share)) - value) * weight * max(1 / 300, 1 / (first + looks))
    }
}
