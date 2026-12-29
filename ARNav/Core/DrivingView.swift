import Foundation
import simd

/// What the driving model makes of the road at one moment: comma's openpilot model, used here only to see.
/// Places are metres right of and ahead of the camera, along the way the car is travelling.
struct DrivingView {
    struct Spot { var x, y, down: Double }
    /// Things a route can say are coming. The model takes them as a hint and finds the way itself.
    enum Hint: Int { case none, turnLeft, turnRight, moveLeft, moveRight, keepLeft, keepRight }

    static let count = 33
    static let times = (0..<count).map { 10 * pow(Double($0) / 32, 2) }
    static let distances = (0..<count).map { 192 * pow(Double($0) / 32, 2) }

    var time = 0.0
    /// Where a driver would go over the next ten seconds, and how unsure that is across the path, in metres. Not knowing
    /// how fast the car will go blurs a place along the path; that says nothing against the path itself.
    var path: [Spot]
    var doubt: [Double]
    /// Far left, left, right and far right lane lines, at `distances`, and how likely each is there.
    var lines: [[Spot]]
    var lineChance: [Double]
    var edges: [[Spot]]
    var edgeDoubt: [Double]
    /// The car's own movement as seen, metres per second: ahead, right, down.
    var motion: SIMD3<Double>
    var spin: SIMD3<Double>
    var cameraHeight: Double
    /// The vehicle ahead: metres right of and ahead of the camera, and how likely it is there.
    var lead: (x: Double, y: Double, chance: Double)
    /// Where the path comes to a stop, if it does.
    var halt: Double?

    /// Where each answer sits in a model's row of numbers.
    struct Layout {
        var plan, guesses, lines, chances, edges, pose, road, lead, leadGuesses, leadChance, memory, memorySize, count: Int

        /// openpilot 0.9.7: five guesses at the path, two at the car ahead, each with a weight.
        static let small = Layout(plan: 0, guesses: 5, lines: 4955, chances: 5483, edges: 5491, pose: 5948, road: 5978, lead: 5755,
                                  leadGuesses: 2, leadChance: 5857, memory: 5992, memorySize: 512, count: 6504)
        /// openpilot 1.0: one answer to each question.
        static let big = Layout(plan: 917, guesses: 1, lines: 0, chances: 528, edges: 536, pose: 887, road: 905, lead: 1907,
                                leadGuesses: 1, leadChance: 2051, memory: 2066, memorySize: 16384, count: 18452)
    }

    init?(_ o: UnsafeBufferPointer<Float>, layout l: Layout = .small, time: Double) {
        guard o.count >= l.count else { return nil }
        self.time = time
        let n = Self.count
        let best = l.plan + (l.guesses > 1 ? (0..<l.guesses).max { o[l.plan + $0 * 991 + 990] < o[l.plan + $1 * 991 + 990] }! * 991 : 0)
        let path = (0..<n).map { i in let a = best + i * 15; return Spot(x: Double(o[a + 1]), y: Double(o[a]), down: Double(o[a + 2])) }
        self.path = path
        doubt = (0..<n).map { i in
            let a = max(0, i - 1), b = min(n - 1, i + 1), way = atan2(path[b].x - path[a].x, path[b].y - path[a].y)
            let ahead = exp(Double(o[best + 495 + i * 15])), aside = exp(Double(o[best + 495 + i * 15 + 1]))
            return abs(aside * abs(cos(way)) - ahead * abs(sin(way)))
        }
        func curve(_ from: Int) -> [Spot] {
            (0..<n).map { i in Spot(x: Double(o[from + i * 2]), y: Self.distances[i], down: Double(o[from + i * 2 + 1])) }
        }
        lines = (0..<4).map { curve(l.lines + $0 * 66) }
        lineChance = (0..<4).map { 1 / (1 + exp(-Double(o[l.chances + $0 * 2 + 1]))) }
        edges = (0..<2).map { curve(l.edges + $0 * 66) }
        edgeDoubt = (0..<2).map { exp(Double(o[l.edges + 132 + $0 * 66])) }
        motion = SIMD3(Double(o[l.pose]), Double(o[l.pose + 1]), Double(o[l.pose + 2]))
        spin = SIMD3(Double(o[l.pose + 3]), Double(o[l.pose + 4]), Double(o[l.pose + 5]))
        cameraHeight = Double(o[l.road + 2])
        let guess = l.leadGuesses > 1 && o[l.lead + 48] < o[l.lead + 51 + 48] ? l.lead + 51 : l.lead
        lead = (Double(o[guess + 1]), Double(o[guess]), 1 / (1 + exp(-Double(o[l.leadChance]))))
        // The last two seconds of the path hardly move.
        halt = path[n - 1].y - path[n - 5].y < 0.6 ? path[n - 1].y : nil
        guard path.allSatisfy({ $0.x.isFinite && $0.y.isFinite }) else { return nil }
    }

    /// How the road slopes sideways, clockwise radians, by the heights of the lines and edges beside the car. Nil when
    /// too little of it is seen.
    var sideSlope: (slope: Double, weight: Double)? {
        var n = 0.0, x = 0.0, z = 0.0, xx = 0.0, xz = 0.0
        for (line, w) in zip(lines + edges, lineChance + edgeDoubt.map { $0 < 0.6 ? 0.5 : 0.05 }) {
            for q in line[4...12] { n += w; x += w * q.x; z += w * q.down; xx += w * q.x * q.x; xz += w * q.x * q.down }
        }
        let wide = n * xx - x * x
        guard n > 1, wide > n * n * 1.5 * 1.5 else { return nil }
        return ((n * xz - x * z) / wide, min(1, n / 10))
    }
}
