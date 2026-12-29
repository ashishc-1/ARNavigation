import Foundation

/// Lanes seen by the camera, measured on the road surface in metres right of the camera.
struct LaneLayout: Equatable {
    struct Line: Equatable { var x: Double; var coverage: Double; var yellow: Bool; var tint = 0.0
        /// How far ahead it runs without a break.
        var solid = 0.0
        /// Dashed here but solid a little further on: by the time the car has moved over, it would be crossing it.
        var closes = false
        var crossable: Bool { !yellow && coverage < 0.62 } }
    var lines: [Line]
    /// Sideways drift of the lines per metre ahead.
    var slope: Double
    var center: Double
    var width: Double
    /// Lanes that can be moved into on each side.
    var left: Int
    var right: Int
    /// False when the line on that side can be crossed but nothing shows what lies beyond it.
    var leftKnown = true
    var rightKnown = true
    /// There is a lane on that side, but the line before it is solid: too late to move over.
    var leftBarred = false
    var rightBarred = false
    /// Road enough for a lane on the right, but no line on its far side. It may just as well be where people park.
    var rightMaybe = false
    /// How far ahead the lines of the own lane run without a break.
    var leftSolid = 0.0
    var rightSolid = 0.0
}

/// Finds painted lines by looking at the road from above.
enum LaneDetector {
    struct Pixel { var luma: Double; var blue: Double; var road: Bool }
    static let rows = stride(from: 7.0, through: 34, by: 0.5).map { $0 }
    private static let half = 9.0, cell = 0.1, columns = 181

    /// `look(right, forward)` returns the pixel showing that spot on the road, or nil if it is out of view.
    static func detect(_ look: (Double, Double) -> Pixel?) -> (layout: LaneLayout?, score: Double) {
        var ridge = [[Double]](), seen = [[Bool]](), blue = [[Double]]()
        for d in rows {
            let px = (0..<columns).map { look(Double($0) * cell - half, d) }
            // The gap grows with distance because far lines blur across more road.
            let gap = d < 16 ? 2 : 3
            var r = [Double](repeating: 0, count: columns)
            for i in gap..<(columns - gap) {
                guard let c = px[i], let a = px[i - gap], let b = px[i + gap], c.road, a.road || b.road else { continue }
                r[i] = max(0, min(c.luma - a.luma, c.luma - b.luma))
            }
            ridge.append(r)
            seen.append(px.map { $0?.road ?? false })
            blue.append(px.map { $0?.blue ?? 128 })
        }
        let hit = 7.0
        // All lines on a road are parallel, so find the one direction that lines most of them up.
        var best: (score: Double, slope: Double, sums: [Double]) = (0, 0, [])
        for k in -8...8 {
            let slope = Double(k) * 0.0125
            var sums = [Double](repeating: 0, count: columns)
            for (j, d) in rows.enumerated() {
                let shift = Int((slope * d / cell).rounded())
                for i in 0..<columns where i + shift >= 0 && i + shift < columns { sums[i] += min(20, ridge[j][i + shift]) }
            }
            let score = sums.reduce(0) { $0 + $1 * $1 }
            if score > best.score { best = (score, slope, sums) }
        }
        guard best.score > 0 else { return (nil, 0) }

        var lines: [LaneLayout.Line] = [], taken = [Bool](repeating: false, count: columns)
        for i in best.sums.indices.sorted(by: { best.sums[$0] > best.sums[$1] }) where !taken[i] && best.sums[i] > 0 {
            var hits = 0, visible = 0, tint = 0.0, solid = 0.0, broken = false, far = (hits: 0, seen: 0)
            for (j, d) in rows.enumerated() {
                let c = i + Int((best.slope * d / cell).rounded())
                guard c >= 2, c < columns - 2, seen[j][c] else { continue }
                visible += 1
                if d >= 19 { far.seen += 1 }
                if d - max(solid, 7) > 2.5 { broken = true }
                guard let peak = (c - 1...c + 1).max(by: { ridge[j][$0] < ridge[j][$1] }), ridge[j][peak] > hit else { continue }
                hits += 1
                if d >= 19 { far.hits += 1 }
                if !broken { solid = d }
                tint += blue[j][max(0, peak - 5)] / 2 + blue[j][min(columns - 1, peak + 5)] / 2 - blue[j][peak]
            }
            for t in max(0, i - 16)...min(columns - 1, i + 16) { taken[t] = true }
            let coverage = visible > 0 ? Double(hits) / Double(visible) : 0
            guard visible >= 18, coverage > 0.17, hits >= 6 else { continue }
            lines.append(.init(x: Double(i) * cell - half, coverage: coverage, yellow: tint / Double(hits) > 5, tint: tint / Double(hits), solid: solid,
                               closes: far.seen > 14 && Double(far.hits) > 0.8 * Double(far.seen)))
            if lines.count == 8 { break }
        }
        lines.sort { $0.x < $1.x }

        // The two lines around the car must be one lane apart.
        let widths = 2.6...4.6
        var pair: (Int, Int)?
        for l in lines.indices where lines[l].x < 0.6 {
            for r in lines.indices where r > l && lines[r].x > -0.6 && widths.contains(lines[r].x - lines[l].x) {
                let mid = abs(lines[l].x + lines[r].x)
                if abs(lines[l].x + lines[r].x) / 2 < 1.9, pair.map({ mid < abs(lines[$0.0].x + lines[$0.1].x) }) ?? true { pair = (l, r) }
            }
        }
        guard let (l, r) = pair else { return (nil, 0) }
        let width = lines[r].x - lines[l].x, center = (lines[l].x + lines[r].x) / 2

        // Paint lined up in single columns: highest when the view from above is undistorted.
        let strength = lines.enumerated().reduce(0) { $0 + best.sums[Int((($1.element.x + half) / cell).rounded())] * ($1.offset == l || $1.offset == r ? 1 : 0.4) }

        func open(_ x: Double) -> Bool {
            guard abs(x) < half - 0.3 else { return false }
            var road = 0
            for (j, d) in rows.enumerated() {
                let c = Int(((x + best.slope * d + half) / cell).rounded())
                if c >= 0, c < columns, seen[j][c] { road += 1 }
            }
            return road * 10 >= rows.count * 6
        }
        var maybe = false
        func count(_ sign: Double) -> (Int, Bool) {
            var n = 0, edge = sign < 0 ? lines[l] : lines[r]
            let own = edge, other = sign < 0 ? lines[r] : lines[l]
            while n < 3, edge.crossable, open(edge.x + sign * width / 2),
                  let next = lines.first(where: { abs($0.x - (edge.x + sign * width)) < 0.8 }) {
                n += 1
                edge = next
            }
            if n == 0, own.crossable, open(edge.x + sign * 0.7), open(edge.x + sign * width / 2), open(edge.x + sign * (width - 0.7)) {
                // A full lane of road past a dashed line, ending at a curb instead of paint. On the right that is not
                // enough: cars park there. On the left it could be oncoming traffic, so the line must be plainly white:
                // worn yellow paint can look nearly white at dusk, but never as white as the line on the other side.
                if sign > 0 { maybe = true } else if own.tint < 2.5 && own.tint - other.tint < 1.6 { n = 1 }
            }
            return (n, n > 0 || !own.crossable)
        }
        func barred(_ sign: Double) -> Bool {
            let own = sign < 0 ? lines[l] : lines[r]
            return (!own.crossable || own.closes) && !own.yellow && open(own.x + sign * 0.7) && open(own.x + sign * width / 2)
        }
        let onLeft = count(-1), onRight = count(1)
        return (LaneLayout(lines: lines, slope: best.slope, center: center, width: width, left: onLeft.0, right: onRight.0,
                           leftKnown: onLeft.1, rightKnown: onRight.1, leftBarred: barred(-1), rightBarred: barred(1), rightMaybe: maybe,
                           leftSolid: lines[l].solid, rightSolid: lines[r].solid), strength)
    }
}

/// Steadies the detector: a layout has to be seen repeatedly before it is believed.
struct LaneTracker {
    private var recent: [(time: Double, layout: LaneLayout?)] = []
    private(set) var layout: LaneLayout?

    mutating func reset() { recent = []; layout = nil }

    mutating func add(_ new: LaneLayout?, at time: Double) {
        recent.append((time, new))
        recent.removeAll { time - $0.time > 4 || $0.time > time }
        let now = recent.filter { time - $0.time <= 1.5 }, good = now.compactMap(\.layout), long = recent.compactMap(\.layout)
        guard good.count >= 3, good.count * 2 >= now.count else { layout = nil; return }
        func median(_ v: [Double]) -> Double { v.sorted()[v.count / 2] }
        func common(_ v: [Int]) -> Int { Dictionary(grouping: v, by: { $0 }).max { ($0.value.count, -$0.key) < ($1.value.count, -$1.key) }!.key }
        /// Lanes on a side, believed only when most of the last few seconds agree that there is one.
        func lanes(_ side: KeyPath<LaneLayout, Int>, share: Double) -> Int {
            let open = long.filter { $0[keyPath: side] > 0 }
            guard long.count >= 6, Double(open.count) >= share * Double(long.count) else { return 0 }
            return common(open.map { $0[keyPath: side] })
        }
        var out = good.last!
        out.width = median(good.map(\.width))
        out.slope = median(good.map(\.slope))
        // Position moves quickly in a lane change, so use only the latest few.
        out.center = median(good.suffix(3).map(\.center))
        out.left = lanes(\.left, share: 0.75)
        out.right = lanes(\.right, share: 0.6)
        out.leftKnown = out.left > 0 || long.filter { $0.leftKnown && $0.left == 0 }.count * 10 > long.count * 6
        out.rightKnown = out.right > 0 || long.filter { $0.rightKnown && $0.right == 0 }.count * 10 > long.count * 6
        out.leftBarred = good.filter(\.leftBarred).count * 2 > good.count
        out.rightBarred = good.filter(\.rightBarred).count * 2 > good.count
        out.rightMaybe = out.right == 0 && long.filter { $0.rightMaybe || $0.right > 0 }.count * 10 >= long.count * 6
        layout = out
    }
}

/// Which lane to be in for the next turn, suggested before the map's own instruction.
struct LaneAdvice: Equatable {
    enum Reason { case turn, traffic }
    /// -1 is left, 1 is right.
    var side: Int
    /// Lanes still to cross; 0 means stay put, nil means the lanes could not be read.
    var lanes: Int?
    var reason = Reason.turn

    var text: String {
        let word = side < 0 ? "left" : "right"
        if reason == .traffic { return "\(word.capitalized) lane is moving faster" }
        switch lanes {
        case nil: return "Use the \(word) lane"
        case 0: return "Stay in this lane"
        case 1: return "Move \(word) one lane"
        case let n?: return "Move \(word) \(n) lanes"
        }
    }

    /// About 25 seconds of warning, plus time for each lane to cross.
    static func lookahead(speed: Double, lanes: Int) -> Double { max(250, speed * (25 + 6 * Double(max(0, lanes - 1)))) }

    /// `turning` is how many lanes, from that side, may turn there.
    static func advise(for maneuver: Maneuver?, distance: Double, speed: Double, layout: LaneLayout?,
                       turning: Int = 1, stretch: Double = 1) -> LaneAdvice? {
        guard let side = maneuver?.kind.side else { return nil }
        // Where the map says that several lanes turn, being in any of them will do.
        let lanes = layout.flatMap { side < 0 ? ($0.leftKnown ? $0.left : nil) : ($0.rightKnown ? $0.right : nil) }.map { max(0, $0 - (turning - 1)) }
        // Across a solid line, or with too little road left, a lane change is no help any more.
        if layout.map({ side < 0 ? $0.leftBarred : $0.rightBarred }) ?? false { return nil }
        if let lanes, lanes > 0, distance < max(50, speed * 5) { return nil }
        guard distance > 25, distance < lookahead(speed: speed, lanes: lanes ?? 1) * stretch else { return nil }
        return LaneAdvice(side: side, lanes: lanes)
    }
}

extension Maneuver.Kind {
    var side: Int? {
        switch self {
        case .left, .slightLeft, .uTurn: -1
        case .right, .slightRight: 1
        default: nil
        }
    }
}
