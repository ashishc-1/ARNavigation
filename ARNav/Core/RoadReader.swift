import CoreGraphics
import Foundation

/// What one camera frame says about the road. Built only from that frame.
struct RoadReading {
    struct Vehicle: Equatable { var x: Double; var distance: Double }
    var time = 0.0
    var lanes: LaneLayout?
    /// Camera pitch relative to the road surface near the car, when lane lines make it measurable.
    var pitch: Double?
    /// How far the road ahead rises above (or falls below) the plane the car is on, in radians.
    var hill: Double?
    /// Camera pitch that would put flat road where the visible road ends: a rough fallback for `pitch`.
    var horizonPitch: Double?
    /// Camera pitch worked out from the size and position of cars nearby.
    var carPitch: Double?
    var trust = 0.0
    var vehicles: [Vehicle] = []
    /// The rear of every vehicle by its outline alone, each car apart even where they overlap in the picture.
    var outlines: [Vehicle] = []
    /// Which sideways place of the new road keeps the turn on the pavement best, when a corner is ahead.
    var exitShift: Double?
    /// Place along the route where the road goes out of view, or nil when it stays visible as far as was checked.
    var sightEnd: Double?
    var sightChecked = false
    /// Where along the path something standing in the way begins to hide it.
    var cutAt: Double?
    /// The same for vehicles alone.
    var carAt: Double?
    var lamps: [Lamp] = []
    var stopLines: [Double] = []
    /// The way each of them faces, clockwise radians from straight ahead.
    var stopFaces: [Double] = []
    /// How far ahead the lane could be searched for them.
    var stopClear = 0.0
    /// How much spots on the road just ahead stand out like paint: metres right of and ahead of the camera.
    var paint: [(right: Double, ahead: Double, paint: Float)] = []
    /// Where the car's own hood begins in front of the driver: below the middle of the picture, for one metre of depth.
    var hood: Double?
    /// The picture's own word on what is road, for places picked later.
    var view: RoadView?
    /// Pixels per radian of the frame the lamps were measured in.
    var focal = 900.0
    /// Column of the frame that lies straight ahead of the camera.
    var middle = 0.0
}

/// Class map from the segmentation model: 448×448 labels covering the whole frame.
struct RoadMask {
    static let side = 448
    var labels: [UInt8]
    static let road: UInt8 = 149
    static func isVehicle(_ c: UInt8) -> Bool { c == 1 || c == 2 || c == 3 || c == 4 || c == 6 || c == 7 || c == 8 }
    /// Paint, crossings and paths are sometimes labelled as pavement or floor.
    /// Dark, smooth road is sometimes taken for water, river or sea.
    static func isDrivable(_ c: UInt8) -> Bool { c == road || c == 178 || c == 148 || c == 155 }

    /// Flat surfaces the path may cross: road, pavement, floor, bridge deck, gravel, sand, snow.
    /// Everything else in the picture (hillside, wall, fence, tree, pole, building) hides it.
    static func isSurface(_ c: UInt8) -> Bool { isDrivable(c) || [191, 190, 95, 125, 154, 159].contains(c) }

    /// Pixels where something stands in front of the road. Only things that rise above the horizon can hide
    /// ground; a patch, painted word or shadow lying wholly below it is flat, whatever the model calls it.
    func blocked(horizon: Int) -> [Bool] {
        standing(labels.map { !Self.isSurface($0) && !Self.isVehicle($0) }, above: horizon)
    }

    /// Vehicles, minus mistakes. A roof is about as high as the camera, so a real vehicle reaches the horizon;
    /// a "vehicle" lying wholly below it is a dark patch of road. The car's own hood is kept up to its
    /// learned edge, so road that blends into it is not taken with it.
    func vehicles(horizon: Int, hood: HoodLine = HoodLine()) -> [Bool] {
        standing(labels.map(Self.isVehicle), above: horizon + Self.side / 18, hood: hood)
    }

    /// Keeps only connected groups that reach up to `row`.
    private func standing(_ pixels: [Bool], above row: Int, hood: HoodLine? = nil) -> [Bool] {
        let n = Self.side
        var out = pixels, seen = [Bool](repeating: false, count: n * n)
        for start in 0..<(n * n) where pixels[start] && !seen[start] {
            var stack = [start], group: [Int] = [], keep = false, bottom = false
            seen[start] = true
            while let i = stack.popLast() {
                group.append(i)
                let x = i % n, y = i / n
                if y <= row { keep = true }
                if y == n - 1 { bottom = true }
                for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let a = x + dx, b = y + dy
                    guard a >= 0, b >= 0, a < n, b < n, pixels[b * n + a], !seen[b * n + a] else { continue }
                    seen[b * n + a] = true
                    stack.append(b * n + a)
                }
            }
            if keep { continue }
            for i in group {
                let ownHood = bottom && hood.map { !$0.isKnown || i / n >= $0.top(i % n) - 3 } ?? false
                if !ownHood { out[i] = false }
            }
        }
        return out
    }

    /// Almost everything between the hood and the far road is taken for one car: dark road that ran together with the hood.
    /// Even close behind a vehicle there is road to see on both sides of it.
    var isBroken: Bool {
        let n = Self.side
        var cars = 0
        for y in stride(from: n * 9 / 16, to: n * 23 / 32, by: 4) { for x in stride(from: 0, to: n, by: 4) where Self.isVehicle(labels[y * n + x]) { cars += 1 } }
        return Double(cars) > 0.7 * Double((n * 5 / 32 / 4) * (n / 4))
    }

    /// The same picture with every "vehicle" that is joined to its lower edge taken for road.
    var clearedFromBelow: RoadMask {
        let n = Self.side
        var out = labels, stack = (0..<n).map { (n - 1) * n + $0 }.filter { Self.isVehicle(labels[$0]) }
        for i in stack { out[i] = Self.road }
        while let i = stack.popLast() {
            let x = i % n
            for j in [x > 0 ? i - 1 : -1, x < n - 1 ? i + 1 : -1, i - n, i + n] where j >= 0 && j < n * n && Self.isVehicle(out[j]) {
                out[j] = Self.road
                stack.append(j)
            }
        }
        return RoadMask(labels: out)
    }

    func label(_ p: CGPoint, in size: CGSize) -> UInt8? {
        let x = Int(p.x / size.width * CGFloat(Self.side)), y = Int(p.y / size.height * CGFloat(Self.side))
        guard x >= 0, y >= 0, x < Self.side, y < Self.side else { return nil }
        return labels[y * Self.side + x]
    }
}

/// What a picture shows at places on the ground, as laid out by the pose it was drawn with.
struct RoadView {
    let mask: RoadMask, projector: GroundProjector

    /// How much of the ground right where something would stand is road: metres right of, ahead of and above the road under the
    /// camera. Nil where that is out of the picture or behind a vehicle.
    func road(at p: SIMD3<Double>, wide: Double = 1.3) -> Double? {
        var road = 0.0, all = 0
        let row = Double(projector.viewSize.height) / Double(RoadMask.side)
        for k in -2...2 {
            guard let q = projector.project(right: p.x + Double(k) * wide / 2, forward: p.y, up: p.z) else { continue }
            for down in [0, 1.5] {
                guard let c = mask.label(CGPoint(x: Double(q.x), y: Double(q.y) + down * row), in: projector.viewSize), !RoadMask.isVehicle(c) else { continue }
                all += 1
                // The stripes of a crossing are often taken for pavement.
                road += RoadMask.isDrivable(c) ? 1 : RoadMask.isSurface(c) ? 0.35 : 0
            }
        }
        return all < 4 ? nil : road / Double(all)
    }
}

/// Settles what each part of the picture shows over the last three looks. A wiper crossing the glass, or one bad
/// look, neither cuts a hole in the line nor makes a car vanish.
struct MaskKeeper {
    private var last: [[UInt8]] = []
    private var bearing: Double?
    private var settled: RoadMask?, skipped = 0

    mutating func reset() { last = []; bearing = nil; settled = nil; skipped = 0 }

    /// `facing` is where the car points, clockwise radians, and `focal` the focal length as a share of the width.
    mutating func settle(_ mask: RoadMask, facing: Double = 0, focal: Double = 1) -> RoadMask {
        // A look that failed altogether is left out. When it goes on, what hangs together with the hood is road: a truck
        // right in front has a strip of road before it.
        if mask.isBroken, let settled, skipped < 2 { skipped += 1; return settled }
        if !mask.isBroken { skipped = 0 }
        let out = settle(good: mask.isBroken ? mask.clearedFromBelow : mask, facing: facing, focal: focal)
        settled = out
        return out
    }

    private mutating func settle(good mask: RoadMask, facing: Double, focal: Double) -> RoadMask {
        // How far the whole picture slid sideways since the last look because the car turned.
        let slid = bearing.map { -tan(max(-0.5, min(0.5, remainder(facing - $0, 2 * .pi)))) * focal * Double(RoadMask.side) } ?? 0
        bearing = facing
        last.append(mask.labels)
        if last.count > 3 { last.removeFirst() }
        guard last.count == 3 else { return mask }
        func group(_ c: UInt8) -> Int { RoadMask.isVehicle(c) ? 1 : RoadMask.isSurface(c) ? 0 : 2 }
        var out = mask.labels
        let a = last[0], b = last[1], (known, coming) = Self.moved(mask.labels, from: b, slid: slid)
        for i in out.indices {
            let now = group(out[i]), before = group(b[i])
            // Two looks that agree outvote the newest one. Road that comes free again is believed at once, though:
            // a car that has moved on must not leave a hole in the line.
            if now != before, before == group(a[i]), now != 0 || before == 2, !known[i] { out[i] = b[i] }
        }
        for (i, c) in coming { out[i] = c }
        return RoadMask(labels: out)
    }

    /// Vehicles that were already there a look ago, only somewhere else. Their new place counts at once, or the line
    /// would run across a car that is crossing. A patch that reaches the hood may be a wiper and has to wait.
    /// `coming` is where such a car will be by the time this look is on screen.
    private static func moved(_ now: [UInt8], from before: [UInt8], slid: Double) -> (known: [Bool], coming: [(Int, UInt8)]) {
        let n = RoadMask.side, car = now.map(RoadMask.isVehicle)
        var out = [Bool](repeating: false, count: n * n), seen = out, coming: [(Int, UInt8)] = []
        for start in 0..<(n * n) where car[start] && !seen[start] {
            var stack = [start], group: [Int] = [], shared = 0, bottom = false
            seen[start] = true
            while let i = stack.popLast() {
                group.append(i)
                if RoadMask.isVehicle(before[i]) { shared += 1 }
                let x = i % n
                if i >= n * (n - 2) { bottom = true }
                for j in [x > 0 ? i - 1 : i, x < n - 1 ? i + 1 : i, i - n, i + n] where j >= 0 && j < n * n && car[j] && !seen[j] {
                    seen[j] = true
                    stack.append(j)
                }
            }
            guard !bottom, shared * 5 >= group.count else { continue }
            for i in group { out[i] = true }
            // How far each edge moved since then: left and right row by row, the wheels column by column.
            var rows: [Int: (Int, Int)] = [:], foot: [Int: Int] = [:]
            for i in group {
                let x = i % n, y = i / n, r = rows[y] ?? (n, -1)
                rows[y] = (min(r.0, x), max(r.1, x))
                foot[x] = max(foot[x] ?? 0, y)
            }
            func was(_ x: Int, _ y: Int) -> Bool { x >= 0 && y >= 0 && x < n && y < n && RoadMask.isVehicle(before[y * n + x]) }
            var left: [Int: Int] = [:], right = left, down = left
            for (y, r) in rows {
                guard var a = (r.0...r.1).first(where: { was($0, y) }), var b = (r.0...r.1).last(where: { was($0, y) }) else { continue }
                while was(a - 1, y) { a -= 1 }
                while was(b + 1, y) { b += 1 }
                left[y] = r.0 - a
                right[y] = r.1 - b
            }
            for (x, y) in foot {
                guard var a = stride(from: y, through: max(0, y - 25), by: -1).first(where: { was(x, $0) }) else { continue }
                while was(x, a + 1) { a += 1 }
                down[x] = y - a
            }
            // A look is about one and a half looks old, on average, while it is shown. The middle value of the
            // neighbours leaves out stray edges.
            func ahead(_ v: [Int: Int], _ k: Int, _ still: Double) -> Int {
                let near = (k - 7...k + 7).compactMap { v[$0] }.sorted()
                guard near.count > 5 else { return 0 }
                let m = (Double(near[near.count / 2]) - still) * 1.5
                return abs(m) < 3 ? 0 : Int(max(-40, min(40, m)))
            }
            for (y, e) in rows {
                for x in stride(from: e.0 - 1, through: max(0, e.0 + ahead(left, y, slid)), by: -1) { coming.append((y * n + x, now[y * n + e.0])) }
                for x in stride(from: e.1 + 1, through: min(n - 1, e.1 + ahead(right, y, slid)), by: 1) { coming.append((y * n + x, now[y * n + e.1])) }
            }
            for (x, e) in foot {
                for y in stride(from: e + 1, through: min(n - 1, e + min(12, ahead(down, x, 0))), by: 1) { coming.append((y * n + x, now[e * n + x])) }
            }
        }
        return (out, coming)
    }
}

/// Learns where the car's own hood ends in the picture. The hood never moves, so one smooth line serves for good.
struct HoodLine {
    private var history: [[Int]] = []
    private var line: [Int] = []
    private var looks = 0

    mutating func add(_ mask: RoadMask) {
        let n = RoadMask.side
        history.append((0..<n).map { x in
            var y = n - 1
            // Skip a dashboard or reflection at the very bottom, then follow the hood up.
            while y > n * 3 / 4, !RoadMask.isVehicle(mask.labels[y * n + x]), !RoadMask.isDrivable(mask.labels[y * n + x]) { y -= 1 }
            while y >= 0, RoadMask.isVehicle(mask.labels[y * n + x]) { y -= 1 }
            return y + 1
        })
        if history.count > 240 { history.removeFirst() }
        looks += 1
        // Quick to a first answer, then only now and then: it hardly changes and the sums are long.
        guard history.count >= 5, history.count < 30 || looks % 10 == 0 else { return }
        // Dark road is taken for hood now and then, but the hood itself is always there. So its edge is low among
        // the heights seen, first over time and then smoothed over neighbouring columns.
        let steady = (0..<n).map { x in history.map { $0[x] }.sorted()[history.count * 3 / 4] }
        line = (0..<n).map { x in
            let near = steady[max(0, x - 40)...min(n - 1, x + 40)].sorted()
            return near[near.count / 2]
        }
    }

    /// Row where the hood begins; the bottom of the picture when there is none.
    func top(_ x: Int) -> Int { line.isEmpty ? RoadMask.side : line[x] }
    var isKnown: Bool { !line.isEmpty }
    /// Its highest place around the middle of the picture, as a share of the picture's height.
    var middle: Double? {
        guard isKnown else { return nil }
        let n = RoadMask.side
        return Double(line[(n * 2 / 5)...(n * 3 / 5)].min()!) / Double(n)
    }
}

enum RoadReader {
    /// `pixel` returns (luma, blue-difference) of the camera frame at a point.
    static func read(_ mask: RoadMask, projector base: GroundProjector, straight: Bool,
                     reach: Int = 6, pixel: (CGPoint) -> (Double, Double)?) -> RoadReading {
        var out = RoadReading()
        let size = base.viewSize
        func detect(_ p: GroundProjector) -> (layout: LaneLayout?, score: Double) {
            LaneDetector.detect { right, forward in
                guard let q = p.project(right: right, forward: forward), let c = mask.label(q, in: size), let v = pixel(q) else { return nil }
                return .init(luma: v.0, blue: v.1, road: RoadMask.isDrivable(c))
            }
        }
        var projector = base
        if straight {
            // Lane lines only look parallel from above when the pitch is right, so the sharpest view gives the pitch.
            var trials: [(pitch: Double, layout: LaneLayout?, score: Double)] = []
            for k in -reach...reach {
                var p = base
                p.pose.pitch += Double(k) * 0.3 * .pi / 180
                let r = detect(p)
                trials.append((p.pose.pitch, r.layout, r.score))
            }
            // Smooth over neighbours: a real answer is good on both sides of the peak, a fluke is not.
            func support(_ i: Int) -> Double { trials[i].score + 0.6 * ((i > 0 ? trials[i - 1].score : 0) + (i < trials.count - 1 ? trials[i + 1].score : 0)) }
            let i = trials.indices.max { support($0) < support($1) }!
            let mean = trials.map(\.score).reduce(0, +) / Double(trials.count)
            if trials[i].layout != nil, trials[i].score > mean * 1.12, i > 0, i < trials.count - 1, trials[i - 1].score > 0, trials[i + 1].score > 0 {
                // Parabola through the three best trials for a finer answer.
                let a = trials[i - 1].score, b = trials[i].score, c = trials[i + 1].score, bend = a - 2 * b + c
                out.pitch = trials[i].pitch + (bend < 0 ? max(-0.5, min(0.5, (a - c) / (2 * bend))) : 0) * 0.3 * .pi / 180
                projector.pose.pitch = out.pitch!
                out.lanes = trials[i].layout
            } else {
                out.lanes = trials[trials.count / 2].layout
            }
            out.trust = trials[i].score / max(1, mean)
        }
        let boxes = boxes(mask, size: size)
        let f = base.focal, middle = Double(size.height) / 2, height = base.pose.height
        // A car is about 1.8 m wide, so its width in the picture gives its distance, and where it stands gives
        // the angle down to the road there.
        let cars = boxes.filter { $0.looksLikeCarEnd }.map { (distance: f * 1.8 / $0.width, angle: atan((middle - $0.foot) / f)) }
        let near = cars.filter { $0.distance > 6 && $0.distance < 32 }.map { -$0.angle - atan(height / $0.distance) }.sorted()
        if !near.isEmpty { out.carPitch = near[near.count / 2] }
        let end = roadEnd(mask).map { atan((middle - $0 * Double(size.height)) / f) }
        if let end { out.horizonPitch = -end - height / 120 }

        out.vehicles = boxes.compactMap { b in
            guard let d = projector.groundDistance(x: b.middle, y: b.foot), d < 70 else { return nil }
            // Far away, size is the steadier measure; close up, the point of contact is.
            let sized = b.looksLikeCarEnd ? f * 1.8 / b.width : d
            let distance = d < 15 ? d : (abs(sized - d) < d * 0.5 ? (sized + d) / 2 : sized)
            let metres = distance / f, width = b.width * metres
            guard width > 1.1, width < 3.4 else { return nil }
            return .init(x: (b.middle - Double(size.width) / 2) * metres, distance: distance)
        }

        // Hill: every cue is a road height at some distance, turned into the same "angle at 80 m" number.
        var cues: [(angle: Double, weight: Double)] = []
        let pitch = projector.pose.pitch
        for c in cars where c.distance > 32 && c.distance < 95 {
            let rise = height + c.distance * tan(pitch + c.angle)
            cues.append((rise * 80 / (c.distance * c.distance), min(1, c.distance / 60)))
        }
        if let lanes = out.lanes, let bend = followLines(lanes, projector, mask, pixel) { cues.append((bend, 2.5)) }
        if let end { cues.append(((height + 110 * tan(pitch + end)) * 80 / (110 * 110), 1)) }
        let weight = cues.map(\.weight).reduce(0, +)
        if weight >= 0.7 { out.hill = cues.map { $0.angle * $0.weight }.reduce(0, +) / weight }
        return out
    }

    /// Where the line has to end because a vehicle, or anything else that is no mere pole, stands before the rest of it.
    /// Drawn on behind it, the way would seem to jump over whatever is there.
    static func cut(of path: [LinePoint], _ cover: [UInt8], _ p: GroundProjector, carsOnly: Bool = false) -> Double? {
        let n = RoadMask.side
        var car: LinePoint?, thing: LinePoint?
        for q in path where q.ahead > 3.5 {
            guard let at = p.project(right: q.x, forward: q.y, up: q.z) else { continue }
            let x = Int(at.x / p.viewSize.width * Double(n)), y = Int(at.y / p.viewSize.height * Double(n))
            guard x >= 0, y >= 0, x < n, y < n else { continue }
            let i = (y * n + x) * 4, foot = Double(cover[i + 1]) / 255 * 200
            // Whatever the distances say, the road behind an outline cannot be seen.
            if cover[i] > 0, foot > 4.2, q.y > foot * 0.5 { car = car ?? q } else { car = nil }
            if cover[i + 2] > 0, !carsOnly { thing = thing ?? q } else if car == nil { thing = nil }
            if let c = car, q.s - c.s > 0.9 { return min(c.s, thing?.s ?? c.s) }
            if let t = thing, q.s - t.s > 3.5 { return t.s }
        }
        return nil
    }

    /// Follows the path outward from the car and stops where the camera no longer sees road under it: around a
    /// corner, behind a bank, past a hedge. Vehicles do not count, because the road carries on behind them.
    static func sightEnd(of path: [LinePoint], _ mask: RoadMask, _ p: GroundProjector) -> Double? {
        var lostAt: LinePoint?
        for q in path where q.ahead > 6 {
            var road = false, solid = 0, known = 0
            for side in [-0.6, 0, 0.6] {
                guard let at = p.project(right: q.x + q.nx * side, forward: q.y + q.ny * side, up: q.z),
                      let c = mask.label(at, in: p.viewSize) else { continue }
                known += 1
                if RoadMask.isDrivable(c) { road = true }
                // Sidewalk only ends the road where the line is heading round a corner; straight ahead it is
                // worn road. A car or a person says nothing about what is under it.
                if !RoadMask.isSurface(c), !RoadMask.isVehicle(c), c != 0 { solid += 1 } else if c == 191, abs(q.ny) > 0.55 { solid += 1 }
            }
            guard known > 0 else { continue }
            if road { lostAt = nil; continue }
            // A pole or a small patch is narrower than this.
            if let l = lostAt { if q.s - l.s > 4.5 { return l.s } } else if solid * 2 > known { lostAt = q }
        }
        return nil
    }

    /// Lays each possible turn on the picture and picks the one that stays on the road.
    static func chooseCorner(_ choices: [(shift: Double, line: [LinePoint])], _ mask: RoadMask, _ p: GroundProjector) -> Double? {
        func beside(_ c: UInt8) -> Bool { [184, 185, 191, 192, 193, 194, 197, 198, 199, 171, 175, 176, 177].contains(c) }
        var best: (score: Double, shift: Double)?, worst = Double.infinity
        for choice in choices {
            var good = 0.0, bad = 0.0
            for q in choice.line where q.ahead > 4 {
                // Near road is seen best, so it counts most.
                let weight = 1 / (1 + q.ahead / 25)
                for side in [-1.3, 0, 1.3] {
                    guard let at = p.project(right: q.x + q.nx * side, forward: q.y + q.ny * side, up: q.z), let c = mask.label(at, in: p.viewSize) else { continue }
                    if RoadMask.isDrivable(c) { good += weight } else if beside(c) { bad += weight }
                }
            }
            guard good + bad > 4 else { continue }
            // With nothing to choose between them, stay near the usual place.
            let score = (good - 1.6 * bad) / (good + bad) - pow(choice.shift / 9, 2)
            worst = min(worst, score)
            if best.map({ score > $0.score }) ?? true { best = (score, choice.shift) }
        }
        guard let best, best.score - worst > 0.04 else { return nil }
        return best.shift
    }

    /// Follows the near lane lines out to 75 m, trying hills until the paint is found again.
    private static func followLines(_ lanes: LaneLayout, _ p: GroundProjector, _ mask: RoadMask, _ pixel: (CGPoint) -> (Double, Double)?) -> Double? {
        var scores: [Double] = []
        for k in -11...16 {
            let profile = RoadProfile(angle: Double(k) * 0.004)
            var sum = 0.0
            for line in lanes.lines where line.coverage > 0.25 && abs(line.x) < 6 {
                for d in stride(from: 30.0, through: 75, by: 1) {
                    guard let q = p.project(right: line.x + lanes.slope * d, forward: d, up: profile.height(at: d)),
                          let c = mask.label(q, in: p.viewSize), RoadMask.isDrivable(c), let here = pixel(q) else { continue }
                    let gap = max(2.5, 0.28 * p.focal / d)
                    guard let a = pixel(CGPoint(x: q.x - gap, y: q.y)), let b = pixel(CGPoint(x: q.x + gap, y: q.y)) else { continue }
                    sum += max(0, min(16, min(here.0 - a.0, here.0 - b.0)))
                }
            }
            scores.append(sum)
        }
        let i = scores.indices.max { scores[$0] < scores[$1] }!, typical = scores.sorted()[scores.count / 2]
        guard i > 0, i < scores.count - 1, scores[i] > 60, scores[i] > typical * 1.5 else { return nil }
        return Double(i - 11) * 0.004
    }

    /// Height in the picture (0 top, 1 bottom) where the visible road ends, wherever the camera points.
    private static func roadEnd(_ mask: RoadMask) -> Double? {
        let n = RoadMask.side
        var run = 0
        for y in 0..<(n * 3 / 4) {
            var count = 0
            for x in (n / 5)..<(n * 4 / 5) where RoadMask.isDrivable(mask.labels[y * n + x]) { count += 1 }
            run = count >= 7 ? run + 1 : 0
            if run == 5 { return Double(y - 4) / Double(n) }
        }
        return nil
    }

    private struct Box {
        var middle, foot, width, height: Double
        /// Seen from the front or back rather than the side, and not cut off or merged with another.
        var looksLikeCarEnd: Bool { let r = width / height; return r > 0.85 && r < 1.55 && height > 9 }
    }

    /// Outlines of separate groups of vehicle pixels, in frame pixels.
    private static func boxes(_ mask: RoadMask, size: CGSize) -> [Box] {
        let n = RoadMask.side / 2
        var seen = [Bool](repeating: false, count: n * n), out: [Box] = []
        func isCar(_ i: Int) -> Bool {
            let c = mask.labels[(i / n) * 2 * RoadMask.side + (i % n) * 2]
            return c == 3 || c == 6 || c == 8 || c == 4
        }
        for start in 0..<(n * n) where !seen[start] && isCar(start) {
            var stack = [start], minX = n, maxX = 0, minY = n, maxY = 0, count = 0
            seen[start] = true
            while let i = stack.popLast() {
                let x = i % n, y = i / n
                minX = min(minX, x); maxX = max(maxX, x); minY = min(minY, y); maxY = max(maxY, y); count += 1
                for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let a = x + dx, b = y + dy
                    guard a >= 0, b >= 0, a < n, b < n, !seen[b * n + a], isCar(b * n + a) else { continue }
                    seen[b * n + a] = true
                    stack.append(b * n + a)
                }
            }
            // The car's own hood reaches the bottom of the picture; anything at the side is cut off.
            guard count > 12, maxY < n - 3, minX > 0, maxX < n - 1 else { continue }
            let kx = Double(size.width) / Double(n), ky = Double(size.height) / Double(n)
            out.append(Box(middle: Double(minX + maxX + 1) / 2 * kx, foot: Double(maxY + 1) * ky,
                           width: Double(maxX - minX + 1) * kx, height: Double(maxY - minY + 1) * ky))
        }
        return out
    }

    /// Every vehicle in view with where it stands. Outlines that overlap in the picture run together, but where one
    /// vehicle ends and a further one begins, the line along their feet makes a step.
    static func outlines(_ mask: RoadMask, _ p: GroundProjector, hood: HoodLine) -> [RoadReading.Vehicle] {
        let n = RoadMask.side, w = Double(p.viewSize.width), h = Double(p.viewSize.height)
        let level = p.project(right: 0, forward: 2000).map { Double($0.y) / h * Double(n) } ?? Double(n) * 0.45
        let cars = mask.vehicles(horizon: max(0, min(n - 1, Int(level) + 4)), hood: hood)
        let feet = (0..<n).map { x -> Int in
            var y = min(n, hood.isKnown ? hood.top(x) - 3 : n) - 1
            while y > Int(level), !cars[y * n + x] { y -= 1 }
            return y > Int(level) ? y + 1 : 0
        }
        var out: [RoadReading.Vehicle] = [], x = 0
        while x < n {
            guard feet[x] > 0 else { x += 1; continue }
            var end = x + 1
            while end < n, feet[end] > 0, abs(Double(feet[end] - feet[end - 1])) <= max(2, (Double(feet[end - 1]) - level) * 0.15) { end += 1 }
            defer { x = end }
            // Cut off by the edge of the picture, its middle is not known.
            guard x > 0, end < n, end - x > 3 else { continue }
            let foot = feet[x..<end].sorted()[(end - x) * 4 / 5], middle = Double(x + end) / 2 / Double(n) * w
            guard let d = p.groundDistance(x: middle, y: Double(foot) / Double(n) * h), d > 2, d < 80 else { continue }
            let metres = d / p.focal, wide = Double(end - x) / Double(n) * w * metres
            guard wide > 0.9, wide < 5.5 else { continue }
            out.append(.init(x: (middle - w / 2) * metres, distance: d))
        }
        return out
    }

    /// Four bytes per pixel for the renderer: vehicle here, its distance in steps of 200/255 m, anything else hiding
    /// the ground here, the car's own hood.
    static func cover(_ mask: RoadMask, _ p: GroundProjector, hood: HoodLine = HoodLine()) -> [UInt8] {
        let n = RoadMask.side
        var out = [UInt8](repeating: 0, count: n * n * 4)
        let level = p.project(right: 0, forward: 2000).map { Double($0.y / p.viewSize.height) } ?? 0.45
        let horizon = max(0, min(n - 1, Int(level * Double(n)) + 4))
        let cars = mask.vehicles(horizon: horizon, hood: hood)
        // Nothing can stand on the few metres the car is about to drive over. Whatever claims to is glare or dark road.
        var free = Set<Int>()
        for d in stride(from: 5.5, through: 10, by: 0.5) {
            for x in stride(from: -1.2, through: 1.2, by: 0.3) {
                guard let q = p.project(right: x, forward: d) else { continue }
                let a = Int(q.x / p.viewSize.width * Double(n)), b = Int(q.y / p.viewSize.height * Double(n))
                if a >= 0, b >= 0, a < n, b < n { free.insert(b * n + a) }
            }
        }
        for (i, b) in without(mask.blocked(horizon: horizon), touching: free).enumerated() where b { out[i * 4 + 2] = 255 }
        for x in 0..<n { for y in min(n, hood.top(x))..<n { out[(y * n + x) * 4 + 3] = 255 } }
        for x in 0..<n {
            var y = n - 1
            while y >= 0 {
                guard cars[y * n + x] else { y -= 1; continue }
                let foot = p.groundDistance(x: (Double(x) + 0.5) / Double(n) * p.viewSize.width,
                                            y: Double(y + 1) / Double(n) * p.viewSize.height) ?? 200
                let code = UInt8(max(0, min(255, foot / 200 * 255)))
                // Dark road just past the hood can be taken for hood, but the hood never moves.
                let limit = y > n - 4 && hood.isKnown ? hood.top(x) - 3 : 0
                while y >= 0, cars[y * n + x] {
                    if y < limit { y -= 1; continue }
                    out[(y * n + x) * 4] = 255
                    out[(y * n + x) * 4 + 1] = code
                    y -= 1
                }
            }
        }
        return out
    }

    /// Drops every connected patch that covers a good part of `spots`.
    private static func without(_ pixels: [Bool], touching spots: Set<Int>) -> [Bool] {
        let n = RoadMask.side
        var out = pixels, seen = Set<Int>()
        for start in spots where pixels[start] && !seen.contains(start) {
            var stack = [start], group = [start], hits = 0
            seen.insert(start)
            while let i = stack.popLast() {
                if spots.contains(i) { hits += 1 }
                let x = i % n, y = i / n
                for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let a = x + dx, b = y + dy, j = b * n + a
                    guard a >= 0, b >= 0, a < n, b < n, pixels[j], !seen.contains(j) else { continue }
                    seen.insert(j)
                    stack.append(j)
                    group.append(j)
                }
            }
            if hits * 5 > spots.count { for i in group { out[i] = false } }
        }
        return out
    }
}
