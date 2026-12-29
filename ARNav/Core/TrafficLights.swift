import CoreGraphics
import Foundation

enum Light: Int { case none, red, yellow, green }

/// One lit traffic lamp in one frame, in frame pixels.
struct Lamp: Equatable {
    var x, y, size: Double
    var light: Light
    /// Share of its box that is lit: a round lamp fills most of it, an arrow does not.
    var fill: Double
    /// Where it sits in its housing: 0 at the top, 1 at the bottom, nil when that cannot be told.
    var place: Double?
    /// -1 for an arrow pointing left, 1 for right, 0 when round or too small to tell.
    var arrow = 0
    /// Found by its looks alone, where the vision model saw no traffic light.
    var loose = false
}

enum LampReader {
    /// Looks for lit lamps inside everything the vision model calls a traffic light. `horizon` is a frame row:
    /// lamps hang above it, tail lights lie below. `rgb` gives a pixel's colour, 0 to 255.
    static func read(_ mask: RoadMask, size: CGSize, horizon: Double, rgb: (Int, Int) -> (Double, Double, Double)?) -> [Lamp] {
        let n = RoadMask.side, w = Double(size.width), h = Double(size.height)
        var seen = [Bool](repeating: false, count: n * n), out: [Lamp] = []
        for start in 0..<(n * n) where mask.labels[start] == 10 && !seen[start] {
            var stack = [start], x0 = n, x1 = 0, y0 = n, y1 = 0, count = 0
            seen[start] = true
            while let i = stack.popLast() {
                let x = i % n, y = i / n
                x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y); count += 1
                for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let a = x + dx, b = y + dy
                    guard a >= 0, b >= 0, a < n, b < n, mask.labels[b * n + a] == 10, !seen[b * n + a] else { continue }
                    seen[b * n + a] = true
                    stack.append(b * n + a)
                }
            }
            guard count >= 5 else { continue }
            let k = w / Double(n), v = h / Double(n)
            let box = (max(0, Int(Double(x0) * k) - 5), max(0, Int(Double(y0) * v) - 5), min(Int(w) - 1, Int(Double(x1 + 1) * k) + 5), min(Int(h) - 1, Int(Double(y1 + 1) * v) + 5))
            for lamp in lit(box, rgb) where lamp.y < horizon - 6 && !out.contains(where: { hypot($0.x - lamp.x, $0.y - lamp.y) < max($0.size, lamp.size) }) { out.append(lamp) }
        }
        out += loose(out, mask, size: size, horizon: horizon, rgb)
        return out
    }

    /// The model misses small lamps far away. A lit one still shows as a small spot of clean colour with its dark
    /// housing round it. Nothing on a car, a sign or a person counts.
    private static func loose(_ known: [Lamp], _ mask: RoadMask, size: CGSize, horizon: Double, _ rgb: (Int, Int) -> (Double, Double, Double)?) -> [Lamp] {
        let w = Int(size.width), bottom = min(Int(size.height), Int(horizon) - 6), n = RoadMask.side
        var out: [Lamp] = [], boxes: [(Int, Int)] = []
        for y in stride(from: 1, to: bottom, by: 2) { for x in stride(from: 1, to: w, by: 2) {
            guard let c = rgb(x, y), case let k = colour(c.0, c.1, c.2), k == .green || k == .red, boxes.count < 60,
                  !boxes.contains(where: { abs($0.0 - x) < 14 && y - $0.1 < 14 }) else { continue }
            boxes.append((x, y))
            let label = mask.labels[min(n - 1, y * n / Int(size.height)) * n + min(n - 1, x * n / w)]
            guard label != 10, !RoadMask.isVehicle(label), label > 10 else { continue }
            let box = (max(0, x - 26), max(0, y - 26), min(w - 1, x + 26), min(Int(size.height) - 1, y + 34))
            for var lamp in lit(box, rgb) where lamp.size >= 4 && lamp.size < 16 && lamp.light != .yellow && lamp.fill > 0.55 {
                // Lamps hang 3 to 6 metres up: lower are brake lights and cones, higher is sky between leaves.
                let up = (horizon - lamp.y) / lamp.size
                guard up > (lamp.light == .red ? 2 : 0.5), up < 22, !nearCar(lamp, mask, size), lamp.light == .green || clean(lamp, rgb) else { continue }
                guard !(known + out).contains(where: { hypot($0.x - lamp.x, $0.y - lamp.y) < max(8, max($0.size, lamp.size)) }) else { continue }
                lamp.loose = true
                out.append(lamp)
            }
        } }
        // Many at once are bits of sky between leaves, not lamps.
        return out.filter { $0.light == .green }.count > 5 ? out.filter { $0.light != .green } : out
    }

    private static func nearCar(_ lamp: Lamp, _ mask: RoadMask, _ size: CGSize) -> Bool {
        let n = RoadMask.side, x = Int(lamp.x * Double(n) / size.width), y = Int(lamp.y * Double(n) / size.height)
        for b in (y - 2)...(y + 4) { for a in (x - 3)...(x + 3) where a >= 0 && b >= 0 && a < n && b < n && RoadMask.isVehicle(mask.labels[b * n + a]) { return true } }
        return false
    }

    /// Cones, fences and faded signs are red too, but a lamp has hardly any other colour in it.
    private static func clean(_ lamp: Lamp, _ rgb: (Int, Int) -> (Double, Double, Double)?) -> Bool {
        var r = 0.0, rest = 0.0
        for y in -1...1 { for x in -1...1 { if let c = rgb(Int(lamp.x) + x, Int(lamp.y) + y) { r += c.0; rest += max(c.1, c.2) } } }
        return rest < 0.52 * r
    }

    /// The colour of a lit lamp, or none for anything duller.
    static func colour(_ r: Double, _ g: Double, _ b: Double) -> Light {
        // Shares of the brightest part, not fixed amounts: cameras differ, and so does the exposure.
        if r > 110, max(g, b) < 0.62 * r { return .red }
        // Pale blue-green is sky showing between the housings.
        if g > 78, r < 0.6 * g, b > g * 0.5, b < g * (r < 0.42 * g ? 1.12 : 1.03) { return .green }
        if r > 170, g > 0.5 * r, g < 1.03 * r, r - b > 85 { return .yellow }
        return .none
    }

    private static func lit(_ box: (Int, Int, Int, Int), _ rgb: (Int, Int) -> (Double, Double, Double)?) -> [Lamp] {
        let w = box.2 - box.0 + 1, h = box.3 - box.1 + 1
        guard w > 3, h > 3, w * h < 90_000 else { return [] }
        var kind = [Light](repeating: .none, count: w * h), bright = [Double](repeating: 0, count: w * h), orange = bright, white = [Bool](repeating: false, count: w * h)
        for y in 0..<h { for x in 0..<w {
            guard let c = rgb(box.0 + x, box.1 + y) else { continue }
            kind[y * w + x] = colour(c.0, c.1, c.2)
            // A bright lamp burns out to plain white; which one it is shows only from its place in the housing.
            if kind[y * w + x] == .none, min(c.0, c.1, c.2) > 165, max(c.0, c.1, c.2) > 235 { white[y * w + x] = true }
            bright[y * w + x] = max(c.0, c.1, c.2)
            orange[y * w + x] = c.1 - c.2
        } }
        // White belongs to the colour glowing round it, if there is one.
        for _ in 0..<6 {
            var grown: [(Int, Light)] = []
            for y in 1..<(h - 1) { for x in 1..<(w - 1) where white[y * w + x] && kind[y * w + x] == .none {
                let i = y * w + x
                if let k = [i - 1, i + 1, i - w, i + w].map({ kind[$0] }).first(where: { $0 != .none }) { grown.append((i, k)) }
            } }
            if grown.isEmpty { break }
            for (i, k) in grown { kind[i] = k }
        }
        var seen = [Bool](repeating: false, count: w * h), out: [Lamp] = []
        for start in 0..<(w * h) where (kind[start] != .none || white[start]) && !seen[start] {
            var light = kind[start]
            let plain = light == .none
            var stack = [start], x0 = w, x1 = 0, y0 = h, y1 = 0, cells: [Int] = [], sum = 0.0
            seen[start] = true
            while let i = stack.popLast() {
                let x = i % w, y = i / w
                x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y)
                cells.append(i); sum += bright[i]
                for dy in -1...1 { for dx in -1...1 {
                    let a = x + dx, b = y + dy
                    guard a >= 0, b >= 0, a < w, b < h, !seen[b * w + a], kind[b * w + a] == light, !plain || white[b * w + a] else { continue }
                    seen[b * w + a] = true
                    stack.append(b * w + a)
                } }
            }
            let bw = Double(x1 - x0 + 1), bh = Double(y1 - y0 + 1), size = max(bw, bh)
            guard cells.count >= 6, cells.count < 3000, size >= 3, size <= 64, bw / bh > 0.45, bw / bh < 2.1 else { continue }
            // A lamp sits in a dark housing. A sign, a flag or a shop front carries on beyond the coloured patch.
            var ring = 0.0, dark = 0, around = 0
            let gap = max(2, Int(size * 0.35))
            for y in (y0 - gap)...(y1 + gap) { for x in (x0 - gap)...(x1 + gap) where x < x0 - 1 || x > x1 + 1 || y < y0 - 1 || y > y1 + 1 {
                guard x >= 0, y >= 0, x < w, y < h else { continue }
                around += 1
                ring += bright[y * w + x]
                if bright[y * w + x] < sum / Double(cells.count) * 0.72 { dark += 1 }
            } }
            guard around > 8, Double(dark) > 0.6 * Double(around) else { continue }
            // Yellow paint, walls and lit windows are everywhere, so a yellow lamp must stand out much more.
            // Road work signs are orange; a red lamp has as much blue in it as green. Told by the share, any camera will do.
            if light == .red, cells.map({ orange[$0] }).reduce(0, +) > 0.12 * sum { continue }
            let contrast = ring / Double(around) / (sum / Double(cells.count))
            if light == .yellow || plain, contrast > 0.6 || bw / bh > 1.5 || size < 7 { continue }
            // How far the dark housing runs above and below.
            func run(_ from: Int, _ way: Int) -> Int {
                var y = from, n = 0
                while y >= 0, y < h, n < Int(size * 6) {
                    let mid = (x0 + x1) / 2, row = [mid - 1, mid, mid + 1].filter { $0 >= 0 && $0 < w }.map { bright[y * w + $0] }
                    if row.reduce(0, +) / Double(row.count) > sum / Double(cells.count) * 0.55 { break }
                    n += 1; y += way
                }
                return n
            }
            // The glow round a bright lamp is not housing, so start a little way off.
            let glow = max(2, Int(size * 0.3))
            let above = Double(run(y0 - glow, -1)), below = Double(run(y1 + glow, 1)), room = above + below
            // Big enough to judge, a red lamp has two dark ones under it and a green one has two above.
            if size >= 8, light == .red, y1 < h - Int(size), below < size * 0.7 { continue }
            if size >= 8, light == .green, y0 > Int(size), above < size * 0.7 { continue }
            let cut = y0 <= 2 || y1 >= h - 3
            let place: Double? = room > size * 0.9 && room < size * 5.5 && !cut ? above / room : nil
            if plain {
                guard size >= 5, bw / bh < 1.7, contrast < 0.6, let place else { continue }
                light = place > 0.68 ? .green : place < 0.32 ? .red : .yellow
            } else if light == .yellow { guard let place else { continue }; if place < 0.28 { light = .red } else if place > 0.8 { continue } }
            // The core of a bright lamp burns out to white, so count the hole as lit.
            var lit = 0
            for y in y0...y1 { for x in x0...x1 where cells.contains(y * w + x) || bright[y * w + x] > 235 { lit += 1 } }
            let fill = Double(lit) / (bw * bh)
            var lamp = Lamp(x: Double(box.0 + x0) + bw / 2, y: Double(box.1 + y0) + bh / 2, size: size, light: light, fill: fill, place: place)
            if size >= 9, fill < 0.6 {
                // An arrow is tallest at its head.
                var left = 0, right = 0
                for i in cells { if Double(i % w - x0) < bw / 2 { left += 1 } else { right += 1 } }
                if Double(left) > 1.2 * Double(right) { lamp.arrow = -1 } else if Double(right) > 1.2 * Double(left) { lamp.arrow = 1 }
            }
            out.append(lamp)
        }
        return out
    }
}

/// Follows the light that counts for this car. Every lamp is followed on its own, so one that flickers or is missed
/// for a moment keeps its colour, and it is kept for a while when the lamps leave the picture, as they do for the
/// first car in a queue.
struct SignalTracker {
    /// One lamp, or rather its housing: a change of colour moves the lit spot up or down a little.
    private struct Post {
        var id: Int, bearing, height, size: Double
        var light: Light, next: Light, nextSince: Double
        var born, seen: Double, count = 1.0, firm = 0.0, turns = 0.0
        var isLoose: Bool { firm < 2 }
        /// What the model itself calls a traffic light is believed sooner than a coloured spot somewhere.
        func isSure(at time: Double) -> Bool {
            isLoose ? count >= 4 && seen - born > 0.4 && count > (time - born) * 3 : count >= 2
        }
    }
    private(set) var light = Light.none
    private(set) var distance: Double?
    private var posts: [Post] = [], ids = 0, watched = -1
    private var candidate = Light.none, since = 0.0, seenAt = -Double.infinity, lastBearing = 0.0
    private var deafUntil = -Double.infinity

    mutating func reset() { self = SignalTracker() }

    /// The junction is behind the car. Lamps still in view for a moment belong to it, not to the new road.
    mutating func leave(at time: Double) { reset(); deafUntil = time + 2.5 }

    /// `side` is the turn that is coming: -1 left, 1 right, 0 straight on. A lens is 0.3 m across. `facing` is how far
    /// the car has turned, so that a lamp keeps its bearing while the picture swings, and `centre` the direction of the middle of the picture.
    mutating func add(_ lamps: [Lamp], side: Int, focal: Double, speed: Double, centre: Double = 0, facing: Double = 0, at time: Double) {
        guard time > deafUntil else { return }
        follow(lamps, focal: focal, facing: facing, at: time)
        var here = posts.filter { $0.isSure(at: time) && time - $0.seen < 0.5 }
        here.removeAll { p in p.light == .red && posts.contains { $0.light == .green && $0.count > 2 && time - $0.seen < 1.2 && abs($0.bearing - p.bearing) * focal < 2 * p.size && (0.5...6).contains((p.height - $0.height) * focal / p.size) } }
        // A green one lit under a lit red one is an arrow to the right.
        let stops = here.filter { $0.light == .red }
        if side < 1 { here.removeAll { p in p.light == .green && stops.contains { abs($0.bearing - p.bearing) * focal < 1.5 * p.size && (1...7).contains((p.height - $0.height) * focal / p.size) } } }
        // Signals for the cars never stand on the left alone: those are for trams, or for another road.
        if side == 0, here.allSatisfy({ sin($0.bearing - facing - centre) * 0.3 / $0.size * focal < -5 }) { here = [] }
        let shown = here.map { p in Lamp(x: p.bearing, y: p.height, size: p.size, light: p.light, fill: 1, place: nil, arrow: p.turns < -1.5 ? -1 : p.turns > 1.5 ? 1 : 0) }
        guard let pick = Self.choose(shown, side: side), let post = here.first(where: { $0.bearing == pick.x && $0.height == pick.y }) else {
            if time - seenAt > (speed < 0.8 ? 15 : speed < 2 ? 6 : 2.5) { light = .none; candidate = .none; distance = nil }
            return
        }
        let far = focal * 0.3 / max(3, here.map(\.size).max()!)
        distance = distance.map { $0 + (far - $0) * 0.3 } ?? far
        // A lamp lost from view for a while and back in the very same direction is still the same lamp.
        let new = pick.light, off = pick.x - lastBearing, same = post.id == watched || abs(off) * focal < post.size * 0.7
        // Turning on a green arrow, the red beside it is for the cars going straight.
        if side != 0, light == .green, new == .red, !same, off * Double(side) < 0, time - seenAt < 4 { return }
        if new != candidate { candidate = new; since = time }
        // The same lamp changing colour is news. A different lamp somewhere else has to insist, and yellow lamps
        // have many lookalikes, so without a green just before they need longer.
        // Green never turns red without some seconds of yellow, so a jump to red is nearly always another lamp.
        let wait = light == .green && new == .red ? (same ? 0.3 : 1.2) : light == .none ? (new == .yellow ? 0.7 : 0) : new == .yellow && light != .green ? 0.7 : same ? 0 : 0.5
        if new == light || time - since >= wait { light = new; seenAt = time; lastBearing = pick.x; watched = post.id }
    }

    /// Matches the lamps of one frame to the ones known already.
    private mutating func follow(_ lamps: [Lamp], focal: Double, facing: Double, at time: Double) {
        var taken = Set<Int>()
        for lamp in lamps.sorted(by: { $0.size > $1.size }) {
            let bearing = lamp.x / focal + facing, height = lamp.y / focal, lens = lamp.size / focal
            func gap(_ p: Post) -> Double {
                // One or two lenses further down is another lamp of the same housing: red is on top, green at the
                // bottom. The red hand for walkers hangs under the green lamp and must not pass for it.
                let down = Double(lamp.light.rawValue - p.light.rawValue), room = 1.3 * max(lens, p.size / focal), off = height - p.height
                return hypot(p.bearing - bearing, down == 0 ? off : off * down < 0 ? off * 2 : max(0, abs(off) - abs(down) * room))
            }
            let reach = { (p: Post) in 0.012 + 0.7 * lens + min(p.isLoose ? 0.02 : 0.05, (time - p.seen) * 0.09) }
            if let i = posts.indices.filter({ !taken.contains(posts[$0].id) && gap(posts[$0]) < reach(posts[$0]) }).min(by: { gap(posts[$0]) < gap(posts[$1]) }) {
                var p = posts[i]
                p.bearing = bearing; p.height = height; p.size += (lamp.size - p.size) * 0.4
                p.count = min(30, p.count + 1); p.seen = time
                if !lamp.loose { p.firm += 1 }
                p.turns = max(-4, min(4, p.turns * 0.9 + Double(lamp.arrow)))
                if lamp.light == p.light { p.next = .none }
                else if lamp.light != p.next { p.next = lamp.light; p.nextSince = time }
                else { p.light = lamp.light; p.next = .none; p.turns = 0 }
                posts[i] = p
                taken.insert(p.id)
            } else {
                ids += 1
                posts.append(Post(id: ids, bearing: bearing, height: height, size: lamp.size, light: lamp.light, next: .none, nextSince: time,
                                  born: time, seen: time, firm: lamp.loose ? 0 : 1, turns: Double(lamp.arrow)))
                taken.insert(ids)
            }
        }
        posts.removeAll { time - $0.seen > ($0.count > 4 ? 1.2 : 0.5) }
    }

    /// Of the lamps in view, the one for this car's movement.
    static func choose(_ lamps: [Lamp], side: Int) -> Lamp? {
        guard let near = lamps.map(\.size).max() else { return nil }
        // Smaller lamps belong to the next junction along.
        var here = lamps.filter { $0.size > near * 0.42 }.sorted { $0.x < $1.x }
        // Arrows are drawn finer than round lamps, so they may be smaller and still belong here.
        if side != 0 { here += lamps.filter { $0.arrow == side && $0.size > near * 0.3 && !here.contains($0) }; here.sort { $0.x < $1.x } }
        // Even while all agree, watch the lamp on the turn's own side: it is the one that will change first.
        guard Set(here.map(\.light)).count > 1 else { return side < 0 ? here.first : side > 0 ? here.last : here.max { $0.size < $1.size } }
        // A lit arrow settles it for the turn it points to.
        let own = here.filter { side != 0 && $0.arrow == side }
        if let arrow = own.first, own.allSatisfy({ $0.light == .green }) { return arrow }
        if side < 0 { return here.first }
        if side > 0 { return here.last }
        // Straight on has the most lamps; a turning lane has one or two of its own. When it is a draw, the ones on the
        // right count, because the turning lane with its own light is nearly always the left one.
        let round = here.filter { $0.arrow == 0 }
        func votes(_ l: Light) -> Int { round.filter { $0.light == l }.count }
        let most = round.map { votes($0.light) }.max() ?? 0
        return round.last { votes($0.light) == most } ?? here.last
    }
}
