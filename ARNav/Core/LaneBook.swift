import CoreGraphics
import CoreLocation
import simd

/// Aerial photos of the ground along a route, side by side. Each is a square with north up.
struct AerialPhotos {
    struct Tile {
        let middle: CLLocationCoordinate2D
        /// Metres from the middle to each side, and pixels along a side.
        let half: Double, count: Int
        /// Red, green, blue, one after the other, the northern row first.
        let pixels: [UInt8]
    }
    var tiles: [Tile] = []

    /// Whether a place lies well inside one of the photos.
    func shows(_ c: CLLocationCoordinate2D) -> Bool { tiles.contains { let o = Geo.offset(from: $0.middle, to: c); return max(abs(o.east), abs(o.north)) < $0.half - 20 } }
}

extension AerialPhotos.Tile {
    init?(_ image: CGImage, middle: CLLocationCoordinate2D, half: Double) {
        let n = image.width
        var px = [UInt8](repeating: 0, count: n * n * 4)
        guard n == image.height, let space = CGColorSpace(name: CGColorSpace.sRGB),
              let context = CGContext(data: &px, width: n, height: n, bitsPerComponent: 8, bytesPerRow: n * 4, space: space, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue) else { return nil }
        context.draw(image, in: CGRect(x: 0, y: 0, width: n, height: n))
        var rgb = [UInt8](repeating: 0, count: n * n * 3)
        for i in 0..<(n * n) { rgb[i * 3] = px[i * 4]; rgb[i * 3 + 1] = px[i * 4 + 1]; rgb[i * 3 + 2] = px[i * 4 + 2] }
        self.init(middle: middle, half: half, count: n, pixels: rgb)
    }
}

/// The lanes of the road along the route, read from aerial photos and the map before the car gets there: for every metre where
/// the lanes going our way begin on the left, how many there are and how wide. Painted lines are thinner than a pixel of
/// these photos, but the same line shows metre after metre, so what a single look cannot tell adds up along the road.
struct LaneBook {
    struct Spot: Equatable {
        /// Metres right of the route's line to the left edge of the leftmost lane going our way; lanes; metres a lane is wide.
        var left: Double, count: Int, width: Double
        /// How well the photo bears it out. Under `LaneBook.plain` it is little more than a guess.
        var sure: Double
        /// Lanes going our way by the map, 0 where it does not say, and whether they are a carriageway of their own.
        var told = 0, apart = false
        /// How far right of the route's line the middle of a lane lies, counted from 0 on the left.
        func middle(_ lane: Int) -> Double { left + (Double(lane) + 0.5) * width }
    }
    /// The first metre along the route, and one spot for every metre from there.
    let from: Int, spots: [Spot]

    subscript(s: Double) -> Spot? { let i = Int(s) - from; return spots.indices.contains(i) ? spots[i] : nil }

    /// Only the metres from `a` up to `b`. Read a little further on both sides, the ends are as good as the middle.
    func only(_ a: Int, _ b: Int) -> LaneBook? {
        let first = max(from, a + (Self.every - (a - from) % Self.every) % Self.every), last = min(from + spots.count, b)
        guard last > first else { return nil }
        let t = (first - from) / Self.every, n = (last - first + Self.every - 1) / Self.every
        return LaneBook(from: first, spots: Array(spots[(first - from)..<(last - from)]), open: Array(open[(t * Self.places)..<min(open.count, (t + n) * Self.places)]))
    }
    private init(from: Int, spots: [Spot], open: [UInt8]) { self.from = from; self.spots = spots; self.open = open }

    /// How far the lanes shift sideways against the route's line between two places, metres to the right. The map's line may run
    /// at a slant to the road, and the car keeps to the road. Where lanes come or go, the nearest line carries on.
    func shift(from a: Double, to b: Double) -> Double {
        var sum = 0.0, last: Spot?
        for i in stride(from: max(from, Int(a)), through: min(from + spots.count - 1, Int(b)), by: 2) {
            let s = spots[i - from]
            if let l = last {
                let moves = l.count == s.count ? [s.left - l.left] : [s.left - l.left, s.left + Double(s.count) * s.width - l.left - Double(l.count) * l.width]
                if let m = moves.min(by: { abs($0) < abs($1) }), abs(m) < 0.6 { sum += m }
            }
            last = s
        }
        return sum
    }

    /// What each sign is worth. Found on 13 recorded drives against the lane lines their camera saw, tried on 7 others.
    struct Worth {
        var yellowInside = 2.5, medianInside = 3.0, stripInside = 3.0, stripDepth = 0.18, yellowLeft = 1.2, edge = 2.2, whiteRight = 0.6, line = 0.9, lane = 0.32, lineInLane = 0.7, yellowInLane = 0.9
        var road = 0.55, roadNeeded = 0.45, yellowRight = 1.5, mapCount = 0.5, mapPlace = 0.15, away = 2.0, far = 0.02, jump = 5.0, add = 2.2, slide = 0.10
    }
    static let worth = Worth()

    static let wide = 16.0, step = 0.2, columns = 161, every = 4
    private static let slants = [-0.06, -0.045, -0.03, -0.015, 0, 0.015, 0.03, 0.045, 0.06]
    private static let lefts = (0..<76).map { -11 + Double($0) * 0.2 }, counts = [1, 2, 3, 4, 5], widths = [3.0, 3.25, 3.5, 3.75]

    /// Takes about a second for a kilometre. Nil when the photos do not show that stretch.
    init?(_ path: RoutePath, from first: Int, to last: Int, photos: AerialPhotos, map: LaneMap?, worth q: Worth = LaneBook.worth) {
        let rows = min(last, Int(path.length)) - first, nx = Self.columns
        guard rows > 40 else { return nil }
        let origin = path.coordinate(at: Double(first))
        func place(_ c: CLLocationCoordinate2D) -> SIMD2<Double> { let o = Geo.offset(from: origin, to: c); return [o.east, o.north] }
        let at = (0..<rows).map { place(path.coordinate(at: Double(first + $0))) }
        // The way of the road, evened out over 15 metres.
        let steps = at.indices.map { i in at[min(rows - 1, i + 1)] - at[max(0, i - 1)] }
        let way = at.indices.map { i -> SIMD2<Double> in
            let s = (i - 7...i + 7).reduce(SIMD2<Double>.zero) { $0 + steps[max(0, min(rows - 1, $1))] }, n = simd_length(s)
            return n > 1e-6 ? s / n : [0, 1]
        }
        let right = way.map { SIMD2($0.y, -$0.x) }

        // The photo straightened: how yellow and how bright each spot is.
        var tint = [Float](repeating: 0, count: rows * nx), bright = tint, seen = 0
        let tiles = photos.tiles.map { ($0, place($0.middle)) }
        for i in 0..<rows {
            var tile: (AerialPhotos.Tile, SIMD2<Double>)?, least = Double.infinity
            for t in tiles { let d = at[i] - t.1, r = max(abs(d.x), abs(d.y)); if r < t.0.half - Self.wide * 1.45, r < least { least = r; tile = t } }
            guard let (t, middle) = tile else { continue }
            seen += 1
            let scale = Double(t.count) / (2 * t.half), top = Double(t.count) - 1.01
            t.pixels.withUnsafeBufferPointer { px in
                for c in 0..<nx {
                    let p = at[i] + right[i] * (Double(c) * Self.step - Self.wide) - middle
                    let x = max(0, min(top, (p.x + t.half) * scale - 0.5)), y = max(0, min(top, (t.half - p.y) * scale - 0.5)), a = Int(x), b = Int(y), u = Float(x - Double(a)), v = Float(y - Double(b))
                    func mix(_ k: Int) -> Float {
                        let o = (b * t.count + a) * 3 + k, r = t.count * 3
                        return (Float(px[o]) * (1 - u) + Float(px[o + 3]) * u) * (1 - v) + (Float(px[o + r]) * (1 - u) + Float(px[o + r + 3]) * u) * v
                    }
                    let red = mix(0), green = mix(1), blue = mix(2)
                    tint[i * nx + c] = (red + green) / 2 - blue
                    bright[i * nx + c] = min(red, green)
                }
            }
        }
        guard seen * 10 > rows * 9 else { return nil }

        let white = Self.background(Self.along(Self.ridge(bright, rows), rows), rows, most: 2), yellow = Self.background(Self.along(Self.ridge(tint, rows), rows), rows, most: 2.5)
        // The road's own colour: what is most common near the middle of the way over sixty metres.
        func common(_ a: [Float]) -> [Float] {
            func median(_ v: [Float]) -> Float { let s = v.sorted(); return s.count % 2 == 1 ? s[s.count / 2] : (s[s.count / 2 - 1] + s[s.count / 2]) / 2 }
            let row = (0..<rows).map { i in median(Array(a[(i * nx + 56)...(i * nx + 104)])) }
            return (0..<rows).map { i in median((i - 30...i + 30).map { row[max(0, min(rows - 1, $0))] }) }
        }
        let usualTint = common(tint), usualBright = common(bright)
        var road = tint
        for i in 0..<rows { for c in 0..<nx {
            let a = (tint[i * nx + c] - usualTint[i]) / 9, b = (bright[i * nx + c] - usualBright[i]) / 38
            road[i * nx + c] = exp(-a * a - b * b)
        } }
        let near = Self.down(road, rows, 9), long = Self.sideways(Self.down(road, rows, 41), rows, 7)
        let strip = Self.strips(road, rows, depth: Float(q.stripDepth))
        let (mapCount, mapLeft, apart) = map?.lanes(at: at, way: way, from: origin) ?? ([Double](repeating: .nan, count: rows), [Double](repeating: .nan, count: rows), [Bool](repeating: false, count: rows))

        // How good every way of dividing the road is, every few metres.
        let looks = Array(stride(from: 0, to: rows, by: Self.every)), nl = Self.lefts.count, nc = Self.counts.count, nw = Self.widths.count, states = nl * nc * nw
        func column(_ v: Double) -> Int { max(0, min(nx - 1, Int(((v + Self.wide) / Self.step).rounded(.toNearestOrEven)))) }
        var good = [Float](repeating: 0, count: looks.count * states)
        var bar = [Float](repeating: 0, count: nx), most = bar, sum = [Float](repeating: 0, count: nx + 1), w3 = bar, y3 = bar, left3 = bar, right3 = bar
        for (t, i) in looks.enumerated() {
            let o = i * nx
            func wrapped(_ c: Int) -> Int { o + (c + nx) % nx }
            for c in 0..<nx {
                sum[c + 1] = sum[c] + near[o + c]
                // A yellow line, a median or a hedge never lies between two lanes going the same way.
                bar[c] = max(Float(q.yellowInside) * max(0, min(2, yellow[o + c] - 0.35)), Float(q.medianInside) * max(0, min(0.42, 0.42 - long[o + c])) / 0.42, Float(q.stripInside) * strip[o + c])
                w3[c] = max(white[o + max(0, c - 1)], white[o + c], white[o + min(nx - 1, c + 1)])
                y3[c] = max(yellow[o + max(0, c - 1)], yellow[o + c], yellow[o + min(nx - 1, c + 1)])
                // Another colour just outside than just inside: there the road ends.
                func end(_ s: Int) -> Float {
                    var out: Float = 0, inside: Float = 0
                    for k in 3...7 { out += near[wrapped(c + s * k)] / 5 }
                    for k in 3...8 { inside += near[wrapped(c - s * k)] / 6 }
                    return max(0, min(1, inside - out)) * Float(q.edge)
                }
                left3[c] = end(-1)
                right3[c] = end(1)
            }
            func widen(_ a: [Float]) -> [Float] { a.indices.map { max(a[max(0, $0 - 1)], a[$0], a[min(nx - 1, $0 + 1)]) } }
            let leftEnd = widen(left3), rightEnd = widen(right3)
            for (ni, n) in Self.counts.enumerated() { for (wi, wd) in Self.widths.enumerated() {
                let all = Double(n) * wd, window = Int(((all - 2.0) / Self.step).rounded(.toNearestOrEven))
                for c in 0..<nx { var m: Float = 0; for k in max(0, c - window / 2)..<min(nx, c - window / 2 + window) { m = max(m, bar[k]) }; most[c] = m }
                for (li, l) in Self.lefts.enumerated() {
                    let a = column(l), b = column(l + all)
                    var v = max(y3[a] * Float(q.yellowLeft), leftEnd[a]) + max(rightEnd[b], w3[b] * Float(q.whiteRight)) - Float(q.yellowRight) * max(0, min(1, y3[b] - 0.3))
                    for k in 1..<max(1, n) { v += w3[column(l + Double(k) * wd)] * Float(q.line) - Float(q.lane) }
                    for k in 0..<n {
                        let m = column(l + (Double(k) + 0.5) * wd), x = column(l + Double(k) * wd + 0.5), y = column(l + Double(k + 1) * wd - 0.5)
                        v -= Float(q.lineInLane) * w3[m] + Float(q.yellowInLane) * y3[m]
                        v += Float(q.road) * ((sum[y] - sum[x]) / Float(max(1, y - x)) - Float(q.roadNeeded))
                    }
                    v -= most[column(l + all / 2)]
                    if mapCount[i].isFinite { v -= Float(q.mapCount * min(2.5, abs(Double(n) - mapCount[i]))) }
                    if mapLeft[i].isFinite { v -= Float(q.mapPlace * min(5, abs(l - mapLeft[i]))) }
                    if l >= 1.5 || l + all <= -1.5 { v -= Float(q.away) }
                    good[t * states + (li * nc + ni) * nw + wi] = v - Float(q.far * abs(l + all / 2)) - (wd < 3.1 ? 0.12 : 0)
                }
            } }
        }
        let found = Self.best(good, looks: looks, rows: rows, states: states, worth: q)
        open = found.open
        spots = found.spots.enumerated().map { i, s in
            var s = s
            s.told = mapCount[i].isFinite ? Int(mapCount[i]) : 0
            s.apart = apart[i]
            return s
        }
        from = first
    }

    // MARK: Steps

    /// What is brighter than both sides and narrower than two metres.
    private static func ridge(_ a: [Float], _ rows: Int) -> [Float] {
        var out = [Float](repeating: 0, count: a.count)
        for i in 0..<rows { for c in 6..<(columns - 6) {
            let o = i * columns + c, l = a[o - 5], r = a[o + 5]
            out[o] = max(0, min(18, a[o] - max(l, r) * 0.5 - (l + r) * 0.25))
        } }
        return out
    }

    /// The mean over 25 metres of road, along the slant that gives most.
    private static func along(_ a: [Float], _ rows: Int) -> [Float] {
        var out = [Float](repeating: 0, count: a.count), sum = out
        for (n, s) in slants.enumerated() {
            for i in sum.indices { sum[i] = 0 }
            for d in -12...12 {
                let shift = Int((s * Double(d) / step).rounded(.toNearestOrEven))
                for i in 0..<rows {
                    let from = max(0, min(rows - 1, i + d)) * columns, to = i * columns
                    for c in max(0, -shift)..<min(columns, columns - shift) { sum[to + c] += a[from + c + shift] }
                }
            }
            for i in out.indices { out[i] = n == 0 ? sum[i] / 25 : max(out[i], sum[i] / 25) }
        }
        return out
    }

    /// What stands out from the rest of its row.
    private static func background(_ a: [Float], _ rows: Int, most: Float) -> [Float] {
        var out = a
        for i in 0..<rows {
            let usual = a[(i * columns)..<((i + 1) * columns)].sorted()[columns / 2] * 1.15
            for c in 0..<columns { out[i * columns + c] = min(most, max(0, a[i * columns + c] - usual) / 3) }
        }
        return out
    }

    /// Strips of something else with road on both sides, metre after metre: medians, however narrow, 0 to 1. Cars that stand in a
    /// row look alike at first, but leave gaps.
    private static func strips(_ road: [Float], _ rows: Int, depth: Float) -> [Float] {
        let even = down(road, rows, 3)
        var filled = even
        for i in 0..<rows { for k in max(0, i - 7)...min(rows - 1, i + 7) where k != i { for c in 0..<columns { filled[i * columns + c] = max(filled[i * columns + c], even[k * columns + c]) } } }
        let a = sideways(down(filled, rows, 41), rows, 5)
        var out = a
        for i in 0..<rows { for c in 0..<columns {
            var l: Float = 0, r: Float = 0
            for k in 6...24 { if c >= k { l = max(l, a[i * columns + c - k]) }; if c + k < columns { r = max(r, a[i * columns + c + k]) } }
            out[i * columns + c] = max(0, min(0.2, min(l, r) - a[i * columns + c] - depth)) / 0.2
        } }
        return out
    }

    /// Means along the road, and across it.
    private static func down(_ a: [Float], _ rows: Int, _ n: Int) -> [Float] {
        var out = a
        func mirrored(_ i: Int) -> Int { var k = i; while k < 0 || k >= rows { k = k < 0 ? -k - 1 : 2 * rows - 1 - k }; return k }
        for c in 0..<columns {
            var s: Float = 0
            for k in -(n / 2)...(n / 2) { s += a[mirrored(k) * columns + c] }
            for i in 0..<rows { out[i * columns + c] = s / Float(n); s += a[mirrored(i + n / 2 + 1) * columns + c] - a[mirrored(i - n / 2) * columns + c] }
        }
        return out
    }
    private static func sideways(_ a: [Float], _ rows: Int, _ n: Int) -> [Float] {
        var out = a
        for i in 0..<rows { for c in 0..<columns {
            var s: Float = 0
            for k in (c - n / 2)...(c + n / 2) { s += a[i * columns + (k < 0 ? -k - 1 : k >= columns ? 2 * columns - 1 - k : k)] }
            out[i * columns + c] = s / Float(n)
        } }
        return out
    }

    /// The best run through all looks: edges glide, lanes come and go rarely, and only a junction changes everything at once. And
    /// for every look, what each division of the road is worth with the best that can come before and after it.
    private static func best(_ good: [Float], looks: [Int], rows: Int, states: Int, worth q: Worth) -> (spots: [Spot], open: [UInt8]) {
        let nl = lefts.count, nc = counts.count, nw = widths.count, slide = Float(q.slide), add = Float(q.add), n = looks.count
        func state(_ l: Int, _ c: Int, _ w: Int) -> Int { (l * nc + c) * nw + w }
        var back = [Int32](repeating: 0, count: n * states)
        /// The best sum up to each look, going through them in this order.
        func sweep(_ order: [Int], noting: Bool) -> [Float] {
            var all = [Float](repeating: 0, count: n * states), sum = Array(good[(order[0] * states)..<((order[0] + 1) * states)]), next = sum
            for s in 0..<states { all[order[0] * states + s] = sum[s] }
            for t in order.dropFirst() {
                let top = sum.indices.max { sum[$0] < sum[$1] }!, jump = sum[top] - Float(q.jump)
                for l in 0..<nl { for c in 0..<nc { for w in 0..<nw {
                    let me = state(l, c, w)
                    var v = sum[me], from = me
                    func offer(_ other: Int, _ cost: Float) { if sum[other] - cost > v { v = sum[other] - cost; from = other } }
                    for d in 1...2 {
                        if l >= d { offer(state(l - d, c, w), slide * Float(d * d)) }
                        if l + d < nl { offer(state(l + d, c, w), slide * Float(d * d)) }
                    }
                    if w > 0 { offer(state(l, c, w - 1), 0.25) }
                    if w + 1 < nw { offer(state(l, c, w + 1), 0.25) }
                    for a in 0..<nc where a != c {
                        let cost = add + 0.4 * Float(abs(a - c) - 1), shift = Int((Double(counts[a] - counts[c]) * widths[w] / step).rounded(.toNearestOrEven))
                        offer(state(l, a, w), cost)
                        if l - shift >= 0, l - shift < nl { offer(state(l - shift, a, w), cost) }
                    }
                    if jump > v { v = jump; from = top }
                    next[me] = v + good[t * states + me]
                    if noting { back[t * states + me] = Int32(from) }
                } } }
                swap(&sum, &next)
                for s in 0..<states { all[t * states + s] = sum[s] }
            }
            return all
        }
        let before = sweep(Array(0..<n), noting: true), after = sweep(Array((0..<n).reversed()), noting: false)
        var k = (0..<states).max { before[(n - 1) * states + $0] < before[(n - 1) * states + $1] }!, found = [Spot](repeating: Spot(left: 0, count: 1, width: 3.5, sure: 0), count: n)
        for t in looks.indices.reversed() {
            found[t] = Spot(left: lefts[k / (nc * nw)], count: counts[k / nw % nc], width: widths[k % nw], sure: Double(good[t * states + k]))
            k = Int(back[t * states + k])
        }
        // How likely a lane going our way lies at each place across the road, over all divisions.
        var open = [UInt8](repeating: 0, count: n * places)
        for t in 0..<n {
            var worth = [Float](repeating: 0, count: states), top = -Float.infinity
            for s in 0..<states { worth[s] = before[t * states + s] + after[t * states + s] - good[t * states + s]; top = max(top, worth[s]) }
            var edge = [Double](repeating: 0, count: places + 1), all = 0.0
            for l in 0..<nl { for c in 0..<nc { for w in 0..<nw {
                let v = Double(worth[state(l, c, w)] - top) / doubt
                guard v > -9 else { continue }
                let p = exp(v), a = lefts[l], b = a + Double(counts[c]) * widths[w]
                all += p
                edge[max(0, min(places, Int(((a + wide) / grid).rounded())))] += p
                edge[max(0, min(places, Int(((b + wide) / grid).rounded())))] -= p
            } } }
            var sum = 0.0
            for i in 0..<places { sum += edge[i]; open[t * places + i] = UInt8(max(0, min(200, sum / all * 200))) }
        }
        let spots = (0..<rows).map { i -> Spot in
            let a = min(n - 1, i / every), b = min(n - 1, a + 1), u = Double(i % every) / Double(every), near = found[u > 0.5 ? b : a]
            guard found[a].count == found[b].count, abs(found[a].left - found[b].left) < 1 else { return near }
            return Spot(left: found[a].left + (found[b].left - found[a].left) * u, count: near.count, width: found[a].width + (found[b].width - found[a].width) * u, sure: near.sure)
        }
        return (spots, open)
    }

    /// Half metres across the road, and how much better one reading has to be to be e times as likely.
    static let grid = 0.5, places = 64, doubt = 2.5
    private let open: [UInt8]

    /// How likely it is, from 0 to 1, that a lane going our way lies that far right of the route's line.
    func lane(at s: Double, right: Double) -> Double {
        let t = Int((s - Double(from)) / Double(Self.every) + 0.5), i = Int(((right + Self.wide) / Self.grid).rounded(.down))
        guard t >= 0, (t + 1) * Self.places <= open.count, i >= 0, i < Self.places else { return 0 }
        return Double(open[t * Self.places + i]) / 200
    }
}

/// The lanes along a whole route: stretch after stretch, as their photos come in.
struct RoadBook {
    var parts: [LaneBook] = []
    private func part(_ s: Double) -> LaneBook? { parts.first { $0[s] != nil } }

    /// A stretch read anew takes the place of what was known of it.
    mutating func add(_ part: LaneBook) { parts.removeAll { $0.from == part.from }; parts.append(part) }

    /// What is known of the road at a place; nil where there is no photo yet.
    subscript(s: Double) -> LaneBook.Spot? { part(s)?[s] }
    func lane(at s: Double, right: Double) -> Double { part(s)?.lane(at: s, right: right) ?? 0 }
    func shift(from a: Double, to b: Double) -> Double { parts.reduce(0) { sum, p in p.from < Int(b) && p.from + p.spots.count > Int(a) ? sum + p.shift(from: a, to: b) : sum } }
}
