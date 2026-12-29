import CoreGraphics
import Foundation

/// Finds white lines painted across the lane.
enum StopLineReader {
    private static let step = 0.15, first = 4.6, count = 186
    /// The own lane, where a line has to be seen when nothing covers it, and the lanes beside it.
    private static let lane = stride(from: -1.4, through: 1.4, by: 0.2).map { $0 }
    private static let beside = [-5.0, -4.6, -4.2, -3.8, -3.4, -3.0, -2.6, -2.2, -2.0, -1.6, 1.6, 2.0, 2.2, 2.6, 3.0, 3.4, 3.8, 4.2, 4.6, 5.0]
    /// Lines are often not square to the lane: metres further ahead for every metre to the right.
    private static let slants = [0, -0.05, 0.05, -0.1, 0.1, -0.15, 0.15, -0.21, 0.21, -0.28, 0.28, -0.37, 0.37, -0.47, 0.47, -0.6, 0.6, -0.75, 0.75, -0.92, 0.92]

    /// Distances along `path` where a white band crosses the whole lane, the way each one faces (clockwise radians from
    /// straight ahead), and how far the lane lay open to view.
    static func read(_ path: [LinePoint], _ mask: RoadMask, _ p: GroundProjector, luma: (CGPoint) -> Double?) -> (lines: [Double], faces: [Double], clear: Double) {
        guard path.count > 8 else { return ([], [], 0) }
        let way = middle(path), sides = lane + beside
        // How much brighter each spot is than the road before and behind it, as a share of the road's own brightness.
        var light = [[Double]](repeating: [Double](repeating: .nan, count: count), count: sides.count), reach = count
        for i in 0..<count {
            let d = first + Double(i) * step
            guard let at = way(d) else { reach = i; break }
            for (j, s) in sides.enumerated() {
                guard let q = p.project(right: at.x + at.nx * s, forward: at.y + at.ny * s, up: at.z), let c = mask.label(q, in: p.viewSize),
                      RoadMask.isSurface(c), let v = luma(q) else { continue }
                light[j][i] = v
            }
        }
        guard reach > 30 else { return ([], [], 0) }
        var gain = [[Double]](repeating: [Double](repeating: .nan, count: reach), count: sides.count), rise = gain
        for i in 0..<reach {
            // Far away one row of pixels covers more road than the line is wide.
            let d = first + Double(i) * step, pixel = d * d / (p.focal * p.pose.height)
            let half = Int((max(0.12, pixel * 0.5) / step).rounded()), near = Int(((0.42 + pixel * 1.1) / step).rounded()), far = near + max(3, Int((0.6 + pixel) / step))
            guard i - far >= 0, i + far < reach else { continue }
            for j in sides.indices {
                func mean(_ r: ClosedRange<Int>) -> Double { r.map { light[j][$0] }.reduce(0, +) / Double(r.count) }
                let here = mean(i - half...i + half), before = mean(i - far...i - near), after = mean(i + near...i + far)
                guard here.isFinite, before.isFinite, after.isFinite else { continue }
                let road = max(20, (before + after) / 2 - 10)
                gain[j][i] = (here - max(before, after)) / road
                rise[j][i] = (here - before) / max(20, before - 10)
            }
        }
        var score = [Double](repeating: 0, count: reach), force = score, slant = score, clear = 0.0
        for i in 0..<reach {
            let d = first + Double(i) * step, least = d < 14 ? 0.12 : 0.08
            var fits: [(k: Double, force: Double)] = []
            for k in slants {
                var hits = 0, known = 0, aside = 0, asideKnown = 0, starts = 0, sum = 0.0
                for (j, s) in sides.enumerated() {
                    let at = i + Int((s * k / step).rounded())
                    guard at >= 0, at < reach, gain[j][at].isFinite else { continue }
                    sum += max(0, min(0.6, gain[j][at]))
                    if j < lane.count, rise[j][at] > least { starts += 1 }
                    if j < lane.count { known += 1; if gain[j][at] > least { hits += 1 } } else { asideKnown += 1; if gain[j][at] > least { aside += 1 } }
                }
                // A car ahead can cover the line in the own lane; then the lanes beside it have to show it.
                if known >= 9, k == 0, d < 6.5 || clear > d - 1 { clear = d }
                let all = known + asideKnown
                var share = known >= 9 ? Double(hits) / Double(known) : all >= 9 ? Double(hits + aside) / Double(all) - 0.02 : 0
                // Where the broad bars of a crossing begin right behind the line, it stands out only between them.
                if known >= 12, share > 0.3, Double(starts) > 0.84 * Double(known) { share = max(share, 0.8) }
                score[i] = max(score[i], share)
                if share >= 0.67 { force[i] = max(force[i], share * sum / Double(all)); fits.append((k, share * sum / Double(all))) }
            }
            // Several slants fit about as well; the truth lies in their middle.
            fits.removeAll { $0.force < 0.85 * force[i] }
            if !fits.isEmpty { slant[i] = fits.map { $0.k * $0.force }.reduce(0, +) / fits.map { $0.force }.reduce(0, +) }
        }
        var peaks: [Int] = []
        for i in 0..<reach where score[i] >= 0.67 {
            if let last = peaks.last, Double(i - last) * step < 1.3 { if force[i] > force[last] { peaks[peaks.count - 1] = i } } else { peaks.append(i) }
        }
        // The middle of the paint, not its near edge.
        let out = peaks.map { i -> Double in
            let near = (max(0, i - 5)...min(reach - 1, i + 5)).filter { force[$0] > 0.5 * force[i] }
            return first + step * near.map { Double($0) * force[$0] }.reduce(0, +) / near.map { force[$0] }.reduce(0, +)
        }
        let faces = peaks.indices.map { n -> Double in way(out[n]).map { atan2(-$0.ny, $0.nx) - atan(slant[peaks[n]]) } ?? 0 }
        return (out, faces, clear)
    }

    /// The path up to where it starts to swing, then straight on: a stop line lies before the turn, square to the old road.
    private static func middle(_ path: [LinePoint]) -> (Double) -> LinePoint? {
        var out = [path[0]], frozen: SIMD2<Double>?
        for i in 1..<path.count {
            let a = path[i - 1], b = path[i], c = path[min(path.count - 1, i + 3)], z = path[max(0, i - 3)]
            var way = b.place - a.place
            let l = (way.x * way.x + way.y * way.y).squareRoot()
            guard l > 0.01 else { continue }
            way /= l
            if frozen == nil {
                let u = b.place - z.place, w = c.place - b.place, turn = abs(remainder(atan2(w.x, w.y) - atan2(u.x, u.y), 2 * .pi))
                if turn / 3 > 0.045 { frozen = way }
            }
            let f = frozen ?? way, last = out[out.count - 1]
            var q = b
            q.x = last.x + f.x * l; q.y = last.y + f.y * l; q.nx = f.y; q.ny = -f.x; q.ahead = last.ahead + l
            out.append(q)
        }
        return { d in
            guard let i = out.firstIndex(where: { $0.ahead >= d }), i > 0 else { return nil }
            let a = out[i - 1], b = out[i], t = max(0, (d - a.ahead) / max(0.01, b.ahead - a.ahead))
            var q = b
            q.x = a.x + (b.x - a.x) * t; q.y = a.y + (b.y - a.y) * t; q.z = a.z + (b.z - a.z) * t
            return q
        }
    }
}

/// Collects sightings in metres driven, so a line seen from afar stays where it is while the car comes closer.
struct StopLineTracker {
    private struct Spot { var place, doubt, count, gone, face: Double }
    private var spots: [Spot] = []

    mutating func reset() { spots = [] }

    /// `faces` is the way each line faces over the ground. `clear` is how far the lane could be seen: a line that should
    /// show there but does not was a mistake.
    mutating func add(_ distances: [Double], faces: [Double] = [], clear: Double, gone: Double) {
        var found = Set<Int>()
        // A tiny error in the camera's angle moves a far line by metres and a near one hardly at all, and all lines of
        // a frame together. So first find the shift that fits most of them: two lines three metres apart must not swap.
        let places = distances.map { gone + $0 }, most = 1 + 0.1 * (distances.first ?? 0)
        func misfit(_ shift: Double) -> Double {
            0.2 * abs(shift) + places.map { p in min(1.5, spots.map { abs($0.place + shift - p) }.min() ?? 1.5) }.reduce(0, +)
        }
        let shift = ([0] + places.flatMap { p in spots.map { p - $0.place } }.filter { abs($0) < most }).min { misfit($0) < misfit($1) } ?? 0
        for (n, d) in distances.enumerated() {
            let face = n < faces.count ? faces[n] : 0, place = gone + d, noise = 0.15 + 0.012 * d * d
            func gap(_ i: Int) -> Double { abs(spots[i].place + shift - place) }
            let near = spots.indices.filter { !found.contains($0) && gap($0) < 1 }.min { gap($0) < gap($1) }
            if let i = near {
                let trust = spots[i].doubt / (spots[i].doubt + noise * noise)
                spots[i].place += (place - spots[i].place) * trust
                spots[i].face += remainder(face - spots[i].face, 2 * .pi) * max(0.15, trust)
                // The same error comes back in every frame, so many far looks are not worth one from close by.
                spots[i].doubt = max(noise * noise * 2.5, spots[i].doubt * (1 - trust))
                spots[i].count = min(8, spots[i].count + (d < 14 ? 1 : 0.75))
                spots[i].gone = gone
                found.insert(i)
            } else {
                spots.append(Spot(place: place, doubt: noise * noise, count: d < 14 ? 1 : 0.75, gone: gone, face: face))
                found.insert(spots.count - 1)
            }
        }
        for i in spots.indices where !found.contains(i) && (6...13).contains(spots[i].place - gone) && spots[i].place - gone < clear - 1 { spots[i].count -= 0.7 }
        spots.removeAll { $0.count <= 0 || $0.place < gone - 25 || (gone - $0.gone > 12 && $0.count < 3) }
    }

    /// The way the line at `place` faces over the ground.
    func face(at place: Double) -> Double? { spots.filter { abs($0.place - place) < 2.2 }.min { abs($0.place - place) < abs($1.place - place) }?.face }

    /// The first line across the road within a stretch, once it has been seen a few times. One already chosen is kept
    /// unless a nearer one is quite certain: behind a stop line there is often a crossing with two more.
    func first(in range: ClosedRange<Double>, chosen: Double? = nil, gone: Double) -> Double? {
        let sure = spots.filter { $0.count >= 1.9 && range.contains($0.place) }.sorted { $0.place < $1.place }
        if let c = chosen, let kept = spots.filter({ abs($0.place - c) < 2.2 }).min(by: { abs($0.place - c) < abs($1.place - c) }) {
            // Not found again for a few metres although it should be in plain view: an early look had put it wrong.
            if kept.place - gone > 6, gone - kept.gone > 2, let fresh = sure.first(where: { gone - $0.gone < 1.5 && abs($0.place - c) < 7 }) { return fresh.place }
            return sure.first { $0.count >= 3 && $0.place < kept.place - 1.5 && gone - $0.gone < 1.5 }?.place ?? kept.place
        }
        return sure.first?.place
    }
}
