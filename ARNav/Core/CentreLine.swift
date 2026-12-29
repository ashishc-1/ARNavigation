import Foundation

/// Apple draws a two-way road as one line, near its middle and often a little on the wrong side of it. Seen from above
/// that puts the car among the oncoming traffic. The yellow line between the two directions shows by how much.
enum CentreLine {
    /// Metres to either side that are looked at, and how finely.
    static let reach = 5.1, step = 0.15
    static var offsets: [Double] { stride(from: -reach, through: reach + 0.01, by: step).map { $0 } }

    /// Where the yellow line runs, in metres right of the route, or nil without a clear one. Each row is one place
    /// along the road, half a metre after the last: how yellow the ground is at each of `offsets`, from 0 to 255.
    static func find(_ rows: [[Double]]) -> Double? {
        let places = offsets, block = 32
        var found: [Double] = [], looked = 0
        for start in stride(from: 0, to: rows.count - block / 2, by: block) {
            // Against the rest of its row, so that a yellowish picture or dry grass does not count.
            let part = rows[start..<min(rows.count, start + block)].map { r in let m = r.sorted()[r.count / 2]; return r.map { $0 - m } }
            let mean = places.indices.map { i in part.reduce(0) { $0 + $1[i] } / Double(part.count) }
            looked += 1
            guard let best = mean.indices.max(by: { mean[$0] < mean[$1] }), abs(places[best]) < 3.6, mean[best] > 7 else { continue }
            let near = max(0, best - 1)...min(places.count - 1, best + 1)
            let seen = Double(part.filter { r in near.contains { r[$0] > 8 } }.count) / Double(part.count)
            // A line is narrow: a metre beside it there is nothing like it.
            let rest = mean.indices.filter { abs($0 - best) > 5 }.map { mean[$0] }.max() ?? 0
            if seen > 0.55, mean[best] > rest * 1.35 { found.append(places[best]) }
        }
        let middle = found.isEmpty ? 0 : found.sorted()[found.count / 2], agree = found.filter { abs($0 - middle) < 0.7 }
        guard agree.count >= 2, agree.count * 3 >= looked else { return nil }
        return agree.reduce(0, +) / Double(agree.count)
    }

    /// How far to move the route to the right so that it runs in the first lane on the right-hand side of the line.
    static func shift(_ line: Double?) -> Double { line.map { max(0, min(4, $0 + 1.85)) } ?? 0 }
}
