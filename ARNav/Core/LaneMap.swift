import CoreLocation
import simd

/// Roads around the junctions of a route with their lanes, from OpenStreetMap: known before the drive begins.
struct LaneMap {
    struct Way: Decodable {
        struct Point: Decodable { let lat, lon: Double }
        let type: String
        var tags: [String: String]?
        var geometry: [Point]?
    }
    private struct Answer: Decodable { let elements: [Way] }
    static let laneWidth = 3.5
    let ways: [Way]

    /// `json` is an answer of the Overpass API to a question for ways with their geometry.
    init?(json: Data) {
        guard let a = try? JSONDecoder().decode(Answer.self, from: json) else { return nil }
        ways = a.elements.filter { $0.type == "way" && $0.tags?["highway"] != nil && ($0.geometry?.count ?? 0) > 1 }
    }

    private init(_ ways: [Way]) { self.ways = ways }
    func joined(_ other: LaneMap) -> LaneMap { LaneMap(ways + other.ways) }

    /// The lanes going one way along a road: metres their middles lie right of its line. Nil when nobody may drive that way.
    static func lanes(_ tags: [String: String], along: Bool) -> [Double]? {
        func number(_ key: String) -> Int? { tags[key].flatMap { Double($0) }.map { Int($0) } }
        let kind = tags["highway"] ?? "", back = tags["oneway"] == "-1"
        let one = back || ["yes", "1", "true"].contains(tags["oneway"] ?? "") || kind.hasPrefix("motorway") || tags["junction"] == "roundabout"
        if one {
            guard along != back else { return nil }
            let n = max(1, number("lanes") ?? (["motorway", "trunk", "primary", "secondary"].contains(kind) ? 2 : 1))
            return (0..<n).map { (Double($0) - Double(n - 1) / 2) * laneWidth }
        }
        // The line is the middle of the road, or of the lane in the middle that both sides use to turn.
        let n = max(1, number(along ? "lanes:forward" : "lanes:backward") ?? (number("lanes") ?? 2) / 2), middle = Double(number("lanes:both_ways") ?? 0) / 2
        return (0..<n).map { (middle + Double($0) + 0.5) * laneWidth }
    }

    private static func isCertain(_ tags: [String: String]) -> Bool {
        lanes(tags, along: true) == nil || lanes(tags, along: false) == nil || (Double(tags["lanes"] ?? "2") ?? 2) <= 2
    }

    /// How many lanes, counted from the side turned to, may turn that way, driving `heading` at `spot`. Nil when the map does not say.
    func turning(_ side: Int, at spot: CLLocationCoordinate2D, heading: Double) -> Int? {
        let a = heading * .pi / 180, way = SIMD2(sin(a), cos(a))
        var best: (cost: Double, lanes: String)?
        for w in ways {
            let p = w.geometry!.map { q -> SIMD2<Double> in let o = Geo.offset(from: spot, to: .init(latitude: q.lat, longitude: q.lon)); return [o.east, o.north] }
            for (a, b) in zip(p, p.dropFirst()) where simd_length(b - a) > 0.5 {
                let u = simd_normalize(b - a), same = simd_dot(u, way), q = a + u * max(0, min(simd_length(b - a), simd_dot(-a, u))), off = simd_length(q)
                guard abs(same) > 0.93, off < 9, best.map({ off < $0.cost }) ?? true, Self.lanes(w.tags!, along: same > 0) != nil else { continue }
                best = (off, w.tags![same > 0 ? "turn:lanes:forward" : "turn:lanes:backward"] ?? (same > 0 ? w.tags!["turn:lanes"] : nil) ?? "")
            }
        }
        guard let best, !best.lanes.isEmpty else { return nil }
        let lanes = best.lanes.split(separator: "|", omittingEmptySubsequences: false).map { $0.split(separator: ";").contains { $0.hasSuffix(side < 0 ? "left" : "right") } }
        let n = (side < 0 ? lanes : lanes.reversed()).prefix { $0 }.count
        return n > 0 ? n : nil
    }

    /// The lane a turn ends in: the nearest one on the turn's own side, as the rules have it. Metres right of the map's line there.
    /// `count` is how many lanes go that way. It is `certain` on a carriageway of its own and on a plain road with a lane each
    /// way. Where a wide road for both directions meets a junction, the other side grows lanes for turning, the middle of the
    /// road moves over by as much, and the line on the map does not.
    func exit(of c: RouteCorner) -> (right: Double, slant: Double, count: Int, certain: Bool)? {
        guard !c.around else { return nil }
        let a = c.exit * .pi / 180, way = SIMD2(sin(a), cos(a)), across = SIMD2(cos(a), -sin(a))
        let roads = ways.map { w in (w, w.geometry!.map { q -> SIMD2<Double> in let o = Geo.offset(from: c.exitPoint, to: .init(latitude: q.lat, longitude: q.lon)); return [o.east, o.north] }) }
        // Looked for at several places along the new road. Right at a junction the lines of a map run together to one point,
        // away from where the lanes are.
        var spots: [(d: Double, right: Double, count: Int, certain: Bool)] = []
        for d in stride(from: 6.0, through: 30, by: 3) {
            let at = way * d
            var best: (cost: Double, right: Double, lanes: [Double], certain: Bool)?
            for (w, p) in roads { for (a, b) in zip(p, p.dropFirst()) where simd_length(b - a) > 0.5 {
                let u = simd_normalize(b - a), same = simd_dot(u, way)
                guard abs(same) > 0.93 else { continue }
                let q = a + u * max(-2, min(simd_length(b - a) + 2, simd_dot(at - a, u))), right = simd_dot(q - at, across), on = abs(simd_dot(q - at, way))
                guard on < 4, abs(right) < 14, let lanes = Self.lanes(w.tags!, along: same > 0) else { continue }
                let cost = abs(right) + on
                if best.map({ cost < $0.cost }) ?? true { best = (cost, right, lanes, Self.isCertain(w.tags!)) }
            } }
            if let best, let lane = c.angle > 0 ? best.lanes.last : best.lanes.first { spots.append((d, best.right + lane, best.lanes.count, best.certain)) }
        }
        guard spots.count >= 4 else { return nil }
        // The straight line most of them lie on: the middle of all slopes, then the middle of what is left.
        var slopes: [Double] = []
        for i in spots.indices { for j in (i + 1)..<spots.count { slopes.append((spots[j].right - spots[i].right) / (spots[j].d - spots[i].d)) } }
        func middle(_ v: [Double]) -> Double { let s = v.sorted(); return s[s.count / 2] }
        let slope = max(-0.2, min(0.2, middle(slopes))), right = middle(spots.map { $0.right - slope * $0.d })
        // Pieces that do not fit together, such as a side road picked up on the way, are no knowledge.
        guard spots.filter({ abs($0.right - slope * $0.d - right) < 1.5 }).count * 3 >= spots.count * 2 else { return nil }
        return (right, atan(slope), spots[spots.count / 2].count, spots.allSatisfy(\.certain))
    }
}
