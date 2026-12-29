import CoreLocation
import simd
import XCTest
@testable import ARNav

/// Planning a turn from what is known of the junction before the car gets there.
final class JunctionTests: XCTestCase {
    private let origin = CLLocationCoordinate2D(latitude: 37.33, longitude: -122.01)
    private func at(_ east: Double, _ north: Double) -> CLLocationCoordinate2D { Geo.coordinate(from: origin, east: east, north: north) }

    /// A map with roads given as tags and points in metres east and north of the origin.
    private func map(_ roads: [([String: String], [(Double, Double)])]) throws -> LaneMap {
        let ways = roads.map { tags, points in
            ["type": "way", "tags": tags, "geometry": points.map { p in let c = at(p.0, p.1); return ["lat": c.latitude, "lon": c.longitude] }] as [String: Any]
        }
        return try XCTUnwrap(LaneMap(json: JSONSerialization.data(withJSONObject: ["elements": ways])))
    }

    /// North for 90 metres, then right or left into the road that crosses there.
    private func route(_ side: Double) throws -> ActiveRoute {
        try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 90)], side > 0 ? "Turn right onto Main St" : "Turn left onto Main St"),
                                          ([at(0, 90), at(200 * side, 90)], "Arrive at the destination")], expectedTime: 60))
    }

    private func corner(_ side: Double) throws -> RouteCorner { try XCTUnwrap(RouteCorner(route(side).path, at: 90)) }

    func testLanesLieBesideTheLineOfTheMap() {
        // A carriageway of its own: the line is its middle. Nobody drives it the other way.
        XCTAssertEqual(LaneMap.lanes(["highway": "primary", "oneway": "yes", "lanes": "3"], along: true), [-3.5, 0, 3.5])
        XCTAssertNil(LaneMap.lanes(["highway": "primary", "oneway": "yes", "lanes": "3"], along: false))
        XCTAssertNil(LaneMap.lanes(["highway": "residential", "oneway": "-1"], along: true))
        // A road for both ways: right of the line, and beyond the lane in the middle that both sides turn from.
        XCTAssertEqual(LaneMap.lanes(["highway": "residential"], along: true), [1.75])
        XCTAssertEqual(LaneMap.lanes(["highway": "secondary", "lanes": "5", "lanes:forward": "2", "lanes:backward": "2", "lanes:both_ways": "1"], along: false), [3.5, 7])
    }

    func testATurnEndsInTheNearestLane() throws {
        let east = try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(-100, 90), (100, 90)])])
        let right = try XCTUnwrap(east.exit(of: corner(1)))
        XCTAssertEqual(right.right, 3.5, accuracy: 0.3)
        XCTAssertEqual(right.count, 3)
        XCTAssertTrue(right.certain)
        let west = try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(100, 90), (-100, 90)])])
        XCTAssertEqual(try XCTUnwrap(west.exit(of: corner(-1))).right, -3.5, accuracy: 0.3)
        // Against the traffic there is no lane to end in.
        XCTAssertNil(try west.exit(of: corner(1)))
        // On a wide road for both ways nobody knows how far the middle has moved at the junction.
        XCTAssertFalse(try XCTUnwrap(map([(["highway": "primary", "lanes": "4"], [(-100, 90), (100, 90)])]).exit(of: corner(1))).certain)
    }

    func testLanesThatMayTurnAreCounted() throws {
        let m = try map([(["highway": "primary", "oneway": "yes", "lanes": "5", "turn:lanes": "left|left|through|through;right|right"], [(0, 0), (0, 88)])])
        XCTAssertEqual(m.turning(-1, at: at(1, 50), heading: 0), 2)
        XCTAssertEqual(m.turning(1, at: at(1, 50), heading: 0), 2)
        XCTAssertNil(m.turning(1, at: at(1, 50), heading: 90))
        XCTAssertNil(try map([(["highway": "primary", "lanes": "4"], [(0, 0), (0, 88)])]).turning(1, at: at(1, 50), heading: 0))
        // From the second of two lanes that turn nobody has to move over.
        let turn = Maneuver(id: 1, along: 300, instruction: "Turn right onto Main St", kind: .right)
        let layout = LaneLayout(lines: [], slope: 0, center: 0, width: 3.5, left: 2, right: 1)
        XCTAssertEqual(LaneAdvice.advise(for: turn, distance: 200, speed: 15, layout: layout)?.lanes, 1)
        XCTAssertEqual(LaneAdvice.advise(for: turn, distance: 200, speed: 15, layout: layout, turning: 2)?.lanes, 0)
    }

    /// Paint on the road leading up to the turn: dashes, an arrow and the stop line.
    private func painted(_ x: Double, _ y: Double) -> Bool {
        if abs(x + 1.8) < 0.15 || abs(x - 1.8) < 0.15 { return y < 70 && y.truncatingRemainder(dividingBy: 12) < 3 && y > 0 }
        if y > 48, y < 52 { return abs(x) < 0.2 }
        if y >= 52, y < 52.6 { return x > -0.2 && x < 1.2 }
        return abs(y - 76) < 0.3 && abs(x) < 1.8
    }

    private func straight(_ time: Double) throws -> DrivingView {
        var o = [Float](repeating: 0, count: 6504)
        o[990] = 5
        for (i, t) in DrivingView.times.enumerated() { o[i * 15] = Float(10 * t); o[495 + i * 15 + 1] = -3 }
        for line in 0..<4 { for i in 0..<33 { o[4955 + line * 66 + i * 2] = Float(line) * 3.6 - 5.4; o[4955 + line * 66 + i * 2 + 1] = 1.22 } }
        o[5483 + 3] = 4; o[5483 + 5] = 4
        o[5948] = 10
        return try XCTUnwrap(o.withUnsafeBufferPointer { DrivingView($0, time: time) })
    }

    /// GPS is off by metres. The paint shows where the car really is, and the turn is planned into the right lane.
    func testTurnIsPlannedIntoTheRightLaneThoughGPSIsOff() throws {
        let map = try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(-100, 90), (100, 90)])]), off = SIMD2(1.5, -3.5)
        /// Where the line comes out, metres north of the origin. The nearest lane is at 86.5.
        func end(knowing: Bool) throws -> Double {
            var t = GuidanceTracker()
            for i in 0...110 {
                let now = Double(i) / 20, y = 10 * now
                t.add(pitch: 0, roll: 0, at: now)
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(off.x, y + off.y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                    if i == 0 {
                        t.begin(try route(1), at: 0)
                        if knowing {
                            t.plan(with: map)
                            let c = try XCTUnwrap(t.turns.first), o = Geo.offset(from: origin, to: c.exitPoint)
                            t.pictures.append(RoadPicture(corner: c, half: 90) { self.painted($0 + o.east, $1 + o.north) ? [230, 230, 230] : [90, 90, 90] })
                        }
                    }
                }
                t.advance(to: now)
                t.add(try straight(now), mounting: t.mounting)
                if i % 3 == 0 {
                    var r = RoadReading()
                    r.time = now
                    if knowing {
                        for a in 0..<110 { for b in 0..<70 {
                            let right = -7 + Double(b) * 0.2, ahead = 4.5 + Double(a) * 0.2
                            r.paint.append((right, ahead, self.painted(right, y + ahead) ? 0.3 : 0))
                        } }
                    }
                    t.add(r)
                    if let paint = t.paintToLay() { var place = paint.place; place.add(paint.spots); t.add(place) }
                }
            }
            let p = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).points
            let last = try XCTUnwrap(Array(zip(p, p.dropFirst())).last { $1.x - $0.x > 0.95 && $0.x > 14 }).0
            return last.y + 55
        }
        XCTAssertEqual(try end(knowing: true), 86.5, accuracy: 0.8)
        XCTAssertGreaterThan(abs(try end(knowing: false) - 86.5), 1.5)
    }

    /// GPS says how fast the car was a moment ago. Braking must not leave the car metres too far on.
    func testDistanceIsRightAfterBraking() throws {
        var t = GuidanceTracker(), gone = 0.0
        func speed(_ s: Double) -> Double { max(4, min(14, 14 - 2.5 * (s - 6))) }
        let route = try route(1)
        for i in 0...220 {
            let now = Double(i) / 20
            if i > 0 { gone += speed(now) / 20 }
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 0), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: speed(now - 0.3), timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(route, at: 0) }
            }
            t.advance(to: now)
            // The picture is quick, but takes the car to be a little faster than it is.
            var o = [Float](repeating: 0, count: 6504)
            o[990] = 5; o[5948] = Float(speed(now) * 1.05)
            for (k, s) in DrivingView.times.enumerated() { o[k * 15] = Float(speed(now) * s) }
            t.add(try XCTUnwrap(o.withUnsafeBufferPointer { DrivingView($0, time: now) }), mounting: t.mounting)
        }
        XCTAssertEqual(t.driven, gone, accuracy: gone * 0.02)
    }

    /// Only places near the turns are asked about, never where the trip begins or ends.
    @MainActor func testOnlyJunctionsAreAskedAbout() throws {
        let path = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 900)], "Turn right onto Main St"), ([at(0, 900), at(900, 900)], "Arrive at the destination")], expectedTime: 60)).path
        let q = JunctionData.question([try XCTUnwrap(RouteCorner(path, at: 900))], path)
        let numbers = q.split(whereSeparator: { "(),;:".contains($0) }).compactMap { Double($0) }.filter { abs($0) > 30 && $0 != 60 }
        for (lat, lon) in zip(numbers, numbers.dropFirst()) where lat > 0 && lon < 0 {
            let o = Geo.offset(from: origin, to: .init(latitude: lat, longitude: lon))
            XCTAssertLessThan(hypot(o.east, o.north - 900), 400)
        }
        XCTAssertTrue(q.contains("way(around:60,"))
    }

    /// Seen edge-on far ahead, the road round the corner is hidden by what stands beside it, so little of it is drawn.
    func testLineDoesNotRunAcrossPavementRoundAFarCorner() throws {
        let p = GroundProjector(viewSize: CGSize(width: 1300, height: 600), focal: 900, pose: CameraPose(height: 1.3))
        func last(corner: Int) throws -> LinePoint {
            var state = RenderState(car: origin, heading: 0, along: 0, pose: p.pose)
            let points = (0..<80).map { i in i <= corner ? SIMD2(0.0, Double(i)) : SIMD2(Double(i - corner), Double(corner)) }
            state.line = RoadLine(points: points, along: points.indices.map(Double.init))
            state.sight = 200
            return try XCTUnwrap(XCTUnwrap(RoadScene(state: state, projector: p)).path.last { $0.seen > 0.1 })
        }
        XCTAssertLessThan(try last(corner: 35).ahead, 35 + 12)
        XCTAssertGreaterThan(try last(corner: 35).ahead, 35)
        // Close by it is seen as a road, and it is drawn until it leaves the picture.
        let near = try last(corner: 12)
        XCTAssertGreaterThan(try XCTUnwrap(p.project(right: near.x, forward: near.y)).x, 1300)
    }
}
