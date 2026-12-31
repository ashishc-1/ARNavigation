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

    private func straight(_ time: Double, speed: Double = 10) throws -> DrivingView {
        var o = [Float](repeating: 0, count: 6504)
        o[990] = 5
        for (i, t) in DrivingView.times.enumerated() { o[i * 15] = Float(speed * t); o[495 + i * 15 + 1] = -3 }
        for line in 0..<4 { for i in 0..<33 { o[4955 + line * 66 + i * 2] = Float(line) * 3.6 - 5.4; o[4955 + line * 66 + i * 2 + 1] = 1.22 } }
        o[5483 + 3] = 4; o[5483 + 5] = 4
        o[5948] = Float(speed)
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

    /// Grey road with dirt south of `edge`, metres north of the origin.
    private func dirt(southOf edge: Double, _ c: RouteCorner) -> RoadPicture {
        let o = Geo.offset(from: origin, to: c.exitPoint)
        return RoadPicture(corner: c, half: 60) { _, north in north + o.north < edge ? [150, 125, 70] : [90, 90, 90] }
    }

    func testTheLeftEdgeOfARoadIsFoundOnThePhoto() throws {
        let c = try corner(-1), north = Geo.offset(from: origin, to: c.exitPoint).north
        // Going west, with the map's lane 4 metres right of the edge.
        let lane = (3..<31).map { (at: SIMD2(-Double($0), 87 - north), right: SIMD2(0.0, 1.0)) }
        let edge = try XCTUnwrap(dirt(southOf: 83, c).leftEdge(along: lane))
        XCTAssertEqual(edge.right, -4, accuracy: 0.4)
        XCTAssertEqual(edge.slant, 0, accuracy: 0.03)
        // Nothing but grey says nothing.
        XCTAssertNil(dirt(southOf: -500, c).leftEdge(along: lane))
    }

    /// The map's lanes may lie metres beside the real ones. A left turn ends in the lane beside the left edge all the same.
    func testALeftTurnEndsBesideTheLeftEdge() throws {
        let west = try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(100, 90), (-100, 90)])])
        for photoFirst in [true, false] {
            var t = GuidanceTracker()
            t.begin(try route(-1), at: 0)
            let picture = dirt(southOf: 83, try XCTUnwrap(t.turns.first))
            if photoFirst { t.pictures = [picture] }
            t.plan(with: west)
            if !photoFirst {
                XCTAssertEqual(try XCTUnwrap(t.exits.first).lane.right, -3.5, accuracy: 0.3)
                t.pictures = [picture]
            }
            XCTAssertEqual(try XCTUnwrap(t.exits.first).lane.right, 83 + RoadPicture.halfLane - 90, accuracy: 0.5)
            XCTAssertEqual(try XCTUnwrap(t.pictures.first).lane.right, try XCTUnwrap(t.exits.first).lane.right)
        }
        // A right turn goes by the right edge in the same way.
        var t = GuidanceTracker()
        t.begin(try route(1), at: 0)
        t.plan(with: try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(-100, 90), (100, 90)])]))
        t.pictures = [dirt(southOf: 81, try XCTUnwrap(t.turns.first))]
        XCTAssertEqual(try XCTUnwrap(t.exits.first).lane.right, 90 - 81 - RoadPicture.halfLane, accuracy: 0.5)
    }

    /// Drives north at `speed(second)`, never turning, on a route that turns right after 90 metres. Returns the tracker, how far
    /// it had come when it gave the turn up, and whether it asked for a new route after that.
    private func drivesOn(_ speed: (Double) -> Double, for seconds: Double) throws -> (t: GuidanceTracker, lost: Double?, asked: Bool) {
        var t = GuidanceTracker(), y = 0.0, lost: Double?, asked = false
        for i in 0...Int(seconds * 20) {
            let now = Double(i) / 20
            y += speed(now) / 20
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                asked = t.add(CLLocation(coordinate: at(0, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: speed(now), timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(try route(1), at: 0) }
            }
            t.advance(to: now)
            t.add(try straight(now, speed: speed(now)), mounting: t.mounting)
            if t.isLost, lost == nil { lost = y }
        }
        return (t, lost, asked)
    }

    /// Who drives past the turn does not want it any more. The line must not go on steering into it.
    func testAPassedTurnIsLetGo() throws {
        let (t, lost, asked) = try drivesOn({ _ in 10 }, for: 14)
        XCTAssertLessThan(try XCTUnwrap(lost), 102)
        XCTAssertGreaterThan(try XCTUnwrap(lost), 60)
        XCTAssertTrue(asked, "it asks for a new route")
        XCTAssertNil(t.maneuver)
        let line = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).points
        XCTAssertGreaterThan(line.count, 15)
        XCTAssertLessThan(line.map { abs($0.x) }.max()!, 0.7, "straight on, along the road")
    }

    /// Slowing down for the turn and waiting in front of it is not driving past.
    func testAWaitingCarKeepsItsTurn() throws {
        let (t, lost, _) = try drivesOn({ max(0, 10 - max(0, $0 - 4) * 1.6) }, for: 20)
        XCTAssertNil(lost)
        XCTAssertNotNil(t.maneuver)
    }

    func testANewRouteGoesOnward() throws {
        func to(_ p: [(Double, Double)], _ first: String) throws -> ActiveRoute {
            try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(p[0].0, p[0].1)], first), (p.map { at($0.0, $0.1) }, "Arrive at the destination")], expectedTime: 60))
        }
        let back = try to([(0, -300), (-200, -300)], "Turn right onto Main St"), round = try to([(0, 40), (8, 40), (8, -300)], "Make a U-turn"), onward = try to([(0, 300), (200, 300)], "Turn right onto Main St")
        XCTAssertEqual(Reroute.best([back, round, onward], heading: 0)?.path.length, onward.path.length)
        XCTAssertNil(Reroute.best([back, round], heading: 0))
        let start = Geo.offset(from: origin, to: Reroute.start(from: origin, heading: 90, speed: 15))
        XCTAssertEqual(start.east, 60, accuracy: 1)
        XCTAssertEqual(start.north, 0, accuracy: 1)
    }

    /// The right edge counts where it is clear and even: a kerb with grass behind it, not trees that hang over the road.
    func testTheRightEdgeIsAKerbAndNotATree() throws {
        let c = try corner(1), o = Geo.offset(from: origin, to: c.exitPoint)
        // Going east, with the map's lane 4 metres left of the edge.
        let lane = (3..<31).map { (at: SIMD2(Double($0), 87 - o.north), right: SIMD2(0.0, -1.0)) }
        let kerb = RoadPicture(corner: c, half: 60) { _, north in north + o.north < 83 ? [150, 125, 70] : [90, 90, 90] }
        XCTAssertEqual(try XCTUnwrap(kerb.rightEdge(along: lane)).right, 4, accuracy: 0.4)
        let trees = RoadPicture(corner: c, half: 60) { east, north in north + o.north < 83 ? (Int(east / 3) % 2 == 0 ? [150, 125, 70] : [60, 55, 20]) : [90, 90, 90] }
        XCTAssertNil(trees.rightEdge(along: lane))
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

    // MARK: One path for everything

    /// The model's path at 10 m/s, `off` metres to the right all along.
    private func ahead(_ off: Double) -> [SIMD2<Double>] { DrivingView.times.map { SIMD2(off * min(1, $0), 10 * $0) } }

    /// Near the car the camera decides, at the far end the lane that is wanted, and in between it is one even bend.
    func testPathGoesFromWhatTheCameraSeesToTheLaneThatIsWanted() throws {
        var path = try XCTUnwrap(PathPlan(way: (0..<90).map { SIMD2(0, Double($0)) }))
        path.follow(ahead(0.8), times: DrivingView.times, found: true)
        path.end(in: .found(spread: 0.4), aside: Dictionary(uniqueKeysWithValues: (50..<85).map { ($0, -3.0) }))
        let p = path.solve()
        XCTAssertEqual(p[0].x, 0, accuracy: 0.05)
        XCTAssertEqual(p[14].x, 0.8, accuracy: 0.25)
        XCTAssertEqual(p[75].x, -3, accuracy: 0.5)
        let bends = (1..<(p.count - 1)).map { p[$0 + 1].x - 2 * p[$0].x + p[$0 - 1].x }
        XCTAssertLessThan(bends.map { abs($0) }.max()!, 0.05)
    }

    /// A model that goes straight on where the route turns off counts up to there and no further.
    func testPathTakesTheTurnThoughTheModelGoesStraightOn() throws {
        let way = (0..<90).map { i in i < 25 ? SIMD2(0.0, Double(i)) : SIMD2(Double(i - 25), 25.0) }
        var path = try XCTUnwrap(PathPlan(way: way))
        XCTAssertLessThan(path.follow(ahead(0), times: DrivingView.times), 32)
        path.end(in: .byGPS, aside: Dictionary(uniqueKeysWithValues: (35..<60).map { ($0, 0.0) }))
        let end = path.solve()[60]
        XCTAssertGreaterThan(end.x, 30)
        XCTAssertEqual(end.y, 25, accuracy: 1)
    }

    /// Where the model makes for the road beside the one that is wanted, that must not swing the far end out to the other side.
    func testModelMakingForAnotherRoadDoesNotSwingTheFarEnd() throws {
        func bend(_ radius: Double, _ n: Int) -> [SIMD2<Double>] {
            var p = [SIMD2<Double>.zero], a = 0.0
            for i in 1..<n { if i > 12, a > -1.3 { a -= 1 / radius }; p.append(p[i - 1] + SIMD2(sin(a), cos(a))) }
            return p
        }
        let way = bend(28, 90), tight = bend(13, 60)
        var path = try XCTUnwrap(PathPlan(way: way))
        path.follow(DrivingView.times.map { tight[min(59, Int(8 * $0))] }, times: DrivingView.times, found: true)
        path.end(in: .found(spread: 1), aside: Dictionary(uniqueKeysWithValues: (48..<84).map { ($0, 0.0) }))
        let p = path.solve()
        for i in 50..<80 { XCTAssertLessThan(simd_length(p[i] - way[i]), 0.8, "at \(i)") }
        // Yet right ahead of the car the model still says where the line runs.
        XCTAssertLessThan(simd_length(p[6] - way[6]), 0.1)
    }

    /// Left across a junction the map's line for a ramp is only a sketch. It is driven as one bend that never turns back.
    func testLeftOntoARampIsOneEvenBend() throws {
        // North, a crooked line over the junction from 50 on, then the ramp's own pavement to the west.
        let ramp = [(0.0, 50.0), (-1, 60), (-12, 74), (-30, 83), (-55, 88), (-90, 91), (-190, 95)]
        let route = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 50)], "Turn left onto the ramp"), (ramp.map { at($0.0, $0.1) }, "Arrive at the destination")], expectedTime: 60))
        let m = try map([(["highway": "secondary", "lanes": "2"], [(0, 0), (0, 200)]), (["highway": "motorway_link", "oneway": "yes", "lanes": "1"], ramp)])
        var t = GuidanceTracker()
        for i in 0...60 {
            let now = Double(i) / 20
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                if i == 0 {
                    t.begin(route, at: 0)
                    t.plan(with: m)
                    let c = try XCTUnwrap(t.turns.first)
                    XCTAssertNotNil(m.bend(of: c))
                    t.pictures.append(RoadPicture(corner: c, half: 90) { _, _ in [90, 90, 90] })
                }
            }
            t.advance(to: now)
            t.add(try straight(now), mounting: t.mounting)
        }
        let p = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).points
        let ways = stride(from: 0, to: 85, by: 5).map { i -> Double in let d = p[i + 5] - p[i]; return atan2(d.x, d.y) }
        for (a, b) in zip(ways, ways.dropFirst()) {
            XCTAssertLessThan(b - a, 0.04, "it turns back")
            XCTAssertGreaterThan(b - a, -0.42, "it is a kink")
        }
        XCTAssertLessThan(ways.last!, -1.3)
        // On the ramp's own pavement it lies where the ramp is.
        let far = try XCTUnwrap(p.first { $0.x < -60 })
        XCTAssertEqual(far.y + 30, 88.4, accuracy: 1.5)
    }

    /// A ramp is a road of its own and bends the way it is drawn. An ordinary corner has no such way.
    func testRampIsFollowedAsItIsDrawn() throws {
        // North, then round to the east on a ramp with a radius of 40 metres that leaves the road at 50.
        let ramp = (0...9).map { k -> (Double, Double) in let a = Double(k) * .pi / 18; return (40 - 40 * cos(a), 50 + 40 * sin(a)) } + [(160, 90)]
        let route = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 50)], "Turn right onto the ramp"), (ramp.map { at($0.0, $0.1) }, "Arrive at the destination")], expectedTime: 60))
        let m = try map([(["highway": "secondary", "lanes": "2"], [(0, 0), (0, 200)]), (["highway": "motorway_link", "oneway": "yes", "lanes": "1"], ramp)])
        var t = GuidanceTracker()
        for i in 0...60 {
            let now = Double(i) / 20
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                if i == 0 {
                    t.begin(route, at: 0)
                    t.plan(with: m)
                    let c = try XCTUnwrap(t.turns.first)
                    XCTAssertNotNil(m.bend(of: c))
                    t.pictures.append(RoadPicture(corner: c, half: 90) { _, _ in [90, 90, 90] })
                }
            }
            t.advance(to: now)
            t.add(try straight(now), mounting: t.mounting)
        }
        // Seen from the car, 30 metres on: every spot of the line on the ramp lies near the ramp.
        let p = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).points.filter { $0.y > 28 && $0.x < 60 && $0.x > 6 }
        XCTAssertGreaterThan(p.count, 20)
        for q in p {
            let e = SIMD2(q.x, q.y + 30), off = e.x < 40 ? abs(simd_length(e - SIMD2(40, 50)) - 40) : abs(e.y - 90)
            XCTAssertLessThan(off, 2.5, "at \(e)")
        }
        XCTAssertNil(try map([(["highway": "primary", "oneway": "yes", "lanes": "3"], [(-100, 90), (100, 90)])]).bend(of: corner(1)))
    }
}
