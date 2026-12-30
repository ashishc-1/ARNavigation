import CoreLocation
import simd
import XCTest
@testable import ARNav

final class CoreTests: XCTestCase {
    private let size = CGSize(width: 800, height: 400)
    private func projector(_ pose: CameraPose) -> GroundProjector { .init(viewSize: size, focal: 600, pose: pose) }
    private let origin = CLLocationCoordinate2D(latitude: 37.33, longitude: -122.01)
    private func at(_ east: Double, _ north: Double) -> CLLocationCoordinate2D { Geo.coordinate(from: origin, east: east, north: north) }

    func testRoadAheadSitsBelowHorizonAndRisesWithDistance() throws {
        let p = projector(.init(height: 1.5))
        let near = try XCTUnwrap(p.project(right: 0, forward: 10)), far = try XCTUnwrap(p.project(right: 0, forward: 100))
        XCTAssertEqual(near.x, 400, accuracy: 0.001)
        XCTAssertEqual(near.y, 200 + 600 * 1.5 / 10, accuracy: 0.001)
        XCTAssertLessThan(far.y, near.y)
        XCTAssertGreaterThan(far.y, 200)
        XCTAssertNil(p.project(right: 0, forward: -5))
    }

    func testPoseDirections() throws {
        XCTAssertGreaterThan(try XCTUnwrap(projector(.init()).project(right: 2, forward: 20)).x, 400)
        // Looking up moves the road down the picture.
        let level = try XCTUnwrap(projector(.init()).project(right: 0, forward: 20))
        XCTAssertGreaterThan(try XCTUnwrap(projector(.init(pitch: 0.05)).project(right: 0, forward: 20)).y, level.y)
        // Aiming right moves the road ahead to the left.
        XCTAssertLessThan(try XCTUnwrap(projector(.init(yawOffset: 0.1)).project(right: 0, forward: 20)).x, 400)
        // Rolling clockwise turns the picture counter-clockwise: a point on the right moves up.
        let flat = try XCTUnwrap(projector(.init()).project(right: 5, forward: 20))
        XCTAssertLessThan(try XCTUnwrap(projector(.init(roll: 0.1)).project(right: 5, forward: 20)).y, flat.y)
    }

    func testFocalForAspectFill() {
        let f = GroundProjector.focal(fieldOfView: 90, buffer: .init(width: 1920, height: 1080), view: .init(width: 960, height: 400))
        XCTAssertEqual(f, 480, accuracy: 0.001)
    }

    func testAttitudeFromGravity() {
        let landscape = DeviceAttitude(gravity: (-1, 0, 0), previousAngle: 0)
        XCTAssertEqual(landscape.rotationAngle, 0)
        XCTAssertEqual(landscape.roll, 0, accuracy: 1e-9)
        XCTAssertEqual(DeviceAttitude(gravity: (0, -1, 0), previousAngle: 0).rotationAngle, 90)
        XCTAssertEqual(DeviceAttitude(gravity: (1, 0, 0), previousAngle: 0).rotationAngle, 180)
        // Screen tipped to face up means the back camera looks down.
        XCTAssertLessThan(DeviceAttitude(gravity: (-0.98, 0, -0.17), previousAngle: 0).pitch, 0)
        // Small tilt keeps the orientation and shows up as roll.
        let tilted = DeviceAttitude(gravity: (-cos(0.1), -sin(0.1), 0), previousAngle: 0)
        XCTAssertEqual(tilted.rotationAngle, 0)
        XCTAssertEqual(tilted.roll, 0.1, accuracy: 1e-9)
    }

    func testPathMatching() throws {
        let path = try XCTUnwrap(RoutePath([at(0, 0), at(0, 100), at(100, 100)]))
        XCTAssertEqual(path.length, 200, accuracy: 0.1)
        let m = try XCTUnwrap(path.nearest(to: at(5, 40)))
        XCTAssertEqual(m.along, 40, accuracy: 0.1)
        XCTAssertEqual(m.lateral, 5, accuracy: 0.1)
        XCTAssertEqual(Geo.wrap180(path.bearing(at: 30)), 0, accuracy: 0.1)
        XCTAssertEqual(path.bearing(at: 160), 90, accuracy: 0.1)
        XCTAssertEqual(try XCTUnwrap(path.nearest(to: at(50, 100), within: 0...50)).along, 100, accuracy: 0.1)
    }

    func testManeuversSitAtStepEnds() throws {
        let route = try XCTUnwrap(ActiveRoute(steps: [
            ([at(0, 0)], ""),
            ([at(0, 0), at(0, 100)], "Turn right onto Main St"),
            ([at(0, 100), at(100, 100)], "Arrive at the destination"),
        ], expectedTime: 60))
        XCTAssertEqual(route.maneuvers.map(\.kind), [.right, .arrive])
        XCTAssertEqual(route.maneuvers[0].along, 100, accuracy: 0.1)
        XCTAssertEqual(route.maneuvers[0].signText, "Main St")
        XCTAssertEqual(route.nextManeuver(after: 120)?.kind, .arrive)
    }

    // MARK: Recorded drives must not see the future

    /// Runs a drive up to `time`, optionally with everything after that moment deleted from the recording.
    private func run(_ r: Recording, to time: Double, deletingFuture: Bool) throws -> GuidanceTracker {
        var json: [String: Any] = ["title": r.title, "fieldOfView": r.fieldOfView, "cameraHeight": r.cameraHeight,
                                   "duration": r.duration, "destination": r.destination]
        json["gps"] = deletingFuture ? r.gps.filter { $0[0] <= time } : r.gps
        json["motion"] = deletingFuture ? r.motion.filter { $0[0] <= time } : r.motion
        let copy = try JSONDecoder().decode(Recording.self, from: JSONSerialization.data(withJSONObject: json))
        let line = [r.start, r.end]
        let route = try XCTUnwrap(ActiveRoute(steps: [(line, "")], expectedTime: 60))
        var feed = RecordingFeed(copy), tracker = GuidanceTracker()
        tracker.begin(route, at: 0)
        for t in stride(from: 0.0, through: time, by: 0.05) {
            _ = feed.advance(to: t, into: &tracker)
            tracker.advance(to: t)
        }
        return tracker
    }

    func testReplayIsUnaffectedByWhatHappensLater() throws {
        XCTAssertEqual(Recording.bundled.count, 4)
        for r in Recording.bundled {
            XCTAssertNotNil(r.videoURL)
            for t in [4.0, 11, 19, 33] {
                let full = try run(r, to: t, deletingFuture: false), cut = try run(r, to: t, deletingFuture: true)
                XCTAssertEqual(full.along, cut.along)
                XCTAssertEqual(full.speed, cut.speed)
                XCTAssertEqual(full.heading.heading, cut.heading.heading)
                XCTAssertEqual(full.pose(height: 1), cut.pose(height: 1))
                XCTAssertEqual(full.state(pose: CameraPose())?.points(wholeRoute: true), cut.state(pose: CameraPose())?.points(wholeRoute: true))
            }
        }
    }

    // MARK: Reading the road

    func testGroundDistanceUndoesProjection() throws {
        let p = projector(.init(height: 1.3, pitch: -0.04, roll: 0.02))
        for d in [6.0, 20, 45] {
            let q = try XCTUnwrap(p.project(right: 0, forward: d))
            XCTAssertEqual(try XCTUnwrap(p.groundDistance(x: q.x, y: q.y)), d, accuracy: d * 0.02)
        }
        XCTAssertNil(p.groundDistance(x: 400, y: 10))
    }

    func testOnlyThingsStandingUpHideThePath() {
        let n = RoadMask.side
        var labels = [UInt8](repeating: 187, count: n * n) // sky
        for i in (n * n / 2)..<(n * n) { labels[i] = RoadMask.road }
        func fill(_ c: UInt8, x: Range<Int>, y: Range<Int>) { for b in y { for a in x { labels[b * n + a] = c } } }
        fill(193, x: 0..<60, y: 200..<330)    // grassy bank rising past the horizon
        fill(0, x: 200..<260, y: 300..<330)   // unnamed patch lying on the road
        let hidden = RoadMask(labels: labels).blocked(horizon: n / 2)
        XCTAssertTrue(hidden[300 * n + 30])
        XCTAssertFalse(hidden[315 * n + 230])
        XCTAssertFalse(hidden[400 * n + 300])
        fill(3, x: 100..<160, y: 215..<300)   // car: roof above the horizon
        fill(3, x: 300..<360, y: 320..<350)   // dark patch mistaken for a car
        let cars = RoadMask(labels: labels).vehicles(horizon: n / 2)
        XCTAssertTrue(cars[290 * n + 130])
        XCTAssertFalse(cars[330 * n + 330])
    }

    func testHillKeepsRoadContinuous() {
        let up = RoadProfile(angle: 0.05)
        XCTAssertEqual(up.height(at: 0), 0)
        XCTAssertEqual(up.height(at: 80), 4, accuracy: 0.001)
        XCTAssertLessThan(up.height(at: 20), 0.3)
        XCTAssertEqual(RoadProfile.flat.height(at: 50), 0)
    }

    func testMountAngleIgnoresHillsButKeepsBumps() throws {
        var f = RoadPitchFilter()
        f.update(gravityPitch: -0.05, moving: true, dt: 0.02)
        for _ in 0..<100 { f.update(gravityPitch: 0.03, moving: true, dt: 0.02) } // two seconds after a slope begins
        XCTAssertEqual(try XCTUnwrap(f.pitch), -0.05, accuracy: 0.01)
        f.update(gravityPitch: 0.05, moving: true, dt: 0.02)
        XCTAssertGreaterThan(try XCTUnwrap(f.pitch), -0.035)
    }

    /// Paints a road from above: `lines` are (offset, dashed, yellow).
    private func paint(_ lines: [(Double, Bool, Bool)], slope: Double = 0) -> LaneLayout? {
        LaneDetector.detect { x, d in
            for (at, dashed, yellow) in lines where abs(x - at - slope * d) < 0.09 && (!dashed || d.truncatingRemainder(dividingBy: 9) < 3.5) {
                return .init(luma: 190, blue: yellow ? 100 : 128, road: true)
            }
            return .init(luma: 80, blue: 128, road: true)
        }.layout
    }

    func testLanesAreCountedOnlyWhereTheyCanBeUsed() throws {
        let l = try XCTUnwrap(paint([(-5.3, false, true), (-1.8, true, false), (1.7, true, false), (5.2, false, false)], slope: 0.025))
        XCTAssertEqual(l.width, 3.5, accuracy: 0.25)
        XCTAssertEqual(l.center, 0, accuracy: 0.25)
        XCTAssertEqual([l.left, l.right], [1, 1])
        // A yellow line is never crossed, even with a lane beyond it.
        let two = try XCTUnwrap(paint([(-5.3, false, false), (-1.8, true, true), (1.7, false, false)]))
        XCTAssertEqual([two.left, two.right], [0, 0])
        XCTAssertTrue(two.leftKnown)
        // Past a plainly white dashed line, a full lane of road ending at a curb counts as a lane.
        let curb = try XCTUnwrap(paint([(-1.8, true, false), (1.7, false, false)]))
        XCTAssertEqual(curb.left, 1)
        // Worn yellow paint looks nearly white. Across it may be oncoming traffic, so it must not count.
        let worn = try XCTUnwrap(LaneDetector.detect { x, d in
            let left = abs(x + 1.8) < 0.09 && d.truncatingRemainder(dividingBy: 9) < 3.5, right = abs(x - 1.7) < 0.09
            return .init(luma: left || right ? 190 : 80, blue: left ? 126 : right ? 129 : 128, road: true)
        }.layout)
        XCTAssertEqual(worn.left, 0)
        XCTAssertFalse(worn.leftKnown)
    }

    func testLeftLaneNeedsSeveralSecondsOfAgreement() {
        var t = LaneTracker()
        var open = threeLanes, shut = threeLanes
        open.left = 1; shut.left = 0; shut.leftKnown = false
        for i in 0..<30 { t.add(i % 2 == 0 ? open : shut, at: Double(i) * 0.15) } // half the readings disagree
        XCTAssertEqual(t.layout?.left, 0)
        for i in 30..<70 { t.add(open, at: Double(i) * 0.15) }
        XCTAssertEqual(t.layout?.left, 1)
    }

    // MARK: Turns

    func testCornerIsFoundHoweverTheMapDrawsIt() throws {
        let square = try XCTUnwrap(RoutePath([at(0, 0), at(0, 120), at(-150, 120)]))
        let c = try XCTUnwrap(RouteCorner(square, at: 120))
        XCTAssertEqual(c.angle, -90, accuracy: 2)
        // A big junction drawn as a small box, two corners where a driver makes one turn.
        let box = try XCTUnwrap(RoutePath([at(0, 0), at(0, 120), at(-10, 134), at(-22, 126), at(-190, 126)]))
        XCTAssertEqual(try XCTUnwrap(RouteCorner(box, at: 122)).angle, -90, accuracy: 6)
        // A slip lane in short pieces.
        let slip = try XCTUnwrap(RoutePath([at(0, 0), at(0, 100), at(6, 122), at(18, 138), at(36, 148), at(180, 148)]))
        XCTAssertEqual(try XCTUnwrap(RouteCorner(slip, at: 130)).angle, 90, accuracy: 6)
        XCTAssertNil(RouteCorner(try XCTUnwrap(RoutePath([at(0, 0), at(0, 300)])), at: 150))
    }

    func testTurnMatchesHowPeopleDrive() throws {
        // New road 40 m ahead, crossing at a right angle.
        for (side, before, closest) in [(-1.0, 9.0...22.0, 4.0...10.5), (1.0, 7.0...17.5, 3.2...7.3)] {
            let curve = try XCTUnwrap(TurnCurve(exit: [30 * side, 40], way: [side, 0], ray: [0, 1]))
            let points = curve.points(step: 0.5)
            XCTAssertEqual(points[0], .zero)
            let begins = try XCTUnwrap(points.first { abs($0.x) > 0.3 })
            XCTAssertTrue(before.contains(40 - begins.y), "\(40 - begins.y)")
            XCTAssertTrue(closest.contains(points.map { hypot($0.x, $0.y - 40) }.min()!))
            XCTAssertEqual(curve.landing.y, 40, accuracy: 0.01)
            // One smooth bend: never a kink.
            for i in 2..<points.count {
                let a = points[i - 1] - points[i - 2], b = points[i] - points[i - 1]
                XCTAssertLessThan(abs(atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y)) * 180 / .pi, 6)
            }
        }
    }

    func testTurnTightensWhenTheCornerIsClose() throws {
        let near = try XCTUnwrap(TurnCurve(exit: [-20, 8], way: [-1, 0], ray: [0, 1]))
        XCTAssertEqual(near.straight, 0, accuracy: 0.01)
        XCTAssertEqual(near.landing.y, 8, accuracy: 0.01)
        XCTAssertNil(TurnCurve(exit: [3, 50], way: [0, 1], ray: [0, 1])) // same direction: nothing to turn into
    }

    // MARK: Choosing a lane

    private let threeLanes = LaneLayout(lines: [], slope: 0, center: 0, width: 3.5, left: 1, right: 1)
    private func turn(_ kind: String) -> Maneuver {
        Maneuver(id: 1, along: 0, instruction: "Turn \(kind)", kind: .init(instruction: "Turn \(kind)", turnAngle: 0, isLast: false))
    }

    /// Ten readings a second: a slow car ahead and one in the left lane pulling away.
    private func drive(_ planner: inout LanePlanner, _ traffic: inout TrafficTracker, from: Double, seconds: Double, leftSpeed: Double,
                       maneuver: Maneuver? = nil, distance: Double = 5000) -> [LaneAdvice?] {
        stride(from: 0, to: seconds, by: 0.1).map { dt in
            let t = from + dt
            traffic.add([.init(x: 0, distance: 25), .init(x: -3.5, distance: 20 + (leftSpeed - 20) * dt.truncatingRemainder(dividingBy: 4))], ownSpeed: 20, at: t)
            planner.update(time: t, maneuver: maneuver, distance: distance, speed: 20, layout: threeLanes, traffic: traffic)
            return planner.advice
        }
    }

    func testFasterLaneNeedsTimeAndNeverFlickers() {
        var planner = LanePlanner(), traffic = TrafficTracker()
        let shown = drive(&planner, &traffic, from: 0, seconds: 20, leftSpeed: 26)
        XCTAssertTrue(shown.prefix(50).allSatisfy { $0 == nil })
        XCTAssertEqual(shown.last??.reason, .traffic)
        XCTAssertEqual(shown.last??.side, -1)
        let changes = zip(shown, shown.dropFirst()).filter { $0 != $1 }.count
        XCTAssertEqual(changes, 1)
    }

    func testSmallSpeedDifferenceIsIgnored() {
        var planner = LanePlanner(), traffic = TrafficTracker()
        XCTAssertTrue(drive(&planner, &traffic, from: 0, seconds: 20, leftSpeed: 21.5).allSatisfy { $0 == nil })
    }

    func testComingTurnBeatsFasterLane() {
        var planner = LanePlanner(), traffic = TrafficTracker()
        // Right turn in 700 m: too close to go left for speed, still too far to announce the turn lane.
        let waiting = drive(&planner, &traffic, from: 0, seconds: 20, leftSpeed: 27, maneuver: turn("right"), distance: 700)
        XCTAssertTrue(waiting.allSatisfy { $0 == nil })
        // Closer in, it asks for the right lane even though the left one is faster.
        let near = drive(&planner, &traffic, from: 20, seconds: 5, leftSpeed: 27, maneuver: turn("right"), distance: 400)
        XCTAssertTrue(near.allSatisfy { $0 == LaneAdvice(side: 1, lanes: 1) })
    }

    func testOncomingLaneIsNeverSuggested() {
        var planner = LanePlanner(), traffic = TrafficTracker()
        for i in 0..<30 {
            let t = Double(i) * 0.1
            traffic.add([.init(x: -3.5, distance: 48 - t * 14)], ownSpeed: 7, at: t)
            planner.update(time: t, maneuver: turn("left"), distance: 150, speed: 7, layout: threeLanes, traffic: traffic)
        }
        XCTAssertEqual(planner.advice?.side, -1)
        XCTAssertEqual(planner.advice?.lanes, 0)
    }

    func testSolidLineEndsTheSuggestion() {
        var planner = LanePlanner()
        var open = threeLanes, closed = threeLanes
        open.left = 0; closed.left = 0; closed.right = 0; closed.rightBarred = true
        func run(_ layout: LaneLayout?, from: Double, seconds: Double, distance: Double) -> [LaneAdvice?] {
            stride(from: 0, to: seconds, by: 0.15).map { dt in
                planner.update(time: from + dt, maneuver: turn("right"), distance: distance, speed: 15, layout: layout, traffic: TrafficTracker())
                return planner.advice
            }
        }
        XCTAssertEqual(run(open, from: 0, seconds: 3, distance: 300).last??.lanes, 1)
        // From the moment the line is solid there is no more talk of crossing it, also once it can no longer be read.
        XCTAssertTrue(run(closed, from: 3, seconds: 2, distance: 200).allSatisfy { $0 == nil })
        XCTAssertTrue(run(nil, from: 5, seconds: 6, distance: 100).allSatisfy { $0 == nil })
    }

    func testNoMoveIsBegunTooLate() {
        var planner = LanePlanner()
        for i in 0..<40 {
            let t = Double(i) * 0.15
            planner.update(time: t, maneuver: turn("right"), distance: 150 - 17 * t, speed: 17, layout: threeLanes, traffic: TrafficTracker())
            XCTAssertEqual(planner.advice?.lanes ?? 0, 0)
        }
    }

    func testParkingStripIsNoLaneUntilSomeoneDrivesInIt() {
        var strip = threeLanes
        strip.left = 0; strip.right = 0; strip.rightKnown = false; strip.rightMaybe = true
        for driving in [false, true] {
            var planner = LanePlanner(), traffic = TrafficTracker()
            for i in 0..<60 {
                let t = Double(i) * 0.1
                if driving { traffic.add([.init(x: 3.5, distance: 25 + t)], ownSpeed: 12, at: t) }
                planner.update(time: t, maneuver: turn("right"), distance: 280, speed: 12, layout: strip, traffic: traffic)
            }
            XCTAssertEqual(planner.advice, LaneAdvice(side: 1, lanes: driving ? 1 : nil))
        }
    }

    func testManeuverMovesBackToTheRealCorner() throws {
        // The step ends 40 m after the corner, as Apple does at some freeway ramps.
        let route = try XCTUnwrap(ActiveRoute(steps: [
            ([at(0, 0), at(0, 200), at(-40, 200)], "Turn left to merge onto I-280 North"),
            ([at(-40, 200), at(-300, 200)], ""),
        ], expectedTime: 60))
        XCTAssertEqual(route.maneuvers[0].along, 200, accuracy: 3)
        XCTAssertEqual(route.maneuvers[0].kind, .left)
    }

    func testHeadingCorrectionsEaseInAcrossNorth() throws {
        var f = HeadingFilter()
        f.correct(course: 350)
        f.correct(course: 10, gain: 0.5)
        XCTAssertEqual(try XCTUnwrap(f.heading), 350, accuracy: 0.001) // nothing jumps when a fix arrives
        for _ in 0..<400 { f.integrate(yawRate: 0, dt: 0.02) }
        XCTAssertEqual(Geo.wrap180(try XCTUnwrap(f.heading)), 0, accuracy: 0.01)
        for _ in 0..<50 { f.integrate(yawRate: -.pi / 2, dt: 0.02) } // clockwise, a right turn
        XCTAssertEqual(try XCTUnwrap(f.heading), 90, accuracy: 0.1)
        XCTAssertEqual(f.turned, 90, accuracy: 0.001)
    }

    // MARK: The line must not shake

    private func straightLine(at x: Double) -> RoadLine {
        RoadLine(points: (0..<RoadLine.count).map { [x, Double($0)] }, along: (0..<RoadLine.count).map(Double.init))
    }

    func testSuddenReadingMovesTheLineGradually() throws {
        var s = LineSteadier()
        s.update(straightLine(at: 0), moved: 0, turned: 0, drift: 0, dt: 0.05)
        var last = 0.0, biggest = 0.0
        for _ in 0..<60 {
            s.update(straightLine(at: 1), moved: 0.75, turned: 0, drift: 0, dt: 0.05) // one metre off, all at once
            let x = try XCTUnwrap(s.line).at(20).x
            biggest = max(biggest, abs(x - last))
            last = x
        }
        XCTAssertLessThan(biggest, 0.35)
        XCTAssertEqual(last, 1, accuracy: 0.02)
    }

    func testLineStaysOnTheRoadWhileTheCarTurns() throws {
        // A fixed straight road, seen from a car turning right on the spot it drives over.
        var s = LineSteadier()
        s.update(straightLine(at: 0), moved: 0, turned: 0, drift: 0, dt: 0.05)
        let stale = straightLine(at: 0)
        s.update(stale, moved: 0, turned: 0.05, drift: 0, dt: 0.0001) // no time for new information to act
        XCTAssertEqual(try XCTUnwrap(s.line).at(40).x, -40 * sin(0.05) - 1.8 * 0.05, accuracy: 0.1)
    }

    func testMapKinksAreIronedOutButCornersStay() throws {
        let kink = try XCTUnwrap(RoutePath([at(0, 0), at(0, 100), at(3, 110), at(3, 220)]))
        let turns = stride(from: 60.0, to: 160, by: 2).map { abs(Geo.wrap180(kink.bearing(at: $0 + 2) - kink.bearing(at: $0))) }
        XCTAssertLessThan(try XCTUnwrap(turns.max()), 3)
        let corner = try XCTUnwrap(RoutePath([at(0, 0), at(0, 100), at(100, 100)]))
        XCTAssertLessThan(Geo.distance(corner.smoothed(at: 100), at(0, 100)), 4)
    }

    // MARK: The driving model draws, the map only hints

    /// The model's raw numbers for a path that bends evenly: `turn` radians per metre, clockwise.
    private func view(turn: Double = 0, speed: Double = 10, seconds: Double = 10, time: Double) throws -> DrivingView {
        var o = [Float](repeating: 0, count: 6504)
        o[990] = 5
        for (i, t) in DrivingView.times.enumerated() {
            let d = speed * min(t, seconds)
            let x = abs(turn) > 1e-9 ? (1 - cos(turn * d)) / turn : 0, y = abs(turn) > 1e-9 ? sin(turn * d) / turn : d
            o[i * 15] = Float(y); o[i * 15 + 1] = Float(x); o[i * 15 + 2] = 0
            o[495 + i * 15 + 1] = -3
        }
        for line in 0..<4 { for i in 0..<33 { o[4955 + line * 66 + i * 2] = Float(line) * 3.6 - 5.4; o[4955 + line * 66 + i * 2 + 1] = 1.22 } }
        o[5483 + 3] = 4; o[5483 + 5] = 4
        o[5948] = Float(speed)
        return try XCTUnwrap(o.withUnsafeBufferPointer { DrivingView($0, time: time) })
    }

    /// Drives north from the origin at 10 m/s for `time` seconds.
    private func drive(_ route: ActiveRoute, for time: Double, course: Double = 0, bend: Double = 0, seen: ((Double) throws -> DrivingView?)) throws -> RenderState {
        var tracker = GuidanceTracker()
        var a = course * .pi / 180, x = 0.0, y = 0.0
        for i in 0...Int(time * 20) {
            let t = Double(i) / 20
            if i > 0 { a += bend * 0.5; x += 0.5 * sin(a); y += 0.5 * cos(a) }
            tracker.add(yawRate: i > 0 ? -bend * 10 : 0, dt: 0.05)
            tracker.add(pitch: 0, roll: 0, at: t)
            if i % 20 == 0 {
                let c = at(x, y)
                _ = tracker.add(CLLocation(coordinate: c, altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: Geo.wrap360(a * 180 / .pi), speed: 10, timestamp: Date()), age: 0, at: t)
                if i == 0 { tracker.begin(route, at: 0) }
            }
            tracker.advance(to: t)
            // The picture turns as the car does.
            if var v = try seen(t) { v.spin.z = i > 0 ? bend * 10 : 0; tracker.add(v, mounting: tracker.mounting) }
        }
        return try XCTUnwrap(tracker.state(pose: tracker.pose(height: 1.22)))
    }

    private func route(_ points: [CLLocationCoordinate2D]) throws -> ActiveRoute {
        try XCTUnwrap(ActiveRoute(steps: [(points, "Arrive at the destination")], expectedTime: 60))
    }

    func testLineFollowsTheVideoWhenTheMapIsOff() throws {
        // The map says the road kinks 25 degrees right ahead and lies 6 m to one side; the picture shows it straight.
        let kinked = try route([at(6, 0), at(6, 60), at(6 + 200 * sin(0.44), 60 + 200 * cos(0.44))])
        let line = try XCTUnwrap(drive(kinked, for: 4) { try self.view(time: $0) }.line)
        for d in [8.0, 20, 40, 60] { XCTAssertEqual(line.at(d).x, 0, accuracy: 0.25, "at \(d) m") }
        // And the other way round: a bend only the camera can see.
        let straight = try route([at(0, 0), at(0, 400)])
        let bent = try XCTUnwrap(drive(straight, for: 3, bend: 0.01) { try self.view(turn: 0.01, time: $0) }.line)
        XCTAssertEqual(bent.at(40).x, 7.8, accuracy: 1)
    }

    func testMapGivesTheDirectionBeyondWhatIsSeen() throws {
        // The model only sees 20 m; the map knows the road bends right after that. The line must not jump sideways.
        let kinked = try route([at(3, 0), at(3, 75), at(3 + 200 * sin(0.4), 75 + 200 * cos(0.4))])
        let line = try XCTUnwrap(drive(kinked, for: 4) { try self.view(seconds: 2, time: $0) }.line)
        XCTAssertEqual(line.at(12).x, 0, accuracy: 0.3)
        XCTAssertGreaterThan(line.at(80).x, 5)
        for d in 1..<90 { XCTAssertLessThan(abs(line.points[d + 1].x - line.points[d].x), 0.6) }
    }

    func testLineEndsOnTheRoadNotAtThePin() throws {
        // The route leaves the road at 80 m and runs 30 m into a car park.
        let lot = try route([at(0, 0), at(0, 80), at(30, 80)])
        let state = try drive(lot, for: 4) { try self.view(time: $0) }
        let shown = state.points()
        XCTAssertFalse(shown.isEmpty)
        XCTAssertLessThan(try XCTUnwrap(shown.last).ahead, 46)
        XCTAssertGreaterThan(try XCTUnwrap(shown.last).ahead, 30)
        for p in shown { XCTAssertEqual(p.x, 0, accuracy: 0.4) }
    }

    func testDrivingSouthDoesNotUpsetTheLine() throws {
        let south = try route([at(0, 0), at(0, -400)])
        let line = try XCTUnwrap(drive(south, for: 4, course: 180) { try self.view(turn: sin($0 * 9) * 0.0004, time: $0) }.line)
        for d in [10.0, 30, 60] { XCTAssertEqual(line.at(d).x, 0, accuracy: 0.6) }
    }

    /// The model forgets what it is told after 6.6 seconds. Waiting at a light it has to be told again, but not in the turn.
    func testModelIsRemindedOfATurnStillAhead() throws {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 100)], "Turn left onto Main St"), ([at(0, 100), at(-200, 100)], "Arrive at the destination")], expectedTime: 60))
        func told(waiting: Double, bend: Double) -> [Double] {
            var t = GuidanceTracker(), out: [Double] = [], last = DrivingView.Hint.none, y = 0.0
            for i in 0...400 {
                let now = Double(i) / 20, speed = y < 70 ? 10.0 : now < 7 + waiting ? 0 : 3
                y += i > 0 ? speed / 20 : 0
                t.add(yawRate: speed == 3 ? bend * 3 : 0, dt: 0.05)
                t.add(pitch: 0, roll: 0, at: now)
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(0, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: speed, timestamp: Date()), age: 0, at: now)
                    if i == 0 { t.begin(turn, at: 0) }
                }
                t.advance(to: now)
                if t.hint == .turnLeft, last != .turnLeft { out.append(now) }
                last = t.hint
            }
            return out
        }
        let waits = told(waiting: 11, bend: 0)
        // Six seconds ahead at this speed, and then always before it is forgotten.
        XCTAssertEqual(try XCTUnwrap(waits.first), 4, accuracy: 0.6)
        XCTAssertGreaterThan(waits.count, 2)
        for (a, b) in zip(waits, waits.dropFirst()) { XCTAssertLessThan(b - a, 6.4); XCTAssertGreaterThan(b - a, 5) }
        // Once the wheel is turned, no more.
        XCTAssertEqual(told(waiting: 0, bend: 0.06).filter { $0 > 8 && $0 < 13 }, [])
    }

    /// A gyro that is off by two degrees a second must not turn the road away: the picture shows how fast the car really turns.
    func testPictureShowsHowFarOffTheGyroIs() throws {
        let r = try route([at(0, 0), at(0, 600)])
        for sees in [true, false] {
            var t = GuidanceTracker()
            for i in 0...400 {
                let now = Double(i) / 20
                t.add(yawRate: 0.035, dt: 0.05)
                t.add(pitch: 0, roll: 0, at: now)
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                    if i == 0 { t.begin(r, at: 0) }
                }
                t.advance(to: now)
                if sees { t.add(try view(time: now), mounting: t.mounting) }
            }
            let off = abs(Geo.wrap180(try XCTUnwrap(t.heading.heading)))
            if sees { XCTAssertLessThan(off, 1) } else { XCTAssertGreaterThan(off, 3) }
        }
    }

    /// Before a turn the route decides, not the road straight on, nor a car that takes it.
    func testRouteOutranksTheModelBeforeATurn() throws {
        // The model sees only the road straight on, right up to the junction 31 m from where the corner lies.
        let s = try corner(seconds: 3, model: 0) { _ in nil }
        let line = try XCTUnwrap(s.line), way = line.points[45] - line.points[44]
        XCTAssertLessThan(atan2(way.x, way.y), -1.2, "it is well round to the left")
        // And that whole turn is shown, clear to its end.
        XCTAssertGreaterThan(try XCTUnwrap(s.points().last { $0.seen > 0.9 }).x, -40)
        XCTAssertLessThan(try XCTUnwrap(s.points().last { $0.seen > 0.9 }).x, -6)
    }

    func testModelDrivesAndTheMapOnlyStepsInWhenItGoesElsewhere() throws {
        // A bend the map draws a little differently: the model's own path is the line, to the centimetre.
        let off = try route([at(2, 0), at(2, 45), at(12, 85), at(40, 140)])
        let line = try XCTUnwrap(drive(off, for: 4, bend: 0.008) { try self.view(turn: 0.008, time: $0) }.line)
        for d in [6.0, 12, 25] { XCTAssertEqual(line.at(d).x, (1 - cos(0.008 * d)) / 0.008, accuracy: 0.12, "at \(d) m") }
        // A left turn, but the model fancies the road to the right.
        let astray = try corner(seconds: 5, model: 1.0 / 14) { _ in nil }
        XCTAssertLessThan(try XCTUnwrap(astray.line).points.last!.x, -5, "the route goes left")
    }

    func testPlanIsHeldWhileStandingStill() throws {
        var s = LineSteadier()
        for _ in 0..<60 { s.update(straightLine(at: 0), moved: 0, turned: 0, drift: 0, dt: 0.05, still: true) }
        for i in 0..<100 { s.update(straightLine(at: i % 40 < 20 ? 2 : -1), moved: 0, turned: 0, drift: 0, dt: 0.05, still: true) }
        XCTAssertEqual(try XCTUnwrap(s.line).at(20).x, 0, accuracy: 0.15)
    }

    func testLineReachesOnlyTheNextFewSeconds() throws {
        let road = try route([at(0, 0), at(0, 900)])
        let state = try drive(road, for: 5) { try self.view(time: $0) }
        let last = try XCTUnwrap(state.points().last { $0.seen > 0.05 }).ahead
        XCTAssertGreaterThan(last, 28)
        XCTAssertLessThan(last, 40, "about three and a half seconds at 10 m/s")
        // Over a hilltop there is nothing to draw on.
        let over = try XCTUnwrap(drive(road, for: 5) { t in
            var v = try self.view(time: t)
            for l in v.lines.indices { for i in v.lines[l].indices { let d = v.lines[l][i].y; v.lines[l][i].down = 1.22 + max(0, d - 14) * 0.12 } }
            return v
        }.points().last { $0.seen > 0.05 }).ahead
        XCTAssertLessThan(over, 24)
    }

    func testTurnMovesAlongWhenThePositionIsCorrected() throws {
        // At first the car is taken to be 150 m further back than it is. The turn is really 80 m ahead.
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, -150), at(0, 80)], "Turn left onto Main St"), ([at(0, 80), at(-200, 80)], "Arrive at the destination")], expectedTime: 60))
        var t = GuidanceTracker()
        for i in 0...110 {
            let now = Double(i) / 20, y = i < 20 ? -150 : 8 * now
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 8, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(turn, at: 0) }
            }
            t.advance(to: now)
            var v = try view(speed: 8, time: now)
            v.motion.x = 8
            if i % 2 == 0 { t.add(v, mounting: t.mounting) }
        }
        // 36 m to go: the line has had half a second to glide round to the left, within what it knows of the road.
        let line = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line)
        XCTAssertLessThan(line.at(75).x, -10)
    }

    /// First nothing, then to keep to that side, and only close by to turn: told sooner, it takes the first opening it sees.
    func testModelIsToldOfATurnInTwoSteps() throws {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 160)], "Turn left onto Main St"), ([at(0, 160), at(-200, 160)], "Arrive at the destination")], expectedTime: 60))
        func hint(at time: Double) -> DrivingView.Hint {
            var t = GuidanceTracker()
            for i in 0...Int(time * 20) {
                let now = Double(i) / 20
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                    if i == 0 { t.begin(turn, at: 0) }
                }
                t.advance(to: now)
            }
            return t.hint
        }
        XCTAssertEqual(hint(at: 3), .none)
        XCTAssertEqual(hint(at: 7), .keepLeft)
        XCTAssertEqual(hint(at: 12), .turnLeft)
    }

    func testFramesArePickedTwentyTimesASecond() {
        for rate in [20.0, 24, 30, 60] {
            var pacer = FramePacer()
            let taken = (0..<Int(rate * 10)).filter { pacer.take(Double($0) / rate) }.count
            XCTAssertEqual(Double(taken), 200, accuracy: 3, "camera at \(rate)")
        }
    }

    // MARK: Junctions and traffic lights

    /// A dark housing with one lit lamp, on a grey sky. `slot` 0 is the top lamp.
    private func lamps(_ colour: (Double, Double, Double), slot: Int, housing: Bool = true) -> [Lamp] {
        // 448 frame pixels to 448 mask cells keeps the arithmetic simple.
        var mask = RoadMask(labels: [UInt8](repeating: 156, count: 448 * 448))
        for y in 98..<140 { for x in 199..<215 { mask.labels[y * 448 + x] = 10 } }
        return LampReader.read(mask, size: CGSize(width: 448, height: 448), horizon: 220) { x, y in
            let cy = 106 + Double(slot) * 13
            if hypot(Double(x) - 207, Double(y) - cy) < 4.5 { return colour }
            return housing && (199..<215).contains(x) && (98..<140).contains(y) ? (30, 32, 35) : (150, 165, 180)
        }
    }

    func testLampColours() {
        XCTAssertEqual(lamps((255, 40, 60), slot: 0).map(\.light), [.red])
        XCTAssertEqual(lamps((250, 225, 70), slot: 1).map(\.light), [.yellow])
        XCTAssertEqual(lamps((40, 230, 190), slot: 2).map(\.light), [.green])
        // Burnt out to white, only the place in the housing tells.
        XCTAssertEqual(lamps((255, 255, 255), slot: 0).map(\.light), [.red])
        XCTAssertEqual(lamps((255, 255, 255), slot: 2).map(\.light), [.green])
        // Nothing lit, a patch of sky, and an orange road work sign.
        XCTAssertEqual(lamps((40, 40, 40), slot: 1), [])
        XCTAssertEqual(lamps((170, 215, 245), slot: 2, housing: false), [])
        XCTAssertEqual(lamps((240, 110, 40), slot: 0), [])
    }

    func testTurnLaneFollowsItsOwnLight() {
        let arrow = Lamp(x: 300, y: 100, size: 10, light: .green, fill: 0.5, arrow: -1), round = Lamp(x: 500, y: 100, size: 12, light: .red, fill: 0.8)
        XCTAssertEqual(SignalTracker.choose([round, arrow], side: -1)?.light, .green)
        XCTAssertEqual(SignalTracker.choose([round, arrow], side: 0)?.light, .red)
        // The next junction's lamps are smaller and do not count.
        XCTAssertEqual(SignalTracker.choose([round, Lamp(x: 510, y: 140, size: 4, light: .green, fill: 0.8)], side: 0)?.light, .red)
    }

    func testLightNeedsASecondLookAndIsHeldWhenOutOfView() {
        var t = SignalTracker()
        let red = [Lamp(x: 500, y: 100, size: 12, light: .red, fill: 0.8)], green = [Lamp(x: 502, y: 120, size: 12, light: .green, fill: 0.8)]
        t.add(red, side: 0, focal: 900, speed: 5, at: 0)
        XCTAssertEqual(t.light, .none)
        t.add(red, side: 0, focal: 900, speed: 5, at: 0.3)
        XCTAssertEqual(t.light, .red)
        t.add(green, side: 0, focal: 900, speed: 0, at: 0.6)
        XCTAssertEqual(t.light, .red, "one look must not flip it")
        t.add(red, side: 0, focal: 900, speed: 0, at: 0.9)
        t.add([], side: 0, focal: 900, speed: 0, at: 5)
        XCTAssertEqual(t.light, .red, "still waiting under the lamps")
        // The app looks every 0.15 s. A lamp that comes back into view has to insist a little, but not for long.
        t.add(green, side: 0, focal: 900, speed: 0, at: 5.3)
        XCTAssertEqual(t.light, .red)
        for i in 1...5 { t.add(green, side: 0, focal: 900, speed: 0, at: 5.3 + Double(i) * 0.15) }
        XCTAssertEqual(t.light, .green, "green is noticed within 0.8 s")
        t.leave(at: 6.2)
        t.add(red, side: 0, focal: 900, speed: 5, at: 7)
        t.add(red, side: 0, focal: 900, speed: 5, at: 7.4)
        XCTAssertEqual(t.light, .none, "the old junction's lamps")
    }

    func testStopLineIsFoundButLaneLinesAndArrowsAreNot() throws {
        let p = GroundProjector(viewSize: CGSize(width: 1164, height: 874), focal: 910, pose: CameraPose(height: 1.22, pitch: -0.05))
        let mask = RoadMask(labels: [UInt8](repeating: RoadMask.road, count: 448 * 448))
        let path = (1..<40).map { LinePoint(x: 0, y: Double($0), z: 0, nx: 1, ny: 0, s: Double($0), ahead: Double($0)) }
        func look(_ paint: @escaping (Double, Double) -> Bool) -> (lines: [Double], faces: [Double], clear: Double) {
            StopLineReader.read(path, mask, p) { q in
                guard let d = p.groundDistance(x: q.x, y: q.y) else { return 80 }
                return paint((q.x - 582) / 910 * d, d) ? 170 : 80
            }
        }
        func find(_ paint: @escaping (Double, Double) -> Bool) -> [Double] { look(paint).lines }
        let found = find { _, d in abs(d - 12) < 0.25 }
        XCTAssertEqual(found.count, 1)
        XCTAssertEqual(try XCTUnwrap(found.first), 12, accuracy: 0.4)
        XCTAssertEqual(find { x, _ in abs(abs(x) - 1.7) < 0.08 }, [])
        XCTAssertEqual(find { x, d in abs(x) < 0.4 && abs(d - 12) < 1.5 }, [])
        // A slanted line, further away on the right: whoever faces it squarely looks a little to the left.
        let slanted = look { x, d in abs(d - 10 - 0.28 * x) < 0.25 }
        XCTAssertEqual(try XCTUnwrap(slanted.lines.first), 10, accuracy: 0.5)
        XCTAssertEqual(try XCTUnwrap(slanted.faces.first), -atan(0.28), accuracy: 0.06)
        XCTAssertEqual(try XCTUnwrap(look { _, d in abs(d - 12) < 0.25 }.faces.first), 0, accuracy: 0.04)
    }

    func testWiperDoesNotCutHoles() {
        func mask(_ c: UInt8) -> RoadMask { RoadMask(labels: (0..<448 * 448).map { $0 < 448 * 224 ? c : RoadMask.road }) }
        var keeper = MaskKeeper()
        _ = keeper.settle(mask(3)); _ = keeper.settle(mask(3))
        XCTAssertEqual(keeper.settle(mask(199)).labels[0], 3, "the car is still there behind the wiper")
        XCTAssertEqual(keeper.settle(mask(3)).labels[0], 3)
        _ = keeper.settle(mask(RoadMask.road))
        XCTAssertEqual(keeper.settle(mask(RoadMask.road)).labels[0], RoadMask.road, "a car that left is gone after two looks")
    }

    func testCrossingCarIsHiddenWhereItWillBe() {
        let n = RoadMask.side
        func mask(_ from: Int, bottom: Int = 260) -> RoadMask {
            var labels = [UInt8](repeating: RoadMask.road, count: n * n)
            for y in 200..<bottom { for x in from..<(from + 80) { labels[y * n + x] = 3 } }
            return RoadMask(labels: labels)
        }
        func car(_ m: RoadMask, _ x: Int, _ y: Int = 230) -> Bool { m.labels[y * n + x] == 3 }
        var keeper = MaskKeeper()
        _ = keeper.settle(mask(240)); _ = keeper.settle(mask(220))
        let left = keeper.settle(mask(200))
        XCTAssertTrue(car(left, 201), "a known car counts at once in its new place")
        XCTAssertTrue(car(left, 172), "and where it is heading")
        XCTAssertFalse(car(left, 160))
        XCTAssertFalse(car(left, 285), "not where it came from")
        // The same slide in the picture, but only because the car itself turned right.
        keeper = MaskKeeper()
        let turn = atan(20.0 / Double(n))
        _ = keeper.settle(mask(240), facing: 0); _ = keeper.settle(mask(220), facing: turn)
        XCTAssertFalse(car(keeper.settle(mask(200), facing: 2 * turn), 190), "a parked car is not sent off")
        // Coming closer, its wheels move down the picture.
        keeper = MaskKeeper()
        _ = keeper.settle(mask(200, bottom: 250)); _ = keeper.settle(mask(200, bottom: 254))
        XCTAssertTrue(car(keeper.settle(mask(200, bottom: 258)), 240, 262))
    }

    /// Seven seconds toward a left turn at 100 m, with a white line 14 m before it and a light over the junction.
    private func approach(light: Light, lead: Double? = nil, confirmed: Bool = true) throws -> RenderState {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 100)], "Turn left onto Main St"), ([at(0, 100), at(-200, 100)], "Arrive at the destination")], expectedTime: 60))
        var t = GuidanceTracker()
        for i in 0...140 {
            let now = Double(i) / 20
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(turn, at: 0) }
            }
            t.advance(to: now)
            var v = try view(time: now)
            if let lead { v.lead = (0, lead, 0.99) }
            t.add(v, mounting: t.mounting)
            if i % 3 == 0 {
                var r = RoadReading()
                r.time = now
                let d = 86 - 10 * now
                if d > 5, d < 30 { r.stopLines = [d] }
                r.lamps = [Lamp(x: 580, y: 100, size: 12, light: light, fill: 0.8)]
                r.sightChecked = true
                if let lead, confirmed { r.outlines = [.init(x: 0.2, distance: lead)] }
                t.add(r)
            }
        }
        return try XCTUnwrap(t.state(pose: CameraPose(height: 1.22)))
    }

    func testLineRunsThroughTheJunctionAndARedLightOnlyAddsABar() throws {
        let red = try approach(light: .red), green = try approach(light: .green)
        for s in [red, green] {
            // On past the stop line and round into the new road, whatever the light says.
            let last = try XCTUnwrap(s.points().last { $0.seen > 0.3 })
            XCTAssertGreaterThan(last.ahead, 28)
            XCTAssertLessThan(last.x, -5)
            let sign = try XCTUnwrap(s.turnSign)
            XCTAssertEqual(sign.side, -1)
            // With neither photo nor map it is stood up late, and is only just coming in.
            XCTAssertGreaterThan(sign.strength, 0.5)
        }
        XCTAssertGreaterThan(red.hold, 0.95)
        XCTAssertGreaterThan(red.bar, 0.95)
        XCTAssertGreaterThan(red.red, 0.95)
        XCTAssertEqual(try XCTUnwrap(red.stop) - (try XCTUnwrap(red.line?.along.first)), 16, accuracy: 2.5)
        XCTAssertEqual(green.hold, 0, accuracy: 0.01)
        XCTAssertEqual(green.bar, 0, accuracy: 0.01)
    }

    func testNoBarBehindAQueueingCar() throws {
        let s = try approach(light: .red, lead: 9)
        XCTAssertEqual(s.bar, 0, accuracy: 0.02)
        XCTAssertGreaterThan(s.hold, 0.95)
        XCTAssertEqual(try XCTUnwrap(s.lead).y, 9, accuracy: 1)
        // A car only the driving model believes in hides nothing.
        XCTAssertNil(try approach(light: .red, lead: 9, confirmed: false).lead)
        // The line ends at that car and does not come out again beyond it.
        XCTAssertEqual(try XCTUnwrap(s.points().last { $0.seen > 0.05 }).ahead, 9, accuracy: 2)
    }

    func testLineStaysBehindAWaitingCar() throws {
        // Creeping up to a car at a light, one lane, left turn behind it. The model steers round the car.
        let road = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 60)], "Turn left onto Main St"), ([at(0, 60), at(-200, 60)], "Arrive at the destination")], expectedTime: 60))
        for going in [false, true] {
            var t = GuidanceTracker(), worst = 0.0, side = 0.0
            for i in 0...160 {
                let now = Double(i) / 20, gone = 2 * now, gap = 28 - gone
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(0, gone), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 2, timestamp: Date()), age: 0, at: now)
                    if i == 0 { t.begin(road, at: 0) }
                }
                t.advance(to: now)
                var v = try view(turn: 0.12, speed: 2, time: now)
                // The second time round the driver is already past it: then the car is off to the left.
                let x = going && now > 5 ? -2.4 : 0.2
                v.lead = (x, gap, 0.99)
                v.motion.x = 2
                t.add(v, mounting: t.mounting)
                if i % 3 == 0 {
                    var r = RoadReading()
                    r.time = now
                    r.sightChecked = true
                    r.outlines = [.init(x: x, distance: gap)]
                    t.add(r)
                }
                guard now > 7, let line = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))).line else { continue }
                worst = max(worst, abs(line.at(gap - 1).x))
                side = line.at(8).x
            }
            if going { XCTAssertGreaterThan(side, 0.8, "past the car, the model's way counts again") }
            else { XCTAssertLessThan(worst, 0.8, "straight up to the car, not round it") }
        }
    }

    /// A left turn at 40 m with a car ahead that is at `lead(t)` after t seconds. Gives the last picture.
    private func corner(seconds: Double, model turn: Double, lead: (Double) -> SIMD2<Double>?, cut: ((Double) -> Double?)? = nil) throws -> RenderState {
        let road = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 40)], "Turn left onto Main St"), ([at(0, 40), at(-200, 40)], "Arrive at the destination")], expectedTime: 60))
        var t = GuidanceTracker()
        for i in 0...Int(seconds * 20) {
            let now = Double(i) / 20, gone = 6 * now
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, gone), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 6, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(road, at: 0) }
            }
            t.advance(to: now)
            var v = try view(turn: turn, speed: 6, time: now)
            v.motion.x = 6
            if let l = lead(now) { v.lead = (l.x, l.y - gone, 0.99) }
            if i % 2 == 0 { t.add(v, mounting: t.mounting) }
            if i % 3 == 0 {
                var r = RoadReading()
                r.time = now
                r.sightChecked = true
                r.cutAt = cut?(now).map { t.driven + $0 }
                r.carAt = r.cutAt
                if let l = lead(now) {
                    // What is seen is its rear, a little nearer than its middle.
                    let p = SIMD2(l.x, l.y - gone), rear = p * (1 - Leader.tail / simd_length(p))
                    if rear.y > 2 { r.outlines = [.init(x: rear.x, distance: rear.y)] }
                }
                t.add(r)
            }
        }
        return try XCTUnwrap(t.state(pose: CameraPose(height: 1.22)))
    }

    /// Drives up the road and round the corner, on a circle of 9 m, at 6 m/s, `ahead` metres in front of the car.
    private func turningCar(_ t: Double, ahead: Double, side: Double = -1) -> SIMD2<Double> {
        let s = 6 * t + ahead - 31, r = 9.0
        if s < 0 { return [0, 31 + s] }
        if s < r * .pi / 2 { return [side * (r - r * cos(s / r)), 31 + r * sin(s / r)] }
        return [side * (r + s - r * .pi / 2), 40]
    }

    func testLineFollowsACarThatTakesOurTurn() throws {
        // The driving model sees no turn yet, but the car ahead is half way round it.
        let time = 4.2, alone = try corner(seconds: time, model: 0) { _ in nil }, led = try corner(seconds: time, model: 0) { self.turningCar($0, ahead: 14) }
        let end = turningCar(time, ahead: 14) - SIMD2(0, 6 * time)
        for t in [3.6, 4.2] {
            let e = turningCar(t, ahead: 14) - SIMD2(0, 6 * t)
            func off(_ s: RenderState) throws -> Double { try XCTUnwrap(s.line).points.map { simd_length($0 - e) }.min()! }
            let with = try off(corner(seconds: t, model: 0) { self.turningCar($0, ahead: 14) }), without = try off(corner(seconds: t, model: 0) { _ in nil })
            XCTAssertLessThan(with, max(0.7, without * 0.85), "at \(t) s")
        }
        func gap(_ s: RenderState) throws -> Double { let l = try XCTUnwrap(s.line); return l.points.map { simd_length($0 - end) }.min()! }
        XCTAssertLessThan(try gap(led), 1.6, "beside its middle, but behind that car")
        XCTAssertLessThan(try gap(led), try gap(alone) + 0.05)
        // It ends behind that car, and nothing is drawn beyond.
        let last = try XCTUnwrap(led.points().last { $0.seen > 0.05 })
        XCTAssertLessThan(last.ahead, simd_length(end) + 1.5)
        // One that turns off the other way is not followed.
        let other = try corner(seconds: time, model: 0) { self.turningCar($0, ahead: 14, side: 1) }
        XCTAssertLessThan(try XCTUnwrap(other.line).at(10).x, 1)
    }

    func testLineIsOnePieceUpToTheFirstThingInTheWay() throws {
        let s = try corner(seconds: 3, model: 0, lead: { _ in nil }, cut: { _ in 12 })
        let shown = s.points().filter { $0.seen > 0 }
        // A little short of it, so that nothing of the line has to be cut off.
        XCTAssertEqual(try XCTUnwrap(shown.last).ahead, 11, accuracy: 1.5)
        XCTAssertEqual(shown.count, Int(try XCTUnwrap(shown.last).ahead), "no holes")
        XCTAssertGreaterThan(try XCTUnwrap(corner(seconds: 3, model: 0, lead: { _ in nil }).points().last { $0.seen > 0.05 }).ahead, 22)
    }

    func testCutIsWhereAnOutlineBegins() {
        let n = RoadMask.side, p = GroundProjector(viewSize: CGSize(width: 1164, height: 874), focal: 910, pose: CameraPose(height: 1.22))
        let path = (1..<60).map { LinePoint(x: 0, y: Double($0), z: 0, nx: 1, ny: 0, s: 100 + Double($0), ahead: Double($0)) }
        func cover(_ at: ClosedRange<Double>, channel: Int) -> [UInt8] {
            var out = [UInt8](repeating: 0, count: n * n * 4)
            let top = Int(p.project(right: 0, forward: at.upperBound)!.y / 874 * Double(n)), foot = Int(p.project(right: 0, forward: at.lowerBound)!.y / 874 * Double(n))
            for y in top...foot { for x in 200..<250 { out[(y * n + x) * 4 + channel] = 255; if channel == 0 { out[(y * n + x) * 4 + 1] = UInt8(at.lowerBound / 200 * 255) } } }
            return out
        }
        XCTAssertNil(RoadReader.cut(of: path, [UInt8](repeating: 0, count: n * n * 4), p))
        XCTAssertEqual(RoadReader.cut(of: path, cover(14...50, channel: 0), p) ?? 0, 114, accuracy: 1.5)
        XCTAssertEqual(RoadReader.cut(of: path, cover(14...30, channel: 2), p) ?? 0, 114, accuracy: 1.5)
        XCTAssertNil(RoadReader.cut(of: path, cover(14...16, channel: 2), p), "a mere pole")
    }

    func testEndOfTheLineGlides() throws {
        var t = GuidanceTracker()
        let road = try route([at(0, 0), at(0, 900)])
        var ends: [Double] = []
        for i in 0...400 {
            let now = Double(i) / 20
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 20 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 20, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(road, at: 0) }
            }
            t.advance(to: now)
            t.add(try view(speed: 20, time: now), mounting: t.mounting)
            if i % 4 == 0 {
                var r = RoadReading()
                r.time = now
                r.sightChecked = true
                // Every other second one look claims the road ends 25 m ahead.
                if i % 40 == 0 { r.sightEnd = t.driven + 25 }
                t.add(r)
            }
            let s = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22)))
            if now > 8 { ends.append(s.sight - t.driven) }
        }
        XCTAssertGreaterThan(try XCTUnwrap(ends.min()), 60, "a single odd look must not pull the line in, nor must driving fast")
        for (a, b) in zip(ends, ends.dropFirst()) { XCTAssertLessThan(abs(b - a), 1.4) }
    }

    func testRedBesideAGreenArrowDoesNotTakeOver() {
        var t = SignalTracker()
        let arrow = Lamp(x: 300, y: 100, size: 10, light: .green, fill: 0.5, arrow: -1), through = Lamp(x: 520, y: 100, size: 14, light: .red, fill: 0.8)
        t.add([arrow, through], side: -1, focal: 900, speed: 3, at: 0)
        t.add([arrow, through], side: -1, focal: 900, speed: 3, at: 0.3)
        XCTAssertEqual(t.light, .green)
        // The arrow is missed for a few looks while the car swings left and the lamps slide right.
        for i in 1...6 {
            let swing = Double(i) * 0.05
            var red = through
            red.x += swing * 900
            t.add([red], side: -1, focal: 900, speed: 3, facing: -swing, at: 0.3 + Double(i) * 0.3)
            XCTAssertEqual(t.light, .green)
        }
        // The arrow itself turning red does count.
        var own = arrow
        own.light = .red
        t.add([own, through], side: -1, focal: 900, speed: 3, at: 2.25)
        XCTAssertEqual(t.light, .green, "one look must not flip it")
        for i in 1...5 { t.add([own, through], side: -1, focal: 900, speed: 3, at: 2.25 + Double(i) * 0.15) }
        XCTAssertEqual(t.light, .red, "red is noticed within 0.8 s")
    }

    func testRoadTakenForHoodIsForgotten() {
        func mask(hoodFrom row: Int) -> RoadMask {
            RoadMask(labels: (0..<448 * 448).map { $0 / 448 >= row ? 3 : RoadMask.road })
        }
        var hood = HoodLine()
        let real = mask(hoodFrom: 420), wrong = mask(hoodFrom: 300)
        for i in 0..<60 { hood.add(i % 5 < 2 ? wrong : real) }
        XCTAssertEqual(hood.top(224), 420)
    }

    func testTurnSignHangsStillWhileTheCarDrivesUpAndTurns() throws {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 100)], "Turn left onto Main St"), ([at(0, 100), at(-200, 100)], "Arrive at the destination")], expectedTime: 60))
        var t = GuidanceTracker()
        var x = 0.0, y = 0.0, a = 0.0, fixed: SIMD2<Double>?, face = 0.0, seen = 0, last = 0.0
        for i in 0...230 {
            let now = Double(i) / 20
            // Straight on for 86 m, then a left turn of 12 m radius.
            let bend = y > 86 && a > -.pi / 2 ? -1.0 / 12 : 0
            if i > 0 { a += bend * 0.5; x += 0.5 * sin(a); y += 0.5 * cos(a) }
            t.add(yawRate: i > 0 ? -bend * 10 : 0, dt: 0.05)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(x, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: Geo.wrap360(a * 180 / .pi), speed: 10, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(turn, at: 0) }
            }
            t.advance(to: now)
            t.add(try view(turn: bend, time: now), mounting: t.mounting)
            guard t.signIsFixed, let s = t.state(pose: CameraPose(height: 1.22))?.turnSign else { continue }
            let place = SIMD2(x + s.x * cos(a) + s.y * sin(a), y - s.x * sin(a) + s.y * cos(a)), way = s.face + a
            if let fixed {
                XCTAssertLessThan(simd_length(place - fixed), 1.6, "at \(now) s")
                XCTAssertEqual(way, face, accuracy: 0.05)
            } else { fixed = place; face = way }
            seen += 1
            last = a
        }
        XCTAssertGreaterThan(seen, 40)
        XCTAssertLessThan(last, -0.4, "still in view when the turn is well under way")
    }

    func testBothModelsAnswersAreReadFromTheirOwnPlaces() throws {
        for (layout, spread) in [(DrivingView.Layout.small, 5), (.big, 1)] {
            var o = [Float](repeating: 0, count: layout.count)
            // The third guess is the one the small model believes in.
            let guess = layout.plan + (spread > 1 ? 2 * 991 : 0)
            if spread > 1 { o[guess + 990] = 9 }
            for i in 0..<33 { o[guess + i * 15] = Float(i) * 3; o[guess + i * 15 + 1] = 0.5; o[guess + 495 + i * 15 + 1] = -2 }
            for i in 0..<33 { o[layout.lines + 66 + i * 2] = -1.8; o[layout.lines + 132 + i * 2] = 1.7; o[layout.edges + 66 + i * 2] = 5 }
            o[layout.chances + 3] = 6
            o[layout.pose] = 12; o[layout.pose + 5] = 0.1; o[layout.road + 2] = 1.25
            o[layout.lead] = 30; o[layout.lead + 1] = -0.4; o[layout.leadChance] = 5
            let v = try XCTUnwrap(o.withUnsafeBufferPointer { DrivingView($0, layout: layout, time: 1) })
            XCTAssertEqual(v.path[10].y, 30, accuracy: 0.001)
            XCTAssertEqual(v.path[10].x, 0.5, accuracy: 0.001)
            XCTAssertEqual(v.doubt[4], exp(-2), accuracy: 0.001)
            XCTAssertEqual(v.lines[1][5].x, -1.8, accuracy: 0.001)
            XCTAssertEqual(v.lines[2][5].x, 1.7, accuracy: 0.001)
            XCTAssertEqual(v.edges[1][5].x, 5, accuracy: 0.001)
            XCTAssertGreaterThan(v.lineChance[1], 0.99)
            XCTAssertEqual(v.motion.x, 12, accuracy: 0.001)
            XCTAssertEqual(v.spin.z, 0.1, accuracy: 0.001)
            XCTAssertEqual(v.cameraHeight, 1.25, accuracy: 0.001)
            XCTAssertEqual(v.lead.y, 30, accuracy: 0.001)
            XCTAssertEqual(v.lead.x, -0.4, accuracy: 0.001)
            XCTAssertGreaterThan(v.lead.chance, 0.99)
            XCTAssertNil(v.halt)
        }
    }

    func testMergedOutlinesOverTheRoadAheadHideNothing() throws {
        let p = GroundProjector(viewSize: CGSize(width: 1164, height: 874), focal: 910, pose: CameraPose(height: 1.22, pitch: 0))
        // Glare: everything in front of the car is taken for something else. A pole stands to the right.
        var mask = RoadMask(labels: [UInt8](repeating: RoadMask.road, count: 448 * 448))
        for y in 200..<400 { for x in 60..<390 { mask.labels[y * 448 + x] = 5 } }
        for y in 100..<300 { for x in 420..<426 { mask.labels[y * 448 + x] = 5 } }
        let cover = RoadReader.cover(mask, p)
        XCTAssertEqual(cover[(330 * 448 + 224) * 4 + 2], 0)
        XCTAssertEqual(cover[(250 * 448 + 423) * 4 + 2], 255)
    }

    func testCornersAreNotCutHoweverOftenTheLineIsDrawn() {
        // A tight bend that stays where it is while the car stands still.
        var bend = RoadLine(points: [], along: [])
        for i in 0..<60 { let d = Double(i), a = min(d / 9, .pi / 2); bend.points.append(d < 14.1 ? SIMD2(9 - 9 * cos(a), 9 * sin(a)) : SIMD2(9 + d - 14.1, 9)); bend.along.append(d) }
        var slow = LineSteadier(), fast = LineSteadier()
        for _ in 0..<40 { slow.update(bend, moved: 0, turned: 0, drift: 0, dt: 0.05) }
        for _ in 0..<600 { fast.update(bend, moved: 0, turned: 0, drift: 0, dt: 1.0 / 60) }
        for d in [5.0, 9, 14] {
            XCTAssertLessThan(simd_length(slow.line!.at(d) - bend.at(d)), 0.12)
            XCTAssertLessThan(simd_length(fast.line!.at(d) - bend.at(d)), 0.12)
        }
    }

    func testLineIsThereBeforeTheCarHasMoved() throws {
        let road = try route([at(0, 0), at(200, 0)])
        var t = GuidanceTracker()
        _ = t.add(CLLocation(coordinate: at(0, 0), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: -1, speed: 0, timestamp: Date()), age: 0, at: 0)
        t.begin(road, at: 0)
        for i in 1...60 { t.advance(to: Double(i) / 20); if i % 2 == 0 { t.add(try view(speed: 6, time: Double(i) / 20), mounting: t.mounting) } }
        XCTAssertGreaterThan(try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))).points().count, 10)
    }

    // MARK: The view from above

    /// The same wobble in every run.
    private struct Dice: RandomNumberGenerator {
        var state: UInt64 = 7
        mutating func next() -> UInt64 { state = state &* 6364136223846793005 &+ 1442695040888963407; return state ^ (state >> 31) }
    }

    private func turn(_ at: Double, _ side: Int, sharp: Bool = true) -> TurnPreview.Turn { .init(at: at, end: at + 8, side: side, sharp: sharp) }

    /// Drives along at the given speeds, twenty looks a second. Returns when the panel came and went, and at which side.
    private func watch(_ p: inout TurnPreview, from start: Double, seconds: Double, speed: (Double) -> Double, noise: Double = 0,
                       ready: @escaping (Double) -> Bool = { _ in true }, each: (Double, Double, TurnPreview) -> Void = { _, _, _ in }) -> [(time: Double, along: Double, side: Int)] {
        var along = start, changes: [(time: Double, along: Double, side: Int)] = [], was = p.isShown, dice = Dice()
        for i in 0..<Int(seconds * 20) {
            let now = Double(i) / 20, v = speed(along)
            along += v / 20
            let heard = along + (noise > 0 ? Double.random(in: -noise...noise, using: &dice) : 0)
            p.update(time: now, along: heard, speed: v, offBy: noise > 0 ? Double.random(in: 0...6, using: &dice) : 0, onRoute: true) { _ in ready(now) }
            if p.isShown != was { was = p.isShown; changes.append((now, along, was ? p.side : 0)) }
            each(now, along, p)
        }
        return changes
    }

    func testViewFromAboveComesInTimeAtAnySpeed() {
        for speed in [5.0, 13, 30] {
            var p = TurnPreview()
            p.begin([turn(1000, -1)])
            let seen = watch(&p, from: 0, seconds: 1200 / speed, speed: { _ in speed })
            XCTAssertEqual(seen.count, 2, "in once, out once")
            XCTAssertGreaterThan(1000 - seen[0].along, 145)
            XCTAssertGreaterThan((1000 - seen[0].along) / speed, 10)
            XCTAssertLessThan(1000 - seen[0].along, max(160, speed * 12))
            XCTAssertEqual(seen[0].side, 1, "a left turn is shown on the right, where the line does not go")
            XCTAssertGreaterThan(seen[1].along, 1008, "it stays through the turn")
            XCTAssertLessThan(seen[1].along, 1008 + 20 + speed * 2.5)
        }
    }

    func testViewFromAboveDoesNotFlicker() {
        for stop in [851.0, 870, 990] {
            var p = TurnPreview(), waited = 0.0
            p.begin([turn(1000, 1)])
            // Slows down to a light, waits half a minute with GPS wandering about, and drives on.
            let seen = watch(&p, from: 700, seconds: 100, speed: { s in
                if s > stop, waited < 30 { waited += 0.05; return 0 }
                return s > stop - 40 && s < stop ? 4 : 12
            }, noise: 5)
            XCTAssertEqual(seen.count, 2, "stopping at \(stop)")
        }
    }

    func testTurnsInARowShareOnePanel() {
        var p = TurnPreview()
        p.begin([turn(500, -1), turn(700, -1)])
        XCTAssertEqual(watch(&p, from: 0, seconds: 90, speed: { _ in 12 }).map(\.side), [1, 0], "same side: it stays")
        p = TurnPreview()
        p.begin([turn(500, -1), turn(700, 1)])
        let seen = watch(&p, from: 0, seconds: 90, speed: { _ in 12 })
        XCTAssertEqual(seen.map(\.side), [1, 0, -1, 0], "it changes sides for the second")
        XCTAssertGreaterThan(seen[2].time - seen[1].time, 0.5, "and is gone from one before it comes in at the other")
        p = TurnPreview()
        p.begin([turn(500, -1), turn(540, 1)])
        var tips: [Double] = []
        XCTAssertEqual(watch(&p, from: 0, seconds: 90, speed: { _ in 8 }) { _, s, p in if p.isShown, s < 480 { tips.append(p.tip) } }.map(\.side), [1, 0], "a quick left and right is one thing")
        XCTAssertEqual(tips.min() ?? 0, 566, accuracy: 0.01, "the arrow comes after the second turn")
    }

    func testCarAndWayOutStayInView() {
        var p = TurnPreview(), last = Double.infinity
        p.begin([turn(1000, 1)])
        _ = watch(&p, from: 700, seconds: 40, speed: { $0 > 940 ? 6 : 16 }) { _, s, p in
            guard p.isShown, s < 1000 else { return }
            XCTAssertGreaterThanOrEqual(p.reach, 1008 + 18 - s)
            XCTAssertLessThanOrEqual(p.reach, last + 0.001, "it only ever closes in")
            XCTAssertGreaterThan(p.reach, 50)
            last = p.reach
        }
        XCTAssertEqual(last, 58, accuracy: 1)
    }

    func testViewFromAboveWaitsForItsPictureButNotForLong() {
        for (loaded, expected) in [(0.0, 0.0), (1.5, 1.5), (99, TurnPreview.patience)] {
            var p = TurnPreview()
            p.begin([turn(1000, 1)])
            let seen = watch(&p, from: 900, seconds: 6, speed: { _ in 10 }, ready: { $0 >= loaded })
            XCTAssertEqual(seen.first?.time ?? -1, expected, accuracy: 0.11)
        }
    }

    func testViewFromAboveLeavesWhenTheCarIsLostAndTakesUpANewRoute() {
        var p = TurnPreview()
        p.begin([turn(1000, 1)])
        _ = watch(&p, from: 900, seconds: 2, speed: { _ in 10 })
        XCTAssertTrue(p.isShown)
        func lost(_ t: Double) { p.update(time: t, along: 920, speed: 10, offBy: 0, onRoute: false) { _ in true } }
        for i in 0..<40 { lost(2 + Double(i) / 20) }
        XCTAssertTrue(p.isShown, "a moment off the route is no reason to go")
        var other = p
        other.begin([turn(80, -1)])
        other.update(time: 4.1, along: 5, speed: 10, offBy: 0, onRoute: true) { _ in true }
        XCTAssertTrue(other.isShown)
        XCTAssertEqual(other.turn?.at, 80)
        for i in 0..<60 { lost(4 + Double(i) / 20) }
        XCTAssertFalse(p.isShown)
    }

    func testOnCarPlayThePanelGivesWayToTheLine() {
        var p = TurnPreview()
        p.onlySide = 1
        p.begin([turn(500, 1), turn(2000, -1)])
        let seen = watch(&p, from: 0, seconds: 220, speed: { _ in 10 })
        XCTAssertEqual(seen.map(\.side), [1, 0, 1, 0])
        XCTAssertLessThan(seen[1].along, 495, "a right turn runs behind it")
        XCTAssertGreaterThan(seen[3].along, 2008)
    }

    func testOnlyRealDecisionsAreShownFromAbove() throws {
        let far = [at(0, 0), at(0, 400), at(20, 800), at(60, 1200), at(60, 1600), at(500, 1600)]
        let route = try XCTUnwrap(ActiveRoute(steps: [
            ([far[0], far[1]], "Continue onto Main St"),
            ([far[1], far[2]], "Take exit 12 toward Airport"),
            ([far[2], far[3]], "Merge onto US-101"),
            ([far[3], far[4]], "Turn right onto Oak St"),
            ([far[4], far[5]], "Arrive at the destination"),
        ], expectedTime: 100))
        let found = TurnPreview.turns(on: route)
        XCTAssertEqual(found.map { ($0.at / 100).rounded() }, [8, 16])
        XCTAssertEqual(found.map(\.side), [1, 1])
        XCTAssertEqual(found.map(\.sharp), [false, true])
        XCTAssertGreaterThan(found[1].end, found[1].at)
    }

    func testYellowLineShowsWhichSideOfTheRoadIsOurs() throws {
        var dice = Dice()
        func road(_ line: Double?, wide: Double = 0.2) -> [[Double]] {
            (0..<180).map { _ in CentreLine.offsets.map { x in
                Double.random(in: 0...10, using: &dice) + (line.map { abs(x - $0) < wide } ?? false ? 25 : 0)
            } }
        }
        XCTAssertEqual(try XCTUnwrap(CentreLine.find(road(1.2))), 1.2, accuracy: 0.2)
        XCTAssertEqual(CentreLine.shift(1.2), 3.05, accuracy: 0.001)
        XCTAssertEqual(CentreLine.shift(-4), 0, "well to the right of it already")
        XCTAssertNil(CentreLine.find(road(nil)), "no line, no guess")
        XCTAssertNil(CentreLine.find(road(1, wide: 2)), "a yellow field is not a line")
        XCTAssertNil(CentreLine.find([]))
        XCTAssertEqual(CentreLine.shift(nil), 0)
    }

    // MARK: U-turns

    func testUTurnIsSeenWhicheverWayTheMapDrawsIt() throws {
        func corner(_ back: [CLLocationCoordinate2D], words: String = "Make a U-turn") throws -> (RouteCorner, Maneuver) {
            let r = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 100)], words), ([at(0, 100)] + back, "Arrive at the destination")], expectedTime: 60))
            let m = try XCTUnwrap(r.maneuvers.first)
            return (try XCTUnwrap(RouteCorner(r.path, at: m.along, side: m.kind.told)), m)
        }
        // Round a median to the left, round one to the right, and one road drawn as a line folded back on itself.
        let left = try corner([at(-14, 100), at(-14, 0)]), right = try corner([at(14, 100), at(14, 0)]), fold = try corner([at(0, 0)])
        XCTAssertEqual(left.0.angle, -180, accuracy: 4)
        XCTAssertEqual(right.0.angle, 180, accuracy: 4)
        XCTAssertEqual(fold.0.angle, -180, accuracy: 4, "toward the oncoming side")
        for c in [left.0, right.0, fold.0] { XCTAssertTrue(c.around && c.hairpin) }
        XCTAssertEqual(left.1.sign.name, "arrow.uturn.down")
        XCTAssertFalse(left.1.sign.mirrored)
        XCTAssertTrue(right.1.sign.mirrored)
        // Half way round and just before it, what is left keeps its side.
        XCTAssertEqual(left.0.left(from: 0), -180, accuracy: 4)
        XCTAssertEqual(left.0.left(from: 3), -183, accuracy: 4)
        XCTAssertEqual(left.0.left(from: 270), -90, accuracy: 4)
        // An ordinary left stays one, and a hairpin onto a ramp gets the bent arrow though the words say left.
        let plain = try corner([at(-100, 100)], words: "Turn left onto Main St")
        XCTAssertFalse(plain.0.around || plain.0.hairpin)
        XCTAssertEqual(plain.1.sign.name, "arrow.turn.up.left")
        let ramp = try corner([at(-60, 40)], words: "Take a sharp left turn")
        XCTAssertFalse(ramp.0.around)
        XCTAssertEqual(ramp.1.sign.name, "arrow.uturn.down")
    }

    func testUTurnIsOneCircleACarCanDrive() throws {
        for (off, radius) in [(-14.0, 7.0), (-6, TurnCurve.tightest), (16, 8)] {
            let c = try XCTUnwrap(TurnCurve(around: [off, 0], way: [0, -1], ray: [0, 1], left: off < 0 ? -.pi : .pi, until: 10))
            let p = c.points(step: 0.5)
            XCTAssertEqual(p.map(\.y).max()!, 10 + radius, accuracy: 0.05)
            XCTAssertEqual(abs(p.last!.x), 2 * radius, accuracy: 0.15)
            XCTAssertEqual(p.last!.y, 10, accuracy: 0.5)
            for (a, b) in zip(p, p.dropFirst()) { XCTAssertEqual(simd_length(b - a), 0.5, accuracy: 0.02) }
        }
    }

    func testWayBackIsNotTakenForTheWayThere() throws {
        // One road, there and back. Driving out, the car must not be placed on the return.
        let path = try XCTUnwrap(RoutePath([at(0, 0), at(0, 200), at(0.5, 200), at(0.5, 0)]))
        XCTAssertEqual(try XCTUnwrap(path.nearest(to: at(0.6, 80), heading: 0)).along, 80, accuracy: 1)
        XCTAssertEqual(try XCTUnwrap(path.nearest(to: at(0, 80), heading: 180)).along, 320.5, accuracy: 1)
    }

    func testLineGoesRoundInAUTurn() throws {
        let road = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 60)], "Make a U-turn"), ([at(0, 60), at(-13, 60), at(-13, -60)], "Arrive at the destination")], expectedTime: 60))
        let state = try drive(road, for: 4) { try self.view(time: $0) }   // 20 m before it, the model sees a straight road
        let line = try XCTUnwrap(state.line), top = line.points.max { $0.y < $1.y }!
        XCTAssertEqual(top.y, 21.5, accuracy: 4)
        XCTAssertLessThan(line.points[45].x, -9, "over on the other side")
        XCTAssertLessThan(line.points[45].y, line.points[30].y, "and on the way back")
        XCTAssertTrue(try XCTUnwrap(state.turnSign).bent)
    }

    // MARK: Levelling and the car ahead

    /// In a long turn gravity seems to lean over. The road in the picture shows that the car does not.
    func testLeanComesFromTheRoadNotFromThePullInTurns() {
        var lean = RoadRoll()
        let real = 0.02, pulled = -0.12
        lean.gravity(real, still: true, dt: 0.02)
        for k in 0..<600 {
            for _ in 0..<5 { lean.gravity(pulled, still: false, dt: 0.02) }
            lean.see(slope: (lean.value - real) * (k % 2 == 0 ? 0.3 : 0.55), used: lean.value, weight: 1)
        }
        XCTAssertEqual(lean.value, real, accuracy: 0.01)
        // Put into its holder anew while standing: then gravity is right.
        for _ in 0..<300 { lean.gravity(0.3, still: true, dt: 0.02) }
        XCTAssertEqual(lean.value, 0.3, accuracy: 0.01)
    }

    func testCarAheadIsFollowedByItsOutline() throws {
        let way = (0..<60).map { SIMD2(0.0, Double($0)) }
        // The driving model alone does not make a car.
        var ghost = Leader()
        for k in 0..<20 { ghost.look([], from: .zero, along: way, hint: [0, 15], time: Double(k) * 0.15) }
        XCTAssertFalse(ghost.isSeen(at: 2.85))
        // A real one drives off to the right, while the model goes on placing it straight ahead.
        var l = Leader(), t = 0.0
        for k in 0..<30 {
            t = Double(k) * 0.15
            l.look([[Double(k) * 0.25, 12 + Double(k) * 0.6], [-6, 20]], from: .zero, along: way, hint: [0, 13 + Double(k) * 0.6], time: t)
        }
        XCTAssertTrue(l.isSeen(at: t))
        XCTAssertEqual(l.now(at: t).x, 29 * 0.25, accuracy: 0.6)
        XCTAssertEqual(try XCTUnwrap(l.heading), atan2(0.25, 0.6), accuracy: 0.12)
        // One that pulls in between becomes the car ahead.
        for k in 0..<6 { l.look([[0.2, 8], [8, 31]], from: .zero, along: way, hint: nil, time: t + 0.15 * Double(k + 1)) }
        XCTAssertLessThan(l.now(at: t + 0.9).y, 9)
    }

    /// Two cars that overlap in the picture are one patch, but they stand at different distances.
    func testOverlappingCarsAreToldApart() throws {
        let n = RoadMask.side, size = CGSize(width: 1164, height: 874)
        let p = GroundProjector(viewSize: size, focal: 910, pose: CameraPose(height: 1.22, pitch: -0.03))
        var labels = [UInt8](repeating: RoadMask.road, count: n * n)
        for (x, y) in [(2.2, 22.0), (0.2, 12.0)] {
            let a = try XCTUnwrap(p.project(right: x - 0.9, forward: y)), b = try XCTUnwrap(p.project(right: x + 0.9, forward: y, up: 1.5))
            for r in Int(b.y / size.height * Double(n))..<Int(a.y / size.height * Double(n)) {
                for c in Int(a.x / size.width * Double(n))...Int(b.x / size.width * Double(n)) { labels[r * n + c] = 3 }
            }
        }
        let cars = RoadReader.outlines(RoadMask(labels: labels), p, hood: HoodLine()).sorted { $0.distance < $1.distance }
        XCTAssertEqual(cars.count, 2)
        XCTAssertEqual(cars[0].x, 0.2, accuracy: 0.15)
        XCTAssertEqual(cars[0].distance, 12, accuracy: 0.6)
        XCTAssertEqual(cars[1].distance, 22, accuracy: 1.5)
    }

    /// Whatever the way does and however the car rocks, the line begins at one place in the picture, clear of the hood.
    func testLineBeginsAtOnePlaceOnTheRoad() throws {
        let size = CGSize(width: 1300, height: 600), f = 1016.0, start = SIMD2(0.01, 0.25)
        for (bend, pitch, roll) in [(0.0, -0.03, 0.0), (0.09, -0.05, 0.02), (-0.09, -0.01, -0.03)] {
            let p = GroundProjector(viewSize: size, focal: f, pose: CameraPose(height: 1.22, pitch: pitch, roll: roll))
            let way = (1...30).map { i -> LinePoint in
                let d = Double(i), a = bend * d
                return LinePoint(x: bend == 0 ? 0 : (1 - cos(a)) / bend, y: bend == 0 ? d : sin(a) / bend, z: 0, nx: cos(a), ny: -sin(a), s: d, ahead: d)
            }
            let laid = RoadScene.laid(way, from: start, p), first = laid[0], at = try XCTUnwrap(p.project(right: first.x, forward: first.y))
            XCTAssertEqual(Double(at.x), 650 + f * start.x, accuracy: 0.5)
            XCTAssertEqual(Double(at.y), 300 + f * start.y - 600 * RoadScene.gap, accuracy: 0.5)
            // Further on it is the way itself.
            let far = try XCTUnwrap(laid.first { $0.ahead >= first.ahead + RoadScene.join })
            XCTAssertLessThan(simd_length(far.place - way[Int(far.ahead.rounded()) - 1].place), 0.01)
        }
    }

    /// A look that differs moves the line without a jolt: neither its place nor its speed over the ground changes at once.
    func testLineGlidesToANewLook() {
        func straight(_ x: Double) -> RoadLine { RoadLine(points: (0..<60).map { [x * min(1, Double($0) / 10), Double($0)] }, along: (0..<60).map(Double.init)) }
        var s = LineSteadier(), was = 0.0, speed = 0.0, jolt = 0.0
        s.update(straight(0), moved: 0, turned: 0, drift: 0, dt: 0.05)
        for k in 0..<60 {
            s.update(straight(k % 2 == 0 ? 1.1 : 0.9), moved: 0, turned: 0, drift: 0, dt: 0.05)
            let x = s.line!.at(20).x
            jolt = max(jolt, abs(x - was - speed)); speed = x - was; was = x
        }
        // Straight there it would be a whole metre.
        XCTAssertLessThan(jolt, 0.13)
        XCTAssertEqual(was, 1, accuracy: 0.06)
    }

    /// Gyro readings that come now just before and now just after the picture must not make the line tremble in a turn.
    func testLateGyroReadingsDoNotShakeTheLine() throws {
        let r = try route([at(0, 0), at(0, 300)])
        var tracker = GuidanceTracker(), a = 0.0, m = 0, was: Double?, speed: Double?, jolt = 0.0
        tracker.add(pitch: 0, roll: 0, at: 0)
        for i in 0...80 {
            let t = Double(i) / 20
            // Every other reading is stamped a hair later than the picture and so has to wait for the next one.
            while Double(m) / 20 + (m % 2 == 1 ? 0.001 : -0.001) <= t {
                tracker.add(yawRate: -0.4, dt: 0.05); tracker.add(pitch: 0, roll: 0, at: Double(m) / 20 + (m % 2 == 1 ? 0.001 : -0.001)); m += 1
            }
            a = 0.4 * t
            if i % 20 == 0 {
                _ = tracker.add(CLLocation(coordinate: at(0, Double(i) / 4), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: Geo.wrap360(a * 180 / .pi), speed: 5, timestamp: Date()), age: 0, at: t)
                if i == 0 { tracker.begin(r, at: 0) }
            }
            tracker.advance(to: t)
            let way = tracker.facing
            if let was, i > 40 { if let speed { jolt = max(jolt, abs(way - was - speed)) }; speed = way - was }
            was = way
        }
        XCTAssertLessThan(jolt, 0.002)
    }

    /// Dark road that runs together with the hood is no car, however often it is taken for one. A truck in front is.
    func testRoadTakenForTheHoodHidesNothing() {
        let n = RoadMask.side, good = RoadMask(labels: (0..<n * n).map { $0 / n < n / 2 ? 2 : $0 / n > n * 3 / 4 ? 3 : RoadMask.road })
        let failed = RoadMask(labels: (0..<n * n).map { $0 / n < n / 2 ? 2 : 3 })
        let truck = RoadMask(labels: (0..<n * n).map { $0 / n < n / 3 ? 2 : $0 / n > n * 3 / 4 || $0 / n < n * 11 / 16 ? 3 : RoadMask.road })
        XCTAssertFalse(good.isBroken)
        XCTAssertTrue(failed.isBroken)
        for (mask, free) in [(failed, true), (truck, false)] {
            var k = MaskKeeper()
            for _ in 0..<3 { _ = k.settle(good) }
            var seen = good
            for _ in 0..<6 { seen = k.settle(mask); if free { XCTAssertEqual(seen.labels[n * 5 / 8 * n + n / 2], RoadMask.road) } }
            XCTAssertEqual(RoadMask.isVehicle(seen.labels[n * 5 / 8 * n + n / 2]), !free)
        }
    }

    /// The wide band lies still while the line makes small corrections inside it, and never lets the line out.
    func testBandLiesStillAroundTheLine() {
        func straight(_ x: Double) -> RoadLine { RoadLine(points: (0..<60).map { [x * min(1, Double($0) / 10), Double($0)] }, along: (0..<60).map(Double.init)) }
        var band = LineSteadier(time: 0.9, slack: 0.3, most: 0.6), most = 0.0
        band.update(straight(0), moved: 0, turned: 0, drift: 0, dt: 0.05)
        for k in 0..<100 {
            band.update(straight(0.25 * sin(Double(k) * 0.4)), moved: 0, turned: 0, drift: 0, dt: 0.05)
            most = max(most, abs(band.line!.at(20).x))
        }
        XCTAssertLessThan(most, 0.01)
        // The plan moves over a lane: the band follows, and the line stays inside it all the way.
        for k in 0..<80 {
            let x = 3.5 * min(1, Double(k) / 40)
            band.update(straight(x), moved: 0, turned: 0, drift: 0, dt: 0.05)
            XCTAssertLessThan(abs(band.line!.at(20).x - x), 0.61)
        }
        XCTAssertEqual(band.line!.at(20).x, 3.5, accuracy: 0.35)
    }

    /// Up to a right turn the way leads along the kerb, where the road widens into a lane for it. Not across a painted line.
    func testLineMovesOverToTheKerbBeforeARightTurn() throws {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 100)], "Turn right onto Main St"), ([at(0, 100), at(200, 100)], "Arrive at the destination")], expectedTime: 60))
        func beside(line chance: Float) throws -> Double {
            var t = GuidanceTracker()
            for i in 0...90 {
                let now = Double(i) / 20
                t.add(pitch: 0, roll: 0, at: now)
                if i % 20 == 0 {
                    _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                    if i == 0 { t.begin(turn, at: 0) }
                }
                t.advance(to: now)
                var v = try view(time: now)
                // The kerb is 5 m to the right.
                v.edges[1] = DrivingView.distances.map { .init(x: 5, y: $0, down: 1.22) }
                v.edgeDoubt[1] = 0.5
                v.lineChance[2] = Double(chance)
                t.add(v, mounting: t.mounting)
            }
            // It leans over evenly on the way and is there where the turn begins.
            return try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).at(39).x
        }
        XCTAssertEqual(try beside(line: 0), 5 - 2.6, accuracy: 0.8)
        XCTAssertLessThan(abs(try beside(line: 1)), 0.4)
    }

    /// Up to a turn the line bends only one way, whatever the pieces it is made of do.
    func testLineDoesNotSnakeUpToATurn() throws {
        let turn = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 90)], "Turn right onto Main St"), ([at(0, 90), at(200, 90)], "Arrive at the destination")], expectedTime: 60))
        var t = GuidanceTracker()
        for i in 0...80 {
            let now = Double(i) / 20
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, 10 * now), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 10, timestamp: Date()), age: 0, at: now)
                if i == 0 { t.begin(turn, at: 0) }
            }
            t.advance(to: now)
            // The model weaves: a metre to the left, then back.
            var v = try view(time: now)
            for k in v.path.indices { v.path[k].x = -sin(v.path[k].y / 8) }
            t.add(v, mounting: t.mounting)
        }
        let p = try XCTUnwrap(t.state(pose: CameraPose(height: 1.22))?.line).points, ways = (4..<30).map { i in atan2(p[i + 1].x - p[i].x, p[i + 1].y - p[i].y) }
        let bends = zip(ways, ways.dropFirst()).map { $1 - $0 }.filter { abs($0) > 0.004 }
        XCTAssertLessThan(zip(bends, bends.dropFirst()).filter { $0 * $1 < 0 }.count, 2)
    }
}
