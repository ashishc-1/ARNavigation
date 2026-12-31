import CoreLocation
import simd
import XCTest
@testable import ARNav

/// Reading the lanes of a road from photos, finding the car among them, and changing lanes before a turn.
final class LaneBookTests: XCTestCase {
    private let origin = CLLocationCoordinate2D(latitude: 37.33, longitude: -122.01)
    private func at(_ east: Double, _ north: Double) -> CLLocationCoordinate2D { Geo.coordinate(from: origin, east: east, north: north) }

    /// A road going north on grass, seen from above: asphalt from `left` to `right`, metres east of the route's line, with lines painted
    /// at `white` (broken) and `yellow`. Drawn as coarse as the real photos, 60 centimetres a pixel.
    private func photo(left: Double, right: Double, white: [Double], yellow: [Double] = [], grassAt: ClosedRange<Double>? = nil, north: Double) -> AerialPhotos.Tile {
        let n = 500, half = 150.0, step = 2 * half / Double(n)
        var px = [UInt8](repeating: 0, count: n * n * 3)
        for r in 0..<n { for c in 0..<n {
            let x = -half + (Double(c) + 0.5) * step, y = north + half - (Double(r) + 0.5) * step
            var colour = SIMD3<Double>(118, 118, 116)
            if x < left || x > right || grassAt?.contains(x) ?? false { colour = [122, 112, 70] }
            // A line 15 cm wide lights up a pixel four times its size only a little.
            func share(_ at: Double) -> Double { max(0, min(1, (step / 2 + 0.075 - abs(x - at)) / 0.15)) * 0.15 / step }
            if y.truncatingRemainder(dividingBy: 12) < 4 { for w in white { colour += (SIMD3(235, 235, 230) - colour) * share(w) } }
            for w in yellow { colour += (SIMD3(225, 180, 60) - colour) * min(1, share(w) * 1.2) }
            // The grain of a real picture.
            let grain = Double((r * 7919 + c * 104_729) % 13) - 6
            for k in 0..<3 { px[(r * n + c) * 3 + k] = UInt8(max(0, min(255, colour[k] + grain))) }
        } }
        return AerialPhotos.Tile(middle: at(0, north), half: half, count: n, pixels: px)
    }

    private func path(_ length: Double) throws -> RoutePath { try XCTUnwrap(RoutePath([at(0, 0), at(0, length)])) }

    func testLanesAreReadFromThePhoto() throws {
        // Three lanes of 3.5 metres beside a yellow line, two more for the other way.
        let tiles = [0.0, 200].map { photo(left: -12, right: 7, white: [-7.5, -0.0, 3.5], yellow: [-3.5], north: $0) }
        let book = try XCTUnwrap(LaneBook(path(240), from: 0, to: 240, photos: AerialPhotos(tiles: tiles), map: nil))
        XCTAssertEqual(book.spots.count, 240)
        let s = try XCTUnwrap(book[120])
        XCTAssertEqual(s.count, 3)
        XCTAssertEqual(s.left, -3.5, accuracy: 0.5)
        XCTAssertEqual(s.width, 3.5, accuracy: 0.3)
        // Said as odds: a lane on either side of the middle one, none beyond the yellow line and none on the grass.
        XCTAssertGreaterThan(book.lane(at: 120, right: 5.2), 0.8)
        XCTAssertGreaterThan(book.lane(at: 120, right: -1.8), 0.8)
        XCTAssertLessThan(book.lane(at: 120, right: -5.8), 0.3)
        XCTAssertLessThan(book.lane(at: 120, right: 9.5), 0.1)
    }

    func testAMedianEndsOurSide() throws {
        let tiles = [0.0, 200].map { photo(left: -12, right: 7, white: [-7.5, 3.5], grassAt: -2.5 ... -0.5, north: $0) }
        let book = try XCTUnwrap(LaneBook(path(240), from: 0, to: 240, photos: AerialPhotos(tiles: tiles), map: nil)), s = try XCTUnwrap(book[120])
        XCTAssertEqual(s.count, 2)
        XCTAssertGreaterThan(s.left, -1.5)
        XCTAssertLessThan(book.lane(at: 120, right: -5), 0.3)
    }

    func testStretchesFitTogether() throws {
        let tiles = [0.0, 200].map { photo(left: -4, right: 7, white: [0, 3.5], yellow: [-3.5], north: $0) }
        let whole = try XCTUnwrap(LaneBook(path(300), from: 0, to: 300, photos: AerialPhotos(tiles: tiles), map: nil))
        let road = RoadBook(parts: try [XCTUnwrap(whole.only(0, 120)), XCTUnwrap(whole.only(120, 240))])
        for s in stride(from: 1.0, to: 239, by: 7) {
            XCTAssertEqual(road[s], whole[s])
            XCTAssertEqual(road.lane(at: s, right: 2), whole.lane(at: s, right: 2), accuracy: 0.02)
        }
        XCTAssertNil(road[250])
    }

    /// GPS is off by most of a lane. The yellow line on the left and the road's edge show which lane it is.
    func testTheCarFindsItsLane() {
        let road = LaneBook.Spot(left: -3.5, count: 3, width: 3.5, sure: 4)
        for lane in 0..<3 {
            var sense = LaneSense()
            let y = road.middle(lane)
            for i in 0..<60 {
                var s = LaneSense.Signs()
                s.left = -1.75
                s.right = 1.75
                s.yellow = lane == 0
                s.edgeRight = 7 - y
                s.edgeLeft = -3.5 - y
                s.gps = y + (lane == 2 ? -2.5 : 2.5)
                sense.look(s, on: road, drift: 0, at: Double(i) / 10)
            }
            XCTAssertEqual(sense.place, y, accuracy: 0.8, "lane \(lane)")
            XCTAssertGreaterThan(sense.chance, 0.6)
        }
    }

    /// A line stays one line while the car crosses it, however faint.
    func testMovingOverIsFollowed() {
        let road = LaneBook.Spot(left: -3.5, count: 3, width: 3.5, sure: 4)
        var sense = LaneSense()
        for i in 0..<50 {
            var s = LaneSense.Signs()
            let x = Double(i) / 49 * 3.5
            s.tracks = [(-1.75 - x, 0.5), (1.75 - x, 0.5)]
            sense.look(s, on: road, drift: 0, at: Double(i) / 10)
        }
        XCTAssertEqual(sense.moved, 3.5, accuracy: 0.6)
    }

    /// A way back round to the right begins in the right lane.
    func testAUTurnToTheRightNeedsTheRightLane() {
        XCTAssertEqual(Maneuver(id: 1, along: 100, instruction: "Make a U-turn", kind: .uTurn, angle: 178).side, 1)
        XCTAssertEqual(Maneuver(id: 1, along: 100, instruction: "Make a U-turn", kind: .uTurn, angle: -178).side, -1)
    }

    /// Also where the way comes back past its beginning, as after a U-turn.
    @MainActor func testPhotosCoverEveryMetre() throws {
        for p in [[(0.0, 0.0), (0, 135), (12, 135), (12, 20)], [(0, 0), (0, 700), (500, 700)]] {
            let path = try XCTUnwrap(RoutePath(p.map { at($0.0, $0.1) })), squares = JunctionData.covering(path, from: 0, to: Int(path.length))
            for s in stride(from: 0.0, to: path.length, by: 3) {
                XCTAssertTrue(squares.contains { let o = Geo.offset(from: $0, to: path.coordinate(at: s)); return max(abs(o.east), abs(o.north)) < 122 }, "at \(s)")
            }
            XCTAssertLessThan(squares.count, 11)
        }
        // A route that begins further up the same road asks for the same pictures.
        let long = try XCTUnwrap(RoutePath([at(0, 0), at(0, 900)])), later = try XCTUnwrap(RoutePath([at(2, 137), at(0, 900)]))
        func names(_ p: RoutePath) -> Set<String> { Set(JunctionData.covering(p, from: 0, to: Int(p.length)).map { "\($0.latitude) \($0.longitude)" }) }
        XCTAssertTrue(names(later).isSubset(of: names(long)))
    }

    func testThePathShiftsIntoTheNextLane() throws {
        var plan = try XCTUnwrap(PathPlan(way: (0..<60).map { SIMD2(0, Double($0)) }))
        plan.keep()
        plan.shift(to: 3.5, from: 4, until: 26)
        let p = plan.solve()
        XCTAssertEqual(p[0].x, 0, accuracy: 0.1)
        XCTAssertEqual(p[35].x, 3.5, accuracy: 0.4)
        XCTAssertLessThan(p.map(\.x).max()!, 4.2)
        // Half way over in the middle, though the model says to stay: a car ahead is passed beside it, not behind it.
        plan.follow(DrivingView.times.map { SIMD2(0, 12 * $0) }, times: DrivingView.times, open: true)
        plan.shift(to: 3.5, from: 3, until: 32)
        let q = plan.solve()
        XCTAssertEqual(q[18].x, 1.75, accuracy: 0.6)
        XCTAssertEqual(q[36].x, 3.5, accuracy: 0.4)
        XCTAssertLessThan(abs(q[2].x), 0.15)
    }

    /// Drives north at `speed(second)` toward a right turn after 200 metres, never turning, with one lane or none to the right of the car.
    /// Returns how far it had come when the turn was given up.
    private func passes(laneToTheRight: Bool, speed: (Double) -> Double, for seconds: Double) throws -> Double? {
        let route = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 200)], "Turn right onto Main St"), ([at(0, 200), at(200, 200)], "Arrive at the destination")], expectedTime: 60))
        let edge = laneToTheRight ? 5.4 : 1.9, tiles = [0.0, 200].map { photo(left: -5.4, right: edge, white: laneToTheRight ? [1.8] : [], yellow: [-1.8], north: $0) }
        var t = GuidanceTracker(), y = 0.0
        for i in 0...Int(seconds * 20) {
            let now = Double(i) / 20
            y += speed(now) / 20
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: speed(now), timestamp: Date()), age: 0, at: now)
                if i == 0 {
                    t.begin(route, at: 0)
                    t.book = RoadBook(parts: [try XCTUnwrap(LaneBook(route.path, from: 0, to: 190, photos: AerialPhotos(tiles: tiles), map: nil))])
                }
            }
            t.advance(to: now)
            var o = [Float](repeating: 0, count: 6504)
            o[990] = 5; o[5948] = Float(speed(now)); o[5483 + 3] = 4; o[5483 + 5] = 4
            for (k, s) in DrivingView.times.enumerated() { o[k * 15] = Float(speed(now) * s); o[495 + k * 15 + 1] = -3 }
            for line in 0..<4 { for k in 0..<33 { o[4955 + line * 66 + k * 2] = Float(line) * 3.6 - 5.4; o[4955 + line * 66 + k * 2 + 1] = 1.22 } }
            t.add(try XCTUnwrap(o.withUnsafeBufferPointer { DrivingView($0, time: now) }), mounting: t.mounting)
            if i % 2 == 0, y < 180 {
                var r = RoadReading()
                r.time = now
                r.lanes = LaneLayout(lines: [.init(x: -1.8, coverage: 1, yellow: true), .init(x: 1.8, coverage: laneToTheRight ? 0.4 : 1, yellow: false)], slope: 0, center: 0, width: 3.6,
                                     left: 0, right: laneToTheRight ? 1 : 0)
                t.add(r)
            }
            if t.isLost { return y }
        }
        return nil
    }

    /// With another lane between the car and the turn, a driver who does not slow down is going straight on, and so is the line.
    func testNobodyIsTurnedAcrossAnotherLane() throws {
        let across = try XCTUnwrap(passes(laneToTheRight: true, speed: { _ in 10 }, for: 25)), beside = try XCTUnwrap(passes(laneToTheRight: false, speed: { _ in 10 }, for: 25))
        XCTAssertLessThan(across, beside - 4)
        XCTAssertGreaterThan(across, 160, "not before it has to be decided")
        // One who slows down may still find a gap.
        XCTAssertNil(try passes(laneToTheRight: true, speed: { max(0, 10 - max(0, $0 - 13) * 1.2) }, for: 25))
    }

    /// One look that takes the broken white line for a yellow one does not call off a lane change. A line that stays yellow does.
    func testOneWrongLookDoesNotCallOffALaneChange() throws {
        let route = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 420)], "Turn left onto Main St"), ([at(0, 420), at(-200, 420)], "Arrive at the destination")], expectedTime: 60))
        let tiles = [0.0, 200, 400].map { photo(left: -9, right: 1.9, white: [-1.8], yellow: [-5.4], north: $0) }
        var t = GuidanceTracker(), before = 0, after = 0, end = 0
        for i in 0...260 {
            let now = Double(i) / 20, y = 15 * now
            t.add(pitch: 0, roll: 0, at: now)
            if i % 20 == 0 {
                _ = t.add(CLLocation(coordinate: at(0, y), altitude: 0, horizontalAccuracy: 5, verticalAccuracy: 5, course: 0, speed: 15, timestamp: Date()), age: 0, at: now)
                if i == 0 {
                    t.begin(route, at: 0)
                    t.book = RoadBook(parts: [try XCTUnwrap(LaneBook(route.path, from: 0, to: 400, photos: AerialPhotos(tiles: tiles), map: nil))])
                }
            }
            t.advance(to: now)
            guard i % 2 == 0 else { continue }
            let yellow = i == 160 || i > 220
            var r = RoadReading()
            r.time = now
            r.lanes = LaneLayout(lines: [.init(x: -5.4, coverage: 1, yellow: true), .init(x: -1.8, coverage: 0.4, yellow: yellow), .init(x: 1.8, coverage: 1, yellow: false)], slope: 0, center: 0, width: 3.6,
                                 left: yellow ? 0 : 1, right: 0)
            t.add(r)
            let lanes = t.advice?.lanes ?? 0
            if i == 158 { before = lanes } else if (160...200).contains(i) { after = i == 160 ? lanes : min(after, lanes) } else if i == 260 { end = lanes }
        }
        XCTAssertEqual(before, 1)
        XCTAssertEqual(after, 1)
        XCTAssertEqual(end, 0)
    }
}
