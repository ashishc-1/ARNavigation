import CoreLocation
import simd
import XCTest
@testable import ARNav

/// Where the sign for a turn is put, and that it stays there.
final class SignSpotTests: XCTestCase {
    private let origin = CLLocationCoordinate2D(latitude: 37.33, longitude: -122.01)
    private func at(_ east: Double, _ north: Double) -> CLLocationCoordinate2D { Geo.coordinate(from: origin, east: east, north: north) }

    private func corner(_ side: Double) throws -> RouteCorner {
        let route = try XCTUnwrap(ActiveRoute(steps: [([at(0, 0), at(0, 90)], side > 0 ? "Turn right onto Main St" : "Turn left onto Main St"),
                                                      ([at(0, 90), at(200 * side, 90)], "Arrive at the destination")], expectedTime: 60))
        return try XCTUnwrap(RouteCorner(route.path, at: 90))
    }

    /// Two roads for both ways, 14 metres wide, that cross 90 metres north of the start. `split` has the one ahead in two
    /// carriageways with three metres between them.
    private func map(split: Bool = false) throws -> LaneMap {
        let roads: [[(Double, Double)]] = [[(0, -50), (0, split ? 90 : 220)], [(-150, 90), (150, 90)]] + (split ? [[(5, 90), (5, 220)], [(-5, 220), (-5, 90)]] : [])
        let ways = roads.enumerated().map { i, p in
            ["type": "way", "tags": i < 2 ? ["highway": "secondary", "lanes": "4"] : ["highway": "secondary", "lanes": "2", "oneway": "yes"], "geometry": p.map { q in let c = at(q.0, q.1); return ["lat": c.latitude, "lon": c.longitude] }] as [String: Any]
        }
        return try XCTUnwrap(LaneMap(json: JSONSerialization.data(withJSONObject: ["elements": ways])))
    }

    private func paved(_ x: Double, _ y: Double, half: Double = 7) -> Bool { abs(x) < half || abs(y - 90) < half }

    /// The photo of that crossing: grey roads, `other` wherever there is something else on them, green all round.
    private func photo(_ c: RouteCorner, half: Double = 7, other: @escaping (Double, Double) -> SIMD3<Float>? = { _, _ in nil }) -> RoadPicture {
        let o = Geo.offset(from: origin, to: c.exitPoint)
        return RoadPicture(corner: c, half: 80) { e, n in
            let x = e + o.east, y = n + o.north, noise = Float((Int(floor(x * 3)) &* 31 &+ Int(floor(y * 3)) &* 17) & 7)
            if let q = other(x, y) { return q }
            return self.paved(x, y, half: half) ? SIMD3(120 + noise, 120 + noise, 122 + noise) : SIMD3(95 + noise, 115 + noise, 60 + noise)
        }
    }

    /// The way driven, one spot a metre from 20 metres north of the start: up the right side, a quarter circle, and on.
    private func way(_ side: Double) -> [SIMD2<Double>] {
        let r = side > 0 ? 8.0 : 14.0, x = 3.5, end = side > 0 ? 86.5 : 93.5
        var p = stride(from: 20.0, to: end - r, by: 1).map { SIMD2(x, $0) }
        for a in stride(from: 0.0, to: .pi / 2, by: 1 / r) { p.append(SIMD2(x + side * r * (1 - cos(a)), end - r + r * sin(a))) }
        for d in 1..<45 { p.append(SIMD2(x + side * (r + Double(d)), end)) }
        return p
    }

    private func ground(_ c: RouteCorner, _ picture: RoadPicture?, _ map: LaneMap?) -> (SIMD2<Double>) -> Double {
        let o = Geo.offset(from: origin, to: c.exitPoint), g = SignGround(picture, map: map, route: [], corner: c)
        return { g.open(at: $0 - SIMD2(o.east, o.north)) }
    }

    func testItStandsBesideTheRoadBeyondTheTurn() throws {
        for side in [-1.0, 1] {
            let c = try corner(side), way = way(side)
            for picture in [photo(c), nil] {
                let open = ground(c, picture, try map()), spot = try XCTUnwrap(SignSpot.choose(way, side: Int(side), open: open))
                XCTAssertFalse(paved(spot.place.x, spot.place.y), "\(spot.place)")
                // Clear of the way driven, all of it, and beyond it.
                XCTAssertGreaterThan(way.map { simd_length($0 - spot.place) }.min()!, 4.2)
                XCTAssertGreaterThan(spot.place.y, 90)
                // In view all the way there, and near enough to read.
                XCTAssertLessThan(abs(atan2(spot.place.x - 3.5, spot.place.y - 55)), 0.5)
                XCTAssertLessThan(simd_length(spot.place - SIMD2(3.5, 78)), 40)
            }
        }
    }

    func testAnIslandWillDoButNotAQueueOfCars() throws {
        let c = try corner(-1), map = try map(split: true)
        // A median three metres wide beyond the crossing.
        let island = ground(c, photo(c, half: 8.5) { x, y in abs(x) < 1.5 && y > 99 && y < 150 ? SIMD3(97, 117, 62) : nil }, map)
        XCTAssertGreaterThan(island([0, 106]), 0.6)
        XCTAssertLessThan(island([5, 106]), 0.2)
        // White and dark cars, with gaps, in the lane beside it.
        let queue = ground(c, photo(c, half: 8.5) { x, y in
            guard abs(x - 3.3) < 0.95, y > 100, y < 150, (y - 100).truncatingRemainder(dividingBy: 7) < 4.6 else { return nil }
            return Int((y - 100) / 7) % 2 == 0 ? SIMD3(225, 225, 228) : SIMD3(45, 45, 50)
        }, map)
        for y in stride(from: 101.0, to: 140, by: 1) { XCTAssertLessThan(queue([3.3, y]), 0.5, "\(y)") }
    }

    func testThePhotoCorrectsTheMap() throws {
        // The road is four metres wider on each side than the map would have it.
        let c = try corner(-1), open = ground(c, photo(c, half: 11), try map())
        XCTAssertLessThan(open([9.5, 130]), 0.5)
        XCTAssertGreaterThan(open([14, 130]), 0.7)
    }

    func testWhatTheCameraSeesDecidesWhereThePhotoIsUnsure() throws {
        let c = try corner(-1), open = ground(c, photo(c), try map()), way = way(-1)
        // The photo lies six metres off: only the camera knows.
        let shifted = { (p: SIMD2<Double>) in open(p + SIMD2(6, 0)) }
        let spot = try XCTUnwrap(SignSpot.choose(way, side: -1, open: shifted, road: { self.paved($0.x, $0.y) ? 1 : 0 }, trust: 0.4))
        XCTAssertFalse(paved(spot.place.x, spot.place.y), "\(spot.place)")
    }

    func testNothingStandsBehindTheSmallMap() throws {
        // The map from above takes up most of the right side: a sign for a left turn keeps to what is left, where it can.
        let c = try corner(-1), open = ground(c, photo(c), try map()), way = way(-1)
        let plain = try XCTUnwrap(SignSpot.choose(way, side: -1, open: open)), spot = try XCTUnwrap(SignSpot.choose(way, side: -1, open: open, view: (0.57, 0.12)))
        XCTAssertLessThan(spot.place.x, plain.place.x + 0.6)
        XCTAssertFalse(paved(spot.place.x, spot.place.y))
        // And what gets behind it fades, while the other side is still free.
        let camera = CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0), pose = CameraPose(height: 1.3)
        func shown(_ x: Double) -> Double {
            var sign = SignAnchor()
            XCTAssertTrue(sign.stand(.init(place: [x, 30, 0], face: 0, side: -1, left: 20), from: camera, pose: pose, seeing: true, vehicles: [], lamps: []))
            for _ in 0..<40 { sign.ease(wanted: true, from: camera, edge: (0.6, 0.25), vehicles: [], dt: 0.05) }
            return sign.seen(from: camera, pose: pose)?.strength ?? 0
        }
        XCTAssertGreaterThan(shown(-9), 0.9)
        XCTAssertEqual(shown(9), 0)
    }

    func testTheTurnBeginsWhereItBegins() throws {
        // Ten degrees over a long stretch, and only then the turn.
        var round = [0.0]
        for i in 1..<100 { round.append(round[i - 1] + (i < 40 ? 0.0044 : i >= 60 && i < 75 ? 0.1 : 0)) }
        let bend = try XCTUnwrap(SignSpot.bend(round))
        XCTAssertEqual(Double(bend.begin), 60, accuracy: 3)
        XCTAssertEqual(Double(bend.end), 75, accuracy: 3)
        XCTAssertNil(SignSpot.bend([Double](repeating: 0.1, count: 50)))
    }

    func testOnlyASurePlaceIsStoodUpFromAfar() {
        let camera = CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0), pose = CameraPose(height: 1.3)
        func stands(_ left: Double, sure: Bool) -> Bool {
            var sign = SignAnchor()
            return sign.stand(.init(place: [0, left + 15, 0], face: 0, side: -1, left: left, early: 100, far: sure ? 62 : 32), from: camera, pose: pose, seeing: true, vehicles: [], lamps: [])
        }
        XCTAssertTrue(stands(55, sure: true))
        XCTAssertFalse(stands(70, sure: true))
        XCTAssertFalse(stands(45, sure: false))
        XCTAssertTrue(stands(30, sure: false))
    }

    func testItIsBroughtBackTooSlowlyToBeSeen() {
        let camera = CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0), pose = CameraPose(height: 1.3)
        var sign = SignAnchor()
        XCTAssertTrue(sign.stand(.init(place: [0, 40, 0], face: 0, side: 1, left: 25), from: camera, pose: pose, seeing: true, vehicles: [], lamps: []))
        // Two metres to the side after all. A second moves it by a few thousandths of a radian, and half a minute most of the way.
        for _ in 0..<20 { sign.settle(to: [2, 40], off: 0.4, from: camera, pose: pose, dt: 0.05) }
        XCTAssertEqual(sign.place(from: camera, pose: pose).x, 0.08, accuracy: 0.02)
        for _ in 0..<600 { sign.settle(to: [2, 40], off: 0.4, from: camera, pose: pose, dt: 0.05) }
        XCTAssertEqual(sign.place(from: camera, pose: pose).x, 1.6, accuracy: 0.15)
        // What the photo may be off itself is no reason to move.
        let before = sign.place(from: camera, pose: pose)
        for _ in 0..<100 { sign.settle(to: [before.x + 0.3, before.y], off: 0.4, from: camera, pose: pose, dt: 0.05) }
        XCTAssertEqual(sign.place(from: camera, pose: pose).x, before.x, accuracy: 0.001)
    }

    func testTheRoadInThePictureIsFoundUnderASign() throws {
        // Road below the horizon left of the middle, grass right of it, and a car.
        let n = RoadMask.side
        var labels = [UInt8](repeating: 156, count: n * n)
        for y in (n / 2)..<n { for x in 0..<(n / 2) { labels[y * n + x] = x < n / 5 ? 3 : RoadMask.road } }
        let view = RoadView(mask: RoadMask(labels: labels), projector: GroundProjector(viewSize: .init(width: n, height: n), focal: 400, pose: CameraPose(height: 1.3)))
        XCTAssertEqual(try XCTUnwrap(view.road(at: [-3, 20, 0])), 1)
        XCTAssertEqual(try XCTUnwrap(view.road(at: [4, 20, 0])), 0)
        XCTAssertNil(view.road(at: [-9, 20, 0]))
        XCTAssertNil(view.road(at: [40, 20, 0]))
    }

    func testOldCompiledModelsAreClearedOnceForANewBuild() throws {
        let files = FileManager.default, caches = files.temporaryDirectory.appendingPathComponent(UUID().uuidString)
        let folder = caches.appendingPathComponent(try XCTUnwrap(Bundle.main.bundleIdentifier)).appendingPathComponent(ModelCache.folder), old = folder.appendingPathComponent("old")
        let name = UUID().uuidString, defaults = try XCTUnwrap(UserDefaults(suiteName: name))
        defer { defaults.removePersistentDomain(forName: name); try? files.removeItem(at: caches) }
        try files.createDirectory(at: old, withIntermediateDirectories: true)
        ModelCache.tidy(defaults, caches: caches)
        XCTAssertFalse(files.fileExists(atPath: old.path))
        // The same build keeps what it has compiled since.
        try files.createDirectory(at: old, withIntermediateDirectories: true)
        ModelCache.tidy(defaults, caches: caches)
        XCTAssertTrue(files.fileExists(atPath: old.path))
    }
}
