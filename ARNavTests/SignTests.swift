import XCTest
import simd
@testable import ARNav

/// The arrows at a turn, and the look at the picture that keeps them in place.
final class SignTests: XCTestCase {
    /// A road, a wall 60 m ahead and one on the left, all covered in blotches, as a camera at `place` sees them.
    private func picture(_ place: CameraPlace, width w: Int = 480, height h: Int = 360, focal f: Double = 375, _ body: (LumaFrame) -> Void) {
        func blotch(_ a: Double, _ b: Double, _ seed: Int) -> Double {
            func value(_ i: Int, _ j: Int) -> Double {
                var x = UInt32(truncatingIfNeeded: i &* 374761393 &+ j &* 668265263 &+ seed &* 974711)
                x = (x ^ (x >> 13)) &* 1274126177
                return Double((x ^ (x >> 16)) & 255)
            }
            let i = Int(a.rounded(.down)), j = Int(b.rounded(.down)), u = a - Double(i), v = b - Double(j)
            return (value(i, j) * (1 - u) + value(i + 1, j) * u) * (1 - v) + (value(i, j + 1) * (1 - u) + value(i + 1, j + 1) * u) * v
        }
        var luma = [UInt8](repeating: 0, count: w * h)
        let back = place.turn.transpose
        for y in 0..<h {
            for x in 0..<w {
                let ray = back * SIMD3((Double(x) - Double(w) / 2) / f, (Double(h) / 2 - Double(y)) / f, 1)
                var best = Double.infinity, tone = 200.0
                if ray.z < 0 { best = -place.at.z / ray.z; let p = place.at + ray * best; tone = 40 + blotch(p.x * 1.4, p.y * 0.8, 1) * 0.5 }
                if ray.y > 0, case let t = (60 - place.at.y) / ray.y, t < best { best = t; let p = place.at + ray * t; tone = 60 + blotch(p.x * 0.8, p.z * 0.8, 2) * 0.7 }
                if ray.x < 0, case let t = (-9 - place.at.x) / ray.x, t > 0, t < best { let p = place.at + ray * t; tone = 50 + blotch(p.y * 0.9, p.z * 0.9, 3) * 0.7 }
                luma[y * w + x] = UInt8(max(0, min(255, tone)))
            }
        }
        luma.withUnsafeBufferPointer { body(LumaFrame(luma: $0.baseAddress!, width: w, height: h, row: w, focal: f)) }
    }

    func testPlacesGoIntoTheWorldAndBack() {
        let camera = CameraPlace(at: [3, -8, 2], facing: 0.7, pitch: -0.08, roll: 0.05), pose = CameraPose(height: 1.3, pitch: -0.03, roll: 0.02, yawOffset: 0.01)
        let p = SIMD3(1.5, 30, 0.4), q = camera.road(camera.world(p, on: pose), on: pose)
        XCTAssertLessThan(simd_length(p - q), 1e-9)
        // The renderer's projection and this one are the same.
        let c = camera.view(camera.world(p, on: pose)), projector = GroundProjector(viewSize: .init(width: 1000, height: 600), focal: 800, pose: pose), d = projector.camera(right: p.x, forward: p.y, up: p.z)
        XCTAssertLessThan(simd_length(c - SIMD3(d.x, d.y, d.depth)), 1e-9)
    }

    func testThePictureKeepsAPlaceStillWhereTheSensorsDrift() throws {
        let pose = CameraPose(height: 1.25, pitch: -0.02)
        var real = CameraPlace(at: [0, 0, 1.25], facing: 0, pitch: -0.02, roll: 0), facing = 0.0
        var seen = SceneLock(), blind = SceneLock()
        blind.start(pose: pose, facing: 0)
        let mark = SIMD3(1.0, 38, 0), dt = 0.05
        for i in 0..<44 {
            if i > 0 {
                // Half a metre a frame, bending right at the end. The gyro is off by two degrees a second and the speed by a tenth.
                let turned = i > 30 ? 0.012 : 0, went = 0.5
                real.at += SIMD3(sin(facing), cos(facing), 0) * went
                facing += turned
                real = CameraPlace(at: real.at, facing: facing, pitch: -0.02, roll: 0)
                seen.carry(right: 0, ahead: went * 1.1, turned: turned + 0.035 * dt, dt: dt)
                blind.carry(right: 0, ahead: went * 1.1, turned: turned + 0.035 * dt, dt: dt)
            }
            picture(real) { seen.follow($0, pose: pose, facing: 0) }
        }
        func off(_ s: SceneLock) throws -> Double {
            let c = try XCTUnwrap(s.camera).view(mark), r = real.view(mark)
            return abs(c.x / c.z - r.x / r.z) * 1000
        }
        XCTAssertGreaterThan(seen.agreed, 15)
        XCTAssertGreaterThan(try off(blind), 60)
        XCTAssertLessThan(try off(seen), 12)
        XCTAssertEqual(seen.gyroOff, -0.035, accuracy: 0.012)
    }

    func testWithNothingToSeeTheSensorsCarryOn() throws {
        var lock = SceneLock()
        let grey = [UInt8](repeating: 90, count: 480 * 360)
        for i in 0..<20 {
            if i > 0 { lock.carry(right: 0, ahead: 0.5, turned: 0.01, dt: 0.05) }
            grey.withUnsafeBufferPointer { lock.follow(LumaFrame(luma: $0.baseAddress!, width: 480, height: 360, row: 480, focal: 375), pose: CameraPose(), facing: 0) }
        }
        let c = try XCTUnwrap(lock.camera)
        XCTAssertEqual(c.facing, 0.19, accuracy: 0.001)
        XCTAssertEqual(simd_length(SIMD2(c.at.x, c.at.y)), 9.5, accuracy: 0.05)
        XCTAssertEqual(lock.agreed, 0)
    }

    private func stood(_ camera: CameraPlace, vehicles: [SIMD2<Double>] = [], lamps: [SIMD2<Double>] = []) -> SignAnchor {
        var sign = SignAnchor()
        let wish = SignAnchor.Wish(place: [0, 35, 0], face: 0, side: -1, left: 30)
        XCTAssertTrue(sign.stand(wish, from: camera, pose: CameraPose(height: 1.3), seeing: false, vehicles: vehicles, lamps: lamps))
        return sign
    }

    func testTheArrowsStayPutWhateverTheCameraDoes() throws {
        let start = CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0)
        var sign = stood(start)
        for i in 0...40 {
            // Driving on, turning, nodding and rolling, and drawn with a pose that is wrong in its own way.
            let t = Double(i) / 40, camera = CameraPlace(at: [t, 18 * t, 1.3 + 0.1 * t], facing: -0.3 * t, pitch: 0.03 * sin(9 * t), roll: 0.04 * t)
            let pose = CameraPose(height: 1.2, pitch: -0.02 * t, roll: -0.05 * t)
            sign.ease(wanted: true, from: camera, edge: (0.9, 0.9), vehicles: [], dt: 0.05)
            guard i > 25 else { continue }
            let s = try XCTUnwrap(sign.seen(from: camera, pose: pose)), drawn = GroundProjector(viewSize: .init(width: 1000, height: 600), focal: 800, pose: pose)
            let p = try XCTUnwrap(drawn.project(right: s.x, forward: s.y, up: s.z)), c = camera.view([0, 35, 0])
            XCTAssertEqual(Double(p.x), 500 + 800 * c.x / c.z, accuracy: 0.01)
            XCTAssertEqual(Double(p.y), 300 - 800 * c.y / c.z, accuracy: 0.01)
        }
    }

    func testTheyFadeBeforeTheyLeaveThePicture() {
        var sign = stood(CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0)), last = 1.0
        for i in 0..<120 {
            let camera = CameraPlace(at: [0, min(15, Double(i) * 0.3), 1.3], facing: -max(0, Double(i) - 50) * 0.025, pitch: 0, roll: 0)
            sign.ease(wanted: true, from: camera, edge: (0.62, 0.62), vehicles: [], dt: 0.05)
            let c = camera.view([0, 35, 0]), shown = sign.seen(from: camera, pose: CameraPose(height: 1.3))?.strength ?? 0
            if (abs(c.x) + SignAnchor.half) / c.z < 0.62 { last = shown } else { XCTAssertLessThan(shown, 0.25); break }
        }
        XCTAssertLessThan(last, 0.45)
    }

    func testTheyKeepClearOfTrafficLightsAndRiseBehindACar() throws {
        let start = CameraPlace(at: [0, 0, 1.3], facing: 0, pitch: 0, roll: 0), pose = CameraPose(height: 1.3)
        func shown(_ s: SignAnchor) throws -> TurnSign {
            var s = s
            for _ in 0..<40 { s.ease(wanted: true, from: start, edge: (0.6, 0.6), vehicles: [], dt: 0.05) }
            return try XCTUnwrap(s.seen(from: start, pose: pose))
        }
        XCTAssertEqual(try shown(stood(start)).x, 0, accuracy: 0.01)
        XCTAssertEqual(try shown(stood(start)).high, 2.7)
        XCTAssertGreaterThan(abs(try shown(stood(start, lamps: [[0.05, 0.04]])).x), 0.7)
        XCTAssertGreaterThan(try shown(stood(start, vehicles: [[0.2, 12]])).high, 3)
    }
}
