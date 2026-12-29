import CoreGraphics
import Foundation

/// Orientation of the camera relative to level ground and the car's direction of travel. Radians.
struct CameraPose: Equatable {
    /// Lens height above the road, metres.
    var height: Double = 1.3
    /// Positive looks up.
    var pitch: Double = 0
    /// Positive is clockwise as seen from behind the camera.
    var roll: Double = 0
    /// Positive points right of the direction of travel.
    var yawOffset: Double = 0
}

/// Pinhole projection from car-relative ground coordinates (metres) to view points.
struct GroundProjector {
    var viewSize: CGSize
    var focal: Double
    var pose: CameraPose
    static let nearPlane = 0.5

    /// Camera-relative metres: right, up and straight ahead of the lens.
    func camera(right: Double, forward: Double, up: Double) -> (x: Double, y: Double, depth: Double) {
        let u = up - pose.height
        let f1 = forward * cos(pose.yawOffset) + right * sin(pose.yawOffset)
        let r1 = right * cos(pose.yawOffset) - forward * sin(pose.yawOffset)
        let depth = f1 * cos(pose.pitch) + u * sin(pose.pitch)
        let v = -f1 * sin(pose.pitch) + u * cos(pose.pitch)
        return (r1 * cos(pose.roll) - v * sin(pose.roll), v * cos(pose.roll) + r1 * sin(pose.roll), depth)
    }

    /// `up` is height above the road. Returns nil when the point is behind the near plane.
    func project(right: Double, forward: Double, up: Double = 0) -> CGPoint? {
        let c = camera(right: right, forward: forward, up: up)
        guard c.depth > Self.nearPlane else { return nil }
        return CGPoint(x: Double(viewSize.width) / 2 + focal * c.x / c.depth,
                       y: Double(viewSize.height) / 2 - focal * c.y / c.depth)
    }

    /// Distance ahead at which level ground appears at this point, or nil at or above the horizon.
    func groundDistance(x: Double, y: Double) -> Double? {
        let cx = (x - Double(viewSize.width) / 2) / focal, cy = (Double(viewSize.height) / 2 - y) / focal
        let v = cy * cos(pose.roll) - cx * sin(pose.roll)
        let drop = -(sin(pose.pitch) + v * cos(pose.pitch))
        guard drop > 0.002 else { return nil }
        return pose.height / drop * (cos(pose.pitch) - v * sin(pose.pitch))
    }

    /// The place on level ground seen in this direction: `x` right and `y` below the middle of the picture, for one metre of depth.
    func ground(x: Double, y: Double) -> SIMD2<Double>? {
        let r = x * cos(pose.roll) - y * sin(pose.roll), v = -y * cos(pose.roll) - x * sin(pose.roll)
        let drop = -(sin(pose.pitch) + v * cos(pose.pitch))
        guard drop > 0.02 else { return nil }
        let depth = pose.height / drop, right = r * depth, forward = (cos(pose.pitch) - v * sin(pose.pitch)) * depth
        return [right * cos(pose.yawOffset) + forward * sin(pose.yawOffset), forward * cos(pose.yawOffset) - right * sin(pose.yawOffset)]
    }

    /// Focal length in view points for an upright buffer shown aspect-fill.
    /// `fieldOfView` is AVFoundation's value: degrees across the sensor's long side.
    static func focal(fieldOfView: Double, buffer: CGSize, view: CGSize) -> Double {
        guard buffer.width > 0, buffer.height > 0, fieldOfView > 0 else { return Double(view.width) }
        let longSide = Double(max(buffer.width, buffer.height))
        let bufferFocal = longSide / 2 / tan(fieldOfView * .pi / 360)
        return bufferFocal * Double(max(view.width / buffer.width, view.height / buffer.height))
    }
}

/// Camera attitude derived from the gravity vector in device axes (x right, y top, z out of screen).
struct DeviceAttitude: Equatable {
    var pitch: Double
    var roll: Double
    /// AVCaptureConnection.videoRotationAngle that makes the back camera's image upright.
    var rotationAngle: Double

    init(gravity g: (x: Double, y: Double, z: Double), previousAngle: Double) {
        pitch = asin(max(-1, min(1, g.z)))
        guard hypot(g.x, g.y) > 0.4 else { roll = 0; rotationAngle = previousAngle; return }
        let down = atan2(-g.y, -g.x) * 180 / .pi
        // Hysteresis: hold the current orientation until clearly past the diagonal.
        var delta = Geo.wrap180(down - previousAngle)
        rotationAngle = previousAngle
        if abs(delta) > 55 {
            rotationAngle = ((down / 90).rounded() * 90 + 360).truncatingRemainder(dividingBy: 360)
            delta = Geo.wrap180(down - rotationAngle)
        }
        roll = delta * .pi / 180
    }
}
