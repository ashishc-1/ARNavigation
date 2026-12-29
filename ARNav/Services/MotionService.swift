import CoreMotion

/// Phone attitude (for the horizon) and turn rate (for heading between GPS fixes).
final class MotionService {
    private let manager = CMMotionManager()
    private(set) var attitude = DeviceAttitude(gravity: (-1, 0, 0), previousAngle: 0)
    private var lastTime: TimeInterval?
    var onYaw: ((_ rate: Double, _ dt: Double) -> Void)?
    var onRotation: ((Double) -> Void)?

    func start() {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        manager.deviceMotionUpdateInterval = 1 / 60
        manager.startDeviceMotionUpdates(to: .main) { [weak self] motion, _ in
            guard let self, let motion else { return }
            let g = motion.gravity, w = motion.rotationRate
            let previous = self.attitude.rotationAngle
            var next = DeviceAttitude(gravity: (g.x, g.y, g.z), previousAngle: previous)
            if next.rotationAngle == previous {
                next.pitch = self.attitude.pitch + (next.pitch - self.attitude.pitch) * 0.4
                next.roll = self.attitude.roll + (next.roll - self.attitude.roll) * 0.4
            } else {
                self.onRotation?(next.rotationAngle)
            }
            self.attitude = next
            // Rotation about "up" (the opposite of gravity).
            if let last = self.lastTime {
                self.onYaw?(-(w.x * g.x + w.y * g.y + w.z * g.z), motion.timestamp - last)
            }
            self.lastTime = motion.timestamp
        }
    }
}
