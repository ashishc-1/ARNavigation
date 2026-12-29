import CoreML
import CoreVideo

/// Something that looks at the road through the camera and says where a driver would go.
protocol DrivingBrain: AnyObject {
    var name: String { get }
    /// Seconds between looks.
    var period: Double { get }
    func reset()
    func keepLeftTraffic()
    /// `pose` is how the camera is mounted, relative to the way the car travels, without the bounce of the moment.
    /// The hint is felt when it changes, as a tap on the shoulder; the model decides when to act on it.
    func look(_ frame: CVPixelBuffer, pose: CameraPose, focal: Double, speed: Double, hint: DrivingView.Hint, time: Double) -> DrivingView?
}

/// Runs comma's older, small driving model on the camera, twenty times a second, entirely on the device.
final class DrivingModel: DrivingBrain {
    let name = "openpilot 0.9.7", period = 0.05
    static var defaultUnits: MLComputeUnits {
        // The graphics chip is left to the drawing.
        #if targetEnvironment(simulator) || os(macOS)
        .cpuOnly
        #else
        .cpuAndNeuralEngine
        #endif
    }
    private let model: MLModel
    private let names = ["input_imgs", "big_input_imgs", "desire", "traffic_convention", "lateral_control_params", "prev_desired_curv", "features_buffer"]
    private var inputs: [String: MLMultiArray] = [:]
    private var lastHint = DrivingView.Hint.none
    static let width = 512, height = 256, plane = 128 * 256

    init?(model url: URL?, units: MLComputeUnits = defaultUnits) {
        let config = MLModelConfiguration()
        config.computeUnits = units
        guard let url, let m = try? MLModel(contentsOf: url, configuration: config) else { return nil }
        model = m
        let shapes: [[NSNumber]] = [[1, 12, 128, 256], [1, 12, 128, 256], [1, 100, 8], [1, 2], [1, 2], [1, 100, 1], [1, 99, 512]]
        for (n, s) in zip(names, shapes) {
            guard let a = try? MLMultiArray(shape: s, dataType: .float32) else { return nil }
            inputs[n] = a
        }
        reset()
    }

    private func data(_ name: String) -> UnsafeMutablePointer<Float> { inputs[name]!.dataPointer.assumingMemoryBound(to: Float.self) }

    /// Forgets everything seen so far.
    func reset() {
        for n in names { data(n).update(repeating: 0, count: inputs[n]!.count) }
        data("traffic_convention")[0] = 1
        lastHint = .none
    }

    /// For countries that drive on the left.
    func keepLeftTraffic() { data("traffic_convention")[0] = 0; data("traffic_convention")[1] = 1 }

    /// Drops the oldest entry and makes room for a new one at the end.
    private func shift(_ name: String, by k: Int) -> UnsafeMutablePointer<Float> {
        let p = data(name), n = inputs[name]!.count
        p.update(from: p + k, count: n - k)
        return p + (n - k)
    }

    /// `pose` is how the camera is mounted, relative to the way the car travels, without the bounce of the moment.
    /// The hint is felt when it changes, as a tap on the shoulder; the model decides when to act on it.
    func look(_ frame: CVPixelBuffer, pose: CameraPose, focal: Double, speed: Double, hint: DrivingView.Hint, time: Double) -> DrivingView? {
        guard CVPixelBufferGetPlaneCount(frame) == 2 else { return nil }
        let size = 6 * Self.plane
        Self.warp(frame, pose, focal, into: shift("input_imgs", by: size), lens: 910, middle: 47.6)
        Self.warp(frame, pose, focal, into: shift("big_input_imgs", by: size), lens: 455, middle: 151.8)
        let d = shift("desire", by: 8)
        d.update(repeating: 0, count: 8)
        if hint != lastHint, hint != .none { d[hint.rawValue] = 1 }
        lastHint = hint
        data("lateral_control_params")[0] = Float(speed)
        data("lateral_control_params")[1] = 0.3
        guard let features = try? MLDictionaryFeatureProvider(dictionary: inputs),
              let out = try? model.prediction(from: features).featureValue(for: "outputs")?.multiArrayValue else { return nil }
        var all = [Float](repeating: 0, count: out.count)
        if out.dataType == .float32 {
            out.withUnsafeBufferPointer(ofType: Float.self) { p in for i in 0..<all.count { all[i] = p[i] } }
        } else { for i in 0..<all.count { all[i] = out[i].floatValue } }
        guard all.count == 6504 else { return nil }
        // Its memory: what it made of this moment goes back in with the next one.
        let memory = shift("features_buffer", by: 512)
        for i in 0..<512 { memory[i] = all[5992 + i] }
        shift("prev_desired_curv", by: 1)[0] = all[5990]
        return all.withUnsafeBufferPointer { DrivingView($0, time: time) }
    }

    /// The view a camera pointing straight along the road would have, in the model's own layout: four quarter
    /// pictures of brightness and two of colour.
    static func warp(_ frame: CVPixelBuffer, _ pose: CameraPose, _ focal: Double, into out: UnsafeMutablePointer<Float>, lens: Double, middle: Double) {
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        let w = CVPixelBufferGetWidth(frame), h = CVPixelBufferGetHeight(frame)
        guard let yb = CVPixelBufferGetBaseAddressOfPlane(frame, 0), let cb = CVPixelBufferGetBaseAddressOfPlane(frame, 1) else { return }
        let luma = yb.assumingMemoryBound(to: UInt8.self), chroma = cb.assumingMemoryBound(to: UInt8.self)
        let ys = CVPixelBufferGetBytesPerRowOfPlane(frame, 0), cs = CVPixelBufferGetBytesPerRowOfPlane(frame, 1)
        // The mapping is flat, so three corner directions give all of it.
        var level = pose
        level.height = 0
        let p = GroundProjector(viewSize: CGSize(width: w, height: h), focal: focal, pose: level)
        func ray(_ u: Double, _ v: Double) -> SIMD3<Double> {
            let c = p.camera(right: (u - 256) / lens, forward: 1, up: -(v - middle) / lens)
            return SIMD3(Double(w) / 2 * c.depth + focal * c.x, Double(h) / 2 * c.depth - focal * c.y, c.depth)
        }
        let o = ray(0, 0), du = SIMD3<Float>(ray(1, 0) - o), dv = SIMD3<Float>(ray(0, 1) - o), base = SIMD3<Float>(o)
        let plane = Self.plane
        @inline(__always) func blend(_ src: UnsafeMutablePointer<UInt8>, _ stride: Int, _ step: Int, _ off: Int, _ cols: Int, _ rows: Int, _ x: Float, _ y: Float) -> Float {
            let fx = max(0, min(Float(cols - 1), x)), fy = max(0, min(Float(rows - 1), y)), ix = Int(fx), iy = Int(fy)
            let jx = min(cols - 1, ix + 1), jy = min(rows - 1, iy + 1), ax = fx - Float(ix), ay = fy - Float(iy)
            let a = Float(src[iy * stride + ix * step + off]), b = Float(src[iy * stride + jx * step + off])
            let c = Float(src[jy * stride + ix * step + off]), d = Float(src[jy * stride + jx * step + off])
            return (a + (b - a) * ax) * (1 - ay) + (c + (d - c) * ax) * ay
        }
        for v in 0..<Self.height {
            var q = base + dv * Float(v)
            for u in 0..<Self.width {
                // Even and odd rows and columns go to separate pictures.
                let k = (v & 1) + (u & 1) * 2
                out[k * plane + (v / 2) * 256 + u / 2] = blend(luma, ys, 1, 0, w, h, q.x / q.z, q.y / q.z)
                q += du
            }
        }
        for v in 0..<(Self.height / 2) {
            var q = base + dv * (Float(v) * 2 + 0.5) + du * 0.5
            for u in 0..<(Self.width / 2) {
                let x = (q.x / q.z - 0.5) / 2, y = (q.y / q.z - 0.5) / 2, i = v * 256 + u
                out[4 * plane + i] = blend(chroma, cs, 2, 0, w / 2, h / 2, x, y)
                out[5 * plane + i] = blend(chroma, cs, 2, 1, w / 2, h / 2, x, y)
                q += du * 2
            }
        }
    }
}
