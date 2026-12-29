import CoreML
import CoreVideo

/// Runs Springbok, comma's large model from openpilot 1.0, entirely on the device. It comes in two parts: the eyes turn two
/// moments of the camera picture into an impression, and the planner reads the last six seconds of impressions.
final class BigDrivingModel: DrivingBrain {
    let name = "openpilot 1.0 Springbok"
    /// The planner reads one impression per 0.2 s. Looking more often only refreshes the answer sooner, so the
    /// rate can drop from 20 to 10 or 5 looks a second and the model still gets just what it was trained on.
    private(set) var looksPerStep: Int
    var period: Double { 0.2 / Double(looksPerStep) }

    private let eyes, planner: MLModel
    private let image, memory, desires, desire, traffic, delays: MLMultiArray
    private static let size = 6 * DrivingModel.plane, impression = 16384, steps = 32
    /// Both views of the last few looks, oldest first.
    private var pictures: [[Float]] = []
    /// Impressions of the last 32 steps for every look within a step, as one ring.
    private var ring: [Float], head = 0
    private var lastHint = DrivingView.Hint.none
    /// The newest answer as it came, for test tools.
    private(set) var answer: [Float] = []

    init?(eyes: URL?, planner: URL?, units: MLComputeUnits = DrivingModel.defaultUnits, looksPerStep: Int = 4) {
        let config = MLModelConfiguration()
        config.computeUnits = units
        func array(_ shape: [NSNumber]) -> MLMultiArray? { try? MLMultiArray(shape: shape, dataType: .float32) }
        guard let eyes, let planner, let e = try? MLModel(contentsOf: eyes, configuration: config),
              let p = try? MLModel(contentsOf: planner, configuration: config),
              let a = array([1, 24, 128, 256]), let b = array([32, 1, 16384]), let c = array([132, 1, 8]),
              let d = array([8]), let f = array([1, 2]), let g = array([1, 2]) else { return nil }
        self.eyes = e; self.planner = p
        image = a; memory = b; desires = c; desire = d; traffic = f; delays = g
        self.looksPerStep = looksPerStep
        ring = [Float](repeating: 0, count: Self.steps * looksPerStep * Self.impression)
        reset()
    }

    private func data(_ a: MLMultiArray) -> UnsafeMutablePointer<Float> { a.dataPointer.assumingMemoryBound(to: Float.self) }

    func reset() {
        for a in [image, memory, desires, desire, traffic, delays] { data(a).update(repeating: 0, count: a.count) }
        ring.withUnsafeMutableBufferPointer { $0.update(repeating: 0) }
        pictures = []
        head = 0
        data(traffic)[0] = 1
        // How far ahead an action would have to be planned. Nothing here acts, so typical values do.
        data(delays)[0] = 0.3
        data(delays)[1] = 0.5
        lastHint = .none
    }

    /// Looks less often from now on, keeping what is remembered.
    func slowDown(to looks: Int) {
        guard looks < looksPerStep, looksPerStep % looks == 0 else { return }
        let skip = looksPerStep / looks, n = Self.impression, old = Self.steps * looksPerStep, new = Self.steps * looks
        var kept = [Float](repeating: 0, count: new * n)
        for s in 0..<new {
            // Counted back from the newest look.
            let from = (head + old - 1 - (new - 1 - s) * skip) % old
            kept.replaceSubrange(s * n..<(s + 1) * n, with: ring[from * n..<(from + 1) * n])
        }
        ring = kept
        head = 0
        pictures = pictures.indices.filter { (pictures.count - 1 - $0) % skip == 0 }.map { pictures[$0] }
        looksPerStep = looks
    }

    func keepLeftTraffic() { data(traffic)[0] = 0; data(traffic)[1] = 1 }

    func look(_ frame: CVPixelBuffer, pose: CameraPose, focal: Double, speed: Double, hint: DrivingView.Hint, time: Double) -> DrivingView? {
        guard CVPixelBufferGetPlaneCount(frame) == 2 else { return nil }
        let size = Self.size, n = Self.impression
        var new = pictures.count > looksPerStep ? pictures.removeFirst() : [Float](repeating: 0, count: 2 * size)
        new.withUnsafeMutableBufferPointer { p in
            DrivingModel.warp(frame, pose, focal, into: p.baseAddress!, lens: 910, middle: 47.6)
            DrivingModel.warp(frame, pose, focal, into: p.baseAddress! + size, lens: 455, middle: 151.8)
        }
        pictures.append(new)
        // Each view: 0.2 s ago, then now. Before there is a past, the present stands in for it.
        let into = data(image)
        for view in 0..<2 {
            for (k, picture) in [pictures[0], new].enumerated() {
                picture.withUnsafeBufferPointer { (into + (view * 2 + k) * size).update(from: $0.baseAddress! + view * size, count: size) }
            }
        }
        data(desire).update(repeating: 0, count: 8)
        if hint != lastHint, hint != .none { data(desire)[hint.rawValue] = 1 }
        lastHint = hint
        // Every look has its own chain of impressions, each 0.2 s apart.
        let slots = Self.steps * looksPerStep, past = data(memory)
        ring.withUnsafeBufferPointer { r in
            for k in 0..<Self.steps { (past + k * n).update(from: r.baseAddress! + (head + k * looksPerStep) % slots * n, count: n) }
        }
        guard let seen = try? eyes.prediction(from: MLDictionaryFeatureProvider(dictionary: ["image": image])).featureValue(for: "seen")?.multiArrayValue,
              let out = try? planner.prediction(from: MLDictionaryFeatureProvider(dictionary: [
                "memory": memory, "state_desire_q": desires, "desire": desire, "traffic_convention": traffic, "action_t": delays, "seen": seen,
              ])).featureValue(for: "outputs")?.multiArrayValue, out.count == DrivingView.Layout.big.count else { return nil }
        var all = [Float](repeating: 0, count: out.count)
        out.withUnsafeBufferPointer(ofType: Float.self) { p in for i in 0..<all.count { all[i] = p[i] } }
        // A bad answer must not poison the memory it would go into.
        guard all.allSatisfy(\.isFinite) else { reset(); return nil }
        answer = all
        let from = DrivingView.Layout.big.memory, slot = head
        ring.withUnsafeMutableBufferPointer { r in for i in 0..<n { r[slot * n + i] = all[from + i] } }
        head = (head + 1) % slots
        // Hints are kept twenty to the second whatever the rate.
        let each = 4 / looksPerStep, q = data(desires), count = desires.count
        q.update(from: q + 8 * each, count: count - 8 * each)
        (q + count - 8 * each).update(repeating: 0, count: 8 * each)
        (q + count - 8).update(from: data(desire), count: 8)
        return all.withUnsafeBufferPointer { DrivingView($0, layout: .big, time: time) }
    }
}
