import CoreVideo
import QuartzCore

/// Picks frames twenty times a second, whatever the camera's own rate.
struct FramePacer {
    private var due = -Double.infinity

    mutating func take(_ time: Double, period: Double = 0.05, half: Double = 1.0 / 60) -> Bool {
        // A jump in time, back or far ahead, starts the rhythm afresh.
        if time < due - 1 || time > due + 0.5 { due = time }
        guard time >= due - half else { return false }
        due += period
        return true
    }
}

/// How the driving model is doing on this device.
struct DrivingSpeed: Equatable {
    var name = "", milliseconds = 0.0, slowest = 0.0, looks = 0.0
    var heat = ProcessInfo.ThermalState.nominal

    var text: String {
        guard looks > 0 else { return "Loading the driving model…" }
        let warmth = switch heat { case .nominal: "cool"; case .fair: "warm"; case .serious: "hot"; default: "very hot" }
        return String(format: "%@ · %.0f ms (slowest %.0f) · %.0f looks/s · %@", name, milliseconds, slowest, looks, warmth)
    }
}

#if targetEnvironment(simulator)
/// The simulator has no Neural Engine, so there the large model cannot keep up. For the recorded demo drives it answers from
/// a file instead: what the very same model said to the very same pictures when the Mac ran it beforehand
/// (`bench/tools/saveall.sh`). An iPhone always runs it live.
final class SavedBrain: DrivingBrain {
    let name = "openpilot 1.0 (played back)", period = 0.1
    private static let row = 2066
    private let all: [Float]

    init?(_ recording: String) {
        let project = URL(fileURLWithPath: #filePath).deletingLastPathComponent().deletingLastPathComponent().deletingLastPathComponent()
        guard let d = try? Data(contentsOf: project.appendingPathComponent("bench/told/\(recording).bin")), d.count > Self.row * 4 else { return nil }
        all = d.withUnsafeBytes { Array($0.bindMemory(to: Float.self)) }
    }
    func reset() {}
    func keepLeftTraffic() {}
    func look(_ frame: CVPixelBuffer, pose: CameraPose, focal: Double, speed: Double, hint: DrivingView.Hint, time: Double) -> DrivingView? {
        // Never an answer to a later picture than this one.
        let k = Int((time + 0.001) / period)
        guard k >= 0, (k + 1) * Self.row <= all.count else { return nil }
        let o = Array(all[k * Self.row..<(k + 1) * Self.row]) + [Float](repeating: 0, count: DrivingView.Layout.big.count - Self.row)
        return o.withUnsafeBufferPointer { DrivingView($0, layout: .big, time: time) }
    }
}
#endif

/// Keeps a driving model running on the live picture. The small one is ready at once; the large one takes over when it
/// has loaded and has seen enough of the road to know what is going on.
@MainActor
final class DrivingWatcher: ObservableObject {
    static let shared = DrivingWatcher()
    @Published private(set) var speed = DrivingSpeed()
    private(set) var cost = 0.0
    private let queue = DispatchQueue(label: "arnav.driving", qos: .userInteractive)
    private let loading = DispatchQueue(label: "arnav.driving.load", qos: .utility)
    private var pacer = FramePacer(), period = 0.05
    private var waiting = 0
    private var generation = 0
    private var costs: [(time: Double, cost: Double)] = []
    nonisolated(unsafe) private var small: DrivingBrain?
    nonisolated(unsafe) private var big: BigDrivingModel?
    nonisolated(unsafe) private var bigLooks = 0
    nonisolated(unsafe) private var loaded = false
    nonisolated(unsafe) private var saved: DrivingBrain?

    /// A recorded drive begins, or with nil ends.
    func play(_ recording: String?) {
        #if targetEnvironment(simulator)
        queue.async { self.saved = recording.flatMap(SavedBrain.init) }
        #endif
    }

    func prepare() {
        queue.async { self.load() }
        #if !targetEnvironment(simulator)
        // Ten looks a second draw the same line as twenty did in tests, for half the heat.
        // The simulator has no Neural Engine, and without it the large model is far too slow to keep up.
        loading.async {
            let begun = CACurrentMediaTime()
            let m = BigDrivingModel(eyes: Bundle.main.url(forResource: "SpringbokEyes", withExtension: "mlmodelc"),
                                    planner: Bundle.main.url(forResource: "SpringbokPlanner", withExtension: "mlmodelc"), looksPerStep: 2)
            if let m { Self.warm(m) }
            NSLog("ARNav large driving model %@ in %.1f s", m == nil ? "failed to load" : "ready", CACurrentMediaTime() - begun)
            self.queue.async { self.big = m; self.bigLooks = 0 }
        }
        #endif
    }

    /// The first run is slow, so get it over with on a blank picture.
    nonisolated private static func warm(_ model: DrivingBrain) {
        var blank: CVPixelBuffer?
        CVPixelBufferCreate(nil, 640, 480, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &blank)
        if let blank { _ = model.look(blank, pose: CameraPose(), focal: 500, speed: 0, hint: .none, time: 0) }
        model.reset()
    }

    nonisolated private func load() {
        guard !loaded else { return }
        loaded = true
        let begun = CACurrentMediaTime()
        small = DrivingModel(model: Bundle.main.url(forResource: "DrivingNet", withExtension: "mlmodelc"))
        if let small { Self.warm(small) }
        NSLog("ARNav driving model %@ in %.1f s", small == nil ? "failed to load" : "ready", CACurrentMediaTime() - begun)
    }

    func reset() {
        generation += 1
        pacer = FramePacer()
        costs = []
        queue.async { self.small?.reset(); self.big?.reset(); self.bigLooks = 0 }
    }

    /// `mounting` comes back with the answer, because the answer only makes sense together with it.
    func watch(_ frame: CVPixelBuffer, mounting: CameraPose, focal: Double, speed: Double, hint: DrivingView.Hint, time: Double,
               done: @escaping @MainActor (DrivingView, CameraPose) -> Void) {
        // Falling behind, it is better to miss a frame than to answer late.
        guard pacer.take(time, period: period), waiting < 2 else { return }
        waiting += 1
        let run = generation
        nonisolated(unsafe) let frame = frame
        queue.async {
            self.load()
            func look(_ m: DrivingBrain) -> DrivingView? { m.look(frame, pose: mounting, focal: focal, speed: speed, hint: hint, time: time) }
            let begun = CACurrentMediaTime()
            var view = self.big.flatMap(look) ?? self.saved.flatMap(look)
            let cost = (CACurrentMediaTime() - begun) * 1000, large = view != nil
            if large { self.bigLooks += 1 }
            // Its first second and a half is spent getting its bearings.
            let trusted = large && Double(self.bigLooks) * (self.big?.period ?? self.saved?.period ?? 0.05) > 1.5
            var used = self.big?.name ?? self.saved?.name ?? "", spent = cost
            if !trusted, let small = self.small {
                let from = CACurrentMediaTime()
                view = look(small)
                used = small.name
                spent = (CACurrentMediaTime() - from) * 1000
            }
            // Too slow or too hot: look less often. Nothing the model needs is lost by that.
            let heat = ProcessInfo.processInfo.thermalState
            if trusted, let big = self.big {
                self.slowness = cost > big.period * 750 ? self.slowness + 1 : max(0, self.slowness - 1)
                let want = heat == .critical || heat == .serious ? 1 : 2
                if self.slowness > 15 { self.slowness = 0; big.slowDown(to: max(1, big.looksPerStep / 2)) } else { big.slowDown(to: want) }
            }
            let next = trusted ? self.big?.period ?? self.saved?.period ?? 0.05 : 0.05
            DispatchQueue.main.async {
                self.waiting -= 1
                self.period = next
                guard run == self.generation, let view else { return }
                self.cost = spent
                self.note(used, spent, heat)
                done(view, mounting)
            }
        }
    }

    nonisolated(unsafe) private var slowness = 0

    private func note(_ name: String, _ cost: Double, _ heat: ProcessInfo.ThermalState) {
        let now = CACurrentMediaTime()
        if name != speed.name { costs = [] }
        costs.append((now, cost))
        costs.removeAll { now - $0.time > 5 }
        guard costs.count % 10 == 0, let first = costs.first, now > first.time else { return }
        speed = DrivingSpeed(name: name, milliseconds: costs.map(\.cost).reduce(0, +) / Double(costs.count),
                             slowest: costs.map(\.cost).max() ?? 0, looks: Double(costs.count - 1) / (now - first.time), heat: heat)
    }
}
