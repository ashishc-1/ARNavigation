import CoreVideo
import Metal
import QuartzCore

/// Runs the vision model on the newest camera frame whenever it is free, and keeps the latest answer.
@MainActor
final class RoadWatcher {
    static let shared = RoadWatcher()
    static let device = MTLCreateSystemDefaultDevice()

    /// Vehicles in the picture, for hiding the path behind them.
    private(set) var cars: MTLTexture?
    /// Milliseconds spent on the last frame.
    private(set) var cost = 0.0
    private var updated = 0.0
    private let queue = DispatchQueue(label: "arnav.vision", qos: .userInitiated)
    private var busy = false
    private var generation = 0
    nonisolated(unsafe) private var vision: VisionService?
    nonisolated(unsafe) private var loaded = false
    nonisolated(unsafe) private var hood = HoodLine()
    nonisolated(unsafe) private var keeper = MaskKeeper()

    /// The mask is only trusted while it is fresh.
    var freshCars: MTLTexture? { CACurrentMediaTime() - updated < 1 ? cars : nil }

    /// Loading takes a few seconds, so it is done when the app opens rather than on the first frame of a drive.
    func prepare() { queue.async { self.loadModel() } }

    nonisolated private func loadModel() {
        guard !loaded else { return }
        loaded = true
        let begun = CACurrentMediaTime()
        vision = VisionService(model: Bundle.main.url(forResource: "RoadSegmentation", withExtension: "mlmodelc"))
        // The first run is slow too, so get it over with on a blank picture.
        var blank: CVPixelBuffer?
        CVPixelBufferCreate(nil, 640, 480, kCVPixelFormatType_32BGRA, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &blank)
        if let blank { _ = vision?.mask(blank) }
        NSLog("ARNav vision model %@ in %.1f s", vision == nil ? "failed to load" : "ready", CACurrentMediaTime() - begun)
    }

    func reset() {
        generation += 1
        cars = nil
        queue.async { self.hood = HoodLine(); self.keeper.reset() }
    }

    func watch(_ frame: CVPixelBuffer, pose: CameraPose, focal: Double, facing: Double, straight: Bool, reach: Int, path: [LinePoint],
               corner: [(shift: Double, line: [LinePoint])], paint: Bool = false, time: Double,
               done: @escaping @MainActor (RoadReading) -> Void) {
        guard !busy else { return }
        busy = true
        let run = generation
        nonisolated(unsafe) let frame = frame
        queue.async {
            self.loadModel()
            let begun = CACurrentMediaTime()
            guard let mask = self.vision?.mask(frame) else {
                DispatchQueue.main.async { self.busy = false }
                return
            }
            self.hood.add(mask)
            let result = VisionService.read(frame, mask, pose: pose, focal: focal, straight: straight, reach: reach, hood: self.hood, path: path, corner: corner, settled: self.keeper.settle(mask, facing: facing, focal: focal / Double(CVPixelBufferGetWidth(frame))), paint: paint, time: time)
            let texture = Self.texture(result.cover)
            let cost = (CACurrentMediaTime() - begun) * 1000
            DispatchQueue.main.async {
                self.busy = false
                guard run == self.generation else { return }
                self.cars = texture
                self.cost = cost
                self.updated = CACurrentMediaTime()
                done(result.reading)
            }
        }
    }

    nonisolated private static func texture(_ cover: [UInt8]) -> MTLTexture? {
        let n = RoadMask.side
        let d = MTLTextureDescriptor.texture2DDescriptor(pixelFormat: .rgba8Unorm, width: n, height: n, mipmapped: false)
        let t = device?.makeTexture(descriptor: d)
        cover.withUnsafeBytes { t?.replace(region: MTLRegionMake2D(0, 0, n, n), mipmapLevel: 0, withBytes: $0.baseAddress!, bytesPerRow: n * 4) }
        return t
    }
}
