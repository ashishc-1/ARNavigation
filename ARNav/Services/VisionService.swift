import CoreImage
import CoreML
import CoreVideo

/// Runs the segmentation model on one frame at a time, entirely on the device.
final class VisionService {
    private let model: MLModel
    private let context = CIContext(options: [.cacheIntermediates: false])
    private var input: CVPixelBuffer?

    init?(model url: URL?) {
        let config = MLModelConfiguration()
        #if targetEnvironment(simulator)
        config.computeUnits = .cpuOnly
        #endif
        guard let url, let m = try? MLModel(contentsOf: url, configuration: config) else { return nil }
        model = m
        CVPixelBufferCreate(nil, RoadMask.side, RoadMask.side, kCVPixelFormatType_32BGRA,
                            [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &input)
    }

    func mask(_ frame: CVPixelBuffer) -> RoadMask? {
        guard let input else { return nil }
        let w = CGFloat(CVPixelBufferGetWidth(frame)), h = CGFloat(CVPixelBufferGetHeight(frame)), n = CGFloat(RoadMask.side)
        context.render(CIImage(cvPixelBuffer: frame).transformed(by: .init(scaleX: n / w, y: n / h)), to: input)
        guard let features = try? MLDictionaryFeatureProvider(dictionary: ["image": input]),
              let out = try? model.prediction(from: features).featureValue(for: "semanticPredictions")?.multiArrayValue,
              out.dataType == .int32, out.count == RoadMask.side * RoadMask.side else { return nil }
        var labels = [UInt8](repeating: 0, count: out.count)
        let row = out.strides[0].intValue
        out.withUnsafeBufferPointer(ofType: Int32.self) { p in
            for y in 0..<RoadMask.side {
                for x in 0..<RoadMask.side { labels[y * RoadMask.side + x] = UInt8(clamping: p[y * row + x]) }
            }
        }
        return RoadMask(labels: labels)
    }

    /// Lit traffic lamps in a frame.
    static func lamps(_ frame: CVPixelBuffer, _ mask: RoadMask, horizon: Double) -> [Lamp] {
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        guard CVPixelBufferGetPlaneCount(frame) == 2, let yb = CVPixelBufferGetBaseAddressOfPlane(frame, 0), let cb = CVPixelBufferGetBaseAddressOfPlane(frame, 1) else { return [] }
        let luma = yb.assumingMemoryBound(to: UInt8.self), chroma = cb.assumingMemoryBound(to: UInt8.self)
        let ys = CVPixelBufferGetBytesPerRowOfPlane(frame, 0), cs = CVPixelBufferGetBytesPerRowOfPlane(frame, 1)
        let w = CVPixelBufferGetWidth(frame), h = CVPixelBufferGetHeight(frame)
        return LampReader.read(mask, size: CGSize(width: w, height: h), horizon: horizon) { x, y in
            guard x >= 0, y >= 0, x < w, y < h else { return nil }
            let l = 1.164 * (Double(luma[y * ys + x]) - 16), i = y / 2 * cs + x / 2 * 2, u = Double(chroma[i]) - 128, v = Double(chroma[i + 1]) - 128
            func fit(_ a: Double) -> Double { max(0, min(255, a)) }
            return (fit(l + 1.793 * v), fit(l - 0.213 * u - 0.533 * v), fit(l + 2.112 * u))
        }
    }

    /// Reads the road from a frame and its mask. `pose` is the camera pose believed at the time.
    /// Also returns the vehicle cover the renderer uses to hide the path behind cars.
    static func read(_ frame: CVPixelBuffer, _ mask: RoadMask, pose: CameraPose, focal: Double,
                     straight: Bool, reach: Int, hood: HoodLine, path: [LinePoint] = [],
                     corner: [(shift: Double, line: [LinePoint])] = [], settled: RoadMask? = nil, paint: Bool = false, time: Double) -> (reading: RoadReading, cover: [UInt8]) {
        let mask = mask.isBroken ? settled ?? mask : mask
        let size = CGSize(width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame))
        var projector = GroundProjector(viewSize: size, focal: focal, pose: pose)
        CVPixelBufferLockBaseAddress(frame, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(frame, .readOnly) }
        var reading = RoadReading()
        if CVPixelBufferGetPlaneCount(frame) == 2,
           let yp = CVPixelBufferGetBaseAddressOfPlane(frame, 0), let cp = CVPixelBufferGetBaseAddressOfPlane(frame, 1) {
            let luma = yp.assumingMemoryBound(to: UInt8.self), chroma = cp.assumingMemoryBound(to: UInt8.self)
            let ys = CVPixelBufferGetBytesPerRowOfPlane(frame, 0), cs = CVPixelBufferGetBytesPerRowOfPlane(frame, 1)
            let w = Int(size.width), h = Int(size.height)
            reading = RoadReader.read(mask, projector: projector, straight: straight, reach: reach) { p in
                let x = Int(p.x), y = Int(p.y)
                guard x >= 0, y >= 0, x < w, y < h else { return nil }
                return (Double(luma[y * ys + x]), Double(chroma[y / 2 * cs + x / 2 * 2]))
            }
            if paint {
                reading.paint = PicturePlace.look(projector) { p in
                    let x = Int(p.x), y = Int(p.y)
                    guard x >= 0, y >= 0, x < w, y < h, let c = mask.label(p, in: size), RoadMask.isSurface(c) else { return .nan }
                    return Float(luma[y * ys + x])
                }
            }
            // Measured with the very angle the bar will be drawn with, so that the two meet in the picture.
            (reading.stopLines, reading.stopFaces, reading.stopClear) = StopLineReader.read(path, mask, projector) { p in
                let x = Int(p.x), y = Int(p.y)
                return x >= 0 && y >= 0 && x < w && y < h ? Double(luma[y * ys + x]) : nil
            }
        }
        reading.time = time
        reading.view = RoadView(mask: settled ?? mask, projector: projector)
        if let p = reading.pitch { projector.pose.pitch = p }
        reading.exitShift = RoadReader.chooseCorner(corner, mask, projector)
        reading.focal = focal
        reading.middle = Double(size.width) / 2
        reading.hood = hood.middle.map { ($0 - 0.5) * Double(size.height) / focal }
        let level = projector.project(right: 0, forward: 2000).map { Double($0.y) } ?? Double(size.height) / 2
        reading.lamps = lamps(frame, mask, horizon: level)
        if !path.isEmpty {
            reading.sightEnd = RoadReader.sightEnd(of: path, mask, projector)
            reading.sightChecked = true
        }
        reading.outlines = RoadReader.outlines(mask, projector, hood: hood)
        let cover = RoadReader.cover(settled ?? mask, projector, hood: hood)
        reading.cutAt = RoadReader.cut(of: path, cover, projector)
        reading.carAt = RoadReader.cut(of: path, cover, projector, carsOnly: true)
        return (reading, cover)
    }
}
