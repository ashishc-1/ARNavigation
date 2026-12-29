import MapKit
import UIKit

/// Apple's satellite pictures of the junctions about to be driven through, straight from above and north up. Each is
/// fetched once, as a still, so moving over it costs no more than moving any other picture.
@MainActor
final class OverheadPictures {
    static let shared = OverheadPictures()

    /// A square piece of ground.
    struct Spot: Hashable {
        var latitude, longitude, metres: Double
        /// Points along one side; three times as many pixels at most.
        var points: Int
        var centre: CLLocationCoordinate2D { .init(latitude: latitude, longitude: longitude) }
    }

    struct Picture {
        let image: CGImage
        /// Metres along one side of the picture as it was delivered, which can be more than asked for.
        let metres: Double
        /// A drawn street map in place of the satellite picture.
        let drawn: Bool
    }

    private(set) var pictures: [Spot: Picture] = [:]
    private var running: [Spot: (job: MKMapSnapshotter, since: Double, satellite: Bool)] = [:]
    /// When to ask again after a failure.
    private var retry: [Spot: Double] = [:]
    private var users: [ObjectIdentifier: [Spot]] = [:]

    /// Fetches what is missing and forgets what no view needs any more.
    func want(_ spots: [Spot], for user: AnyObject) {
        let now = CACurrentMediaTime()
        users[ObjectIdentifier(user)] = spots.isEmpty ? nil : spots
        let all = Set(users.values.joined())
        for (s, r) in running where !all.contains(s) { r.job.cancel(); running[s] = nil }
        // On a bad connection the map service can take for ever to say no.
        for (s, r) in running where now - r.since > 10 { r.job.cancel(); finish(s, r.job, nil, r.satellite) }
        pictures = pictures.filter { all.contains($0.key) }
        retry = retry.filter { all.contains($0.key) }
        for s in spots where running[s] == nil && (pictures[s]?.drawn ?? true) && now > retry[s] ?? 0 { fetch(s, satellite: true) }
    }

    /// True once there is a picture, or it is clear that there will not be one soon.
    func settled(_ s: Spot) -> Bool { pictures[s] != nil || retry[s] != nil && running[s] == nil }

    private func fetch(_ s: Spot, satellite: Bool) {
        let o = MKMapSnapshotter.Options(), k = MKMapPointsPerMeterAtLatitude(s.latitude) * s.metres, c = MKMapPoint(s.centre)
        o.mapRect = MKMapRect(x: c.x - k / 2, y: c.y - k / 2, width: k, height: k)
        o.size = CGSize(width: s.points, height: s.points)
        o.traitCollection = UITraitCollection { $0.displayScale = 2; $0.userInterfaceStyle = .dark }
        if satellite {
            o.preferredConfiguration = MKImageryMapConfiguration(elevationStyle: .flat)
        } else {
            let plain = MKStandardMapConfiguration(elevationStyle: .flat, emphasisStyle: .muted)
            plain.pointOfInterestFilter = .excludingAll
            o.preferredConfiguration = plain
        }
        let job = MKMapSnapshotter(options: o)
        running[s] = (job, CACurrentMediaTime(), satellite)
        job.start(with: .global(qos: .utility)) { [weak self] shot, _ in
            // Measured on the picture itself: very close up the map service widens the view on its own.
            let picture = shot.flatMap { shot -> Picture? in
                let side = shot.image.size.width, far = Geo.coordinate(from: s.centre, east: s.metres / 4, north: 0)
                let scale = hypot(shot.point(for: far).x - shot.point(for: s.centre).x, shot.point(for: far).y - shot.point(for: s.centre).y) / (s.metres / 4)
                guard scale > 0, let image = shot.image.cgImage.flatMap({ Self.prepared($0, dim: satellite ? 0.24 : 0) }) else { return nil }
                return Picture(image: image, metres: side / scale, drawn: !satellite)
            }
            DispatchQueue.main.async { self?.finish(s, job, picture, satellite) }
        }
    }

    private func finish(_ s: Spot, _ job: MKMapSnapshotter, _ picture: Picture?, _ satellite: Bool) {
        guard running[s]?.job === job else { return }
        running[s] = nil
        if let picture { pictures[s] = picture }
        if picture == nil || !satellite { retry[s] = CACurrentMediaTime() + 6 } else { retry[s] = nil }
        // No satellite picture: the street map is often still there without a network.
        if picture == nil, satellite, pictures[s] == nil { fetch(s, satellite: false) }
    }

    /// Takes the glare off, fades the rim so that a sharp picture lies on a coarser one without a seam, and unpacks it
    /// so that showing it for the first time does not hold up a frame. Nil for a picture with nothing on it.
    nonisolated private static func prepared(_ image: CGImage, dim: Double) -> CGImage? {
        guard hasContent(image) else { return nil }
        let w = image.width, h = image.height, all = CGRect(x: 0, y: 0, width: w, height: h), space = CGColorSpaceCreateDeviceRGB()
        guard let ctx = CGContext(data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 0, space: space,
                                  bitmapInfo: CGImageAlphaInfo.premultipliedFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue) else { return nil }
        ctx.draw(image, in: all)
        ctx.setFillColor(CGColor(red: 0.02, green: 0.04, blue: 0.09, alpha: dim))
        ctx.fill(all)
        ctx.setBlendMode(.destinationOut)
        let rim = CGFloat(w) * 0.08
        guard let fade = CGGradient(colorsSpace: space, colors: [CGColor(gray: 0, alpha: 1), CGColor(gray: 0, alpha: 0)] as CFArray, locations: [0, 1]) else { return nil }
        let W = CGFloat(w), H = CGFloat(h)
        for (a, b) in [(CGPoint(x: 0, y: 0), CGPoint(x: rim, y: 0)), (CGPoint(x: W, y: 0), CGPoint(x: W - rim, y: 0)),
                       (CGPoint(x: 0, y: 0), CGPoint(x: 0, y: rim)), (CGPoint(x: 0, y: H), CGPoint(x: 0, y: H - rim))] {
            ctx.drawLinearGradient(fade, start: a, end: b, options: [])
        }
        return ctx.makeImage()
    }

    /// How yellow the ground is on either side of a stretch of the route, a row for every half metre.
    nonisolated static func yellow(in p: Picture, around centre: CLLocationCoordinate2D, along path: RoutePath, _ stretch: ClosedRange<Double>) -> [[Double]] {
        guard let data = p.image.dataProvider?.data, let bytes = CFDataGetBytePtr(data) else { return [] }
        let w = p.image.width, h = p.image.height, row = p.image.bytesPerRow, scale = Double(w) / p.metres
        return stride(from: stretch.lowerBound, through: stretch.upperBound, by: 0.5).compactMap { s in
            let o = Geo.offset(from: centre, to: path.smoothed(at: s)), a = path.bearing(at: s) * .pi / 180
            var out: [Double] = []
            for d in CentreLine.offsets {
                let x = Int(Double(w) / 2 + (o.east + cos(a) * d) * scale), y = Int(Double(h) / 2 - (o.north - sin(a) * d) * scale)
                guard x >= 0, y >= 0, x < w, y < h else { return nil }
                let q = bytes + y * row + x * 4
                out.append((Double(q[2]) + Double(q[1])) / 2 - Double(q[0]))
            }
            return out
        }
    }

    /// Without a network the map service may hand back an empty sheet. Real ground is never one flat colour.
    nonisolated static func hasContent(_ image: CGImage) -> Bool {
        let n = 24
        var small = [UInt8](repeating: 0, count: n * n)
        let drawn = small.withUnsafeMutableBytes { p -> Bool in
            guard let ctx = CGContext(data: p.baseAddress, width: n, height: n, bitsPerComponent: 8, bytesPerRow: n,
                                      space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
            ctx.interpolationQuality = .medium
            ctx.draw(image, in: CGRect(x: 0, y: 0, width: n, height: n))
            return true
        }
        guard drawn else { return true }
        let mean = small.reduce(0) { $0 + Double($1) } / Double(small.count)
        return small.reduce(0) { $0 + pow(Double($1) - mean, 2) } / Double(small.count) > 6
    }
}
