import CoreLocation

enum Geo {
    static let metersPerDegree = 111_319.49

    /// East/north metres from `origin`; accurate for the few km around the car that matter here.
    static func offset(from origin: CLLocationCoordinate2D, to c: CLLocationCoordinate2D) -> (east: Double, north: Double) {
        let midLat = (origin.latitude + c.latitude) / 2 * .pi / 180
        return (wrap180(c.longitude - origin.longitude) * metersPerDegree * cos(midLat),
                (c.latitude - origin.latitude) * metersPerDegree)
    }

    static func coordinate(from origin: CLLocationCoordinate2D, east: Double, north: Double) -> CLLocationCoordinate2D {
        .init(latitude: origin.latitude + north / metersPerDegree,
              longitude: origin.longitude + east / (metersPerDegree * cos(origin.latitude * .pi / 180)))
    }

    static func distance(_ a: CLLocationCoordinate2D, _ b: CLLocationCoordinate2D) -> Double {
        let o = offset(from: a, to: b)
        return hypot(o.east, o.north)
    }

    /// Compass bearing in degrees, 0..<360.
    static func bearing(_ a: CLLocationCoordinate2D, _ b: CLLocationCoordinate2D) -> Double {
        let o = offset(from: a, to: b)
        return wrap360(atan2(o.east, o.north) * 180 / .pi)
    }

    static func wrap180(_ d: Double) -> Double {
        let r = (d + 180).truncatingRemainder(dividingBy: 360)
        return (r < 0 ? r + 360 : r) - 180
    }

    static func wrap360(_ d: Double) -> Double {
        let r = d.truncatingRemainder(dividingBy: 360)
        return r < 0 ? r + 360 : r
    }
}

/// A route polyline addressable by distance along it.
struct RoutePath {
    let coordinates: [CLLocationCoordinate2D]
    let cumulative: [Double]
    private let smooth: [CLLocationCoordinate2D]
    var length: Double { cumulative.last ?? 0 }

    init?(_ raw: [CLLocationCoordinate2D], cornerRadius: Double = 7) {
        var coords: [CLLocationCoordinate2D] = [], sums: [Double] = []
        for c in raw {
            guard let last = coords.last else { coords.append(c); sums.append(0); continue }
            let d = Geo.distance(last, c)
            if d > 0.05 { coords.append(c); sums.append(sums.last! + d) }
        }
        guard coords.count >= 2 else { return nil }
        coordinates = coords
        cumulative = sums
        let total = sums.last!
        smooth = Self.iron({ Self.point(at: $0, coords, sums) }, length: total, cornerRadius: cornerRadius)
    }

    private static func point(at distance: Double, _ coordinates: [CLLocationCoordinate2D], _ cumulative: [Double]) -> CLLocationCoordinate2D {
        let s = max(0, min(cumulative.last!, distance))
        var lo = 0, hi = cumulative.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if cumulative[mid] <= s { lo = mid } else { hi = mid }
        }
        let t = (s - cumulative[lo]) / (cumulative[lo + 1] - cumulative[lo]), a = coordinates[lo], b = coordinates[lo + 1]
        return .init(latitude: a.latitude + (b.latitude - a.latitude) * t, longitude: a.longitude + (b.longitude - a.longitude) * t)
    }

    func coordinate(at distance: Double) -> CLLocationCoordinate2D { Self.point(at: distance, coordinates, cumulative) }

    /// The route as a driver would steer it: map kinks ironed out, corners rounded.
    func smoothed(at s: Double) -> CLLocationCoordinate2D {
        let p = max(0, min(length, s)), i = min(Int(p), smooth.count - 2)
        let a = smooth[i], b = smooth[i + 1], t = min(1, p - Double(i))
        return .init(latitude: a.latitude + (b.latitude - a.latitude) * t, longitude: a.longitude + (b.longitude - a.longitude) * t)
    }

    /// Smooth line sampled every metre.
    private static func iron(_ at: (Double) -> CLLocationCoordinate2D, length: Double, cornerRadius: Double) -> [CLLocationCoordinate2D] {
        let n = max(2, Int(length.rounded(.up)) + 1)
        func direction(_ a: Double, _ b: Double) -> Double { Geo.bearing(at(max(0, a)), at(min(length, b))) }
        return (0..<n).map { i in
            let s = min(length, Double(i))
            // Real corners keep their shape; on open road the averaging is wide enough to hide map jogs.
            var bend = 0.0
            if s > 12, s < length - 12 { bend = abs(Geo.wrap180(direction(s + 6, s + 26) - direction(s - 26, s - 6))) }
            let open = max(0, min(1, (45 - bend) / 25))
            let r = min(cornerRadius + (max(cornerRadius, 20) - cornerRadius) * open, s, length - s)
            guard r > 0.1 else { return at(s) }
            var lat = 0.0, lon = 0.0, weight = 0.0
            for k in -8...8 {
                let u = Double(k) / 8, w = 1 - 0.75 * abs(u), c = at(s + r * u)
                lat += c.latitude * w; lon += c.longitude * w; weight += w
            }
            return .init(latitude: lat / weight, longitude: lon / weight)
        }
    }

    func bearing(at s: Double, span: Double = 4) -> Double {
        let a = max(0, min(s, length) - span), b = min(length, max(s, 0) + span)
        return Geo.bearing(smoothed(at: a), smoothed(at: b))
    }

    struct Match { var along: Double; var lateral: Double }

    /// Nearest point on the route, optionally limited to a stretch of it so that
    /// overlapping or parallel sections further on are not picked up.
    /// With `heading` given, a stretch that runs the other way is only taken when nothing else is near: at a U-turn the way
    /// back can lie right beside the way there, or on top of it.
    func nearest(to c: CLLocationCoordinate2D, within range: ClosedRange<Double>? = nil, heading: Double? = nil) -> Match? {
        var best: Match?, least = Double.infinity
        for i in 0..<(coordinates.count - 1) {
            if let range, cumulative[i + 1] < range.lowerBound || cumulative[i] > range.upperBound { continue }
            let a = Geo.offset(from: c, to: coordinates[i]), b = Geo.offset(from: c, to: coordinates[i + 1])
            let dx = b.east - a.east, dy = b.north - a.north
            let len2 = dx * dx + dy * dy
            let t = len2 > 0 ? max(0, min(1, -(a.east * dx + a.north * dy) / len2)) : 0
            let d = hypot(a.east + dx * t, a.north + dy * t)
            let against = heading.map { len2 > 1 && abs(Geo.wrap180(atan2(dx, dy) * 180 / .pi - $0)) > 110 } ?? false
            let cost = d + (against ? 25 : 0)
            if cost < least {
                least = cost
                best = Match(along: cumulative[i] + (cumulative[i + 1] - cumulative[i]) * t, lateral: d)
            }
        }
        return best
    }
}

/// Integrates the gyro between GPS fixes and eases toward the GPS course.
struct HeadingFilter {
    private(set) var heading: Double?
    /// Degrees still to be worked in from the last fixes.
    private var owed = 0.0
    /// Total turned according to the gyro alone, clockwise degrees; free of any correction.
    private(set) var turned = 0.0

    /// `yawRate` is radians/second, counter-clockwise positive about "up".
    mutating func integrate(yawRate: Double, dt: Double) {
        let step = -yawRate * dt * 180 / .pi
        turned += step
        guard let h = heading else { return }
        let ease = owed * (1 - exp(-dt / 0.8))
        owed -= ease
        heading = Geo.wrap360(h + step + ease)
    }

    mutating func correct(course: Double, gain: Double = 0.35) {
        guard let h = heading else { heading = Geo.wrap360(course); return }
        let error = Geo.wrap180(course - h - owed)
        if abs(error) > 60 { heading = Geo.wrap360(course); owed = 0 } else { owed += error * gain }
    }
}
