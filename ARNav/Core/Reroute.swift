import CoreLocation

/// Choosing a new route while driving. Apple Maps cannot be told which way the car is going, and asked from where the car
/// is it likes to send it straight back: a turn round in the middle of the road to get the turn just missed after all.
enum Reroute {
    /// Where to ask from: a little ahead of the car, so that the answer goes on from there and is not already behind it.
    static func start(from car: CLLocationCoordinate2D, heading: Double, speed: Double) -> CLLocationCoordinate2D {
        let a = heading * .pi / 180, d = max(35, min(120, speed * 4))
        return Geo.coordinate(from: car, east: d * sin(a), north: d * cos(a))
    }

    /// Metres from the car within which no route may turn back.
    static let onward = 90.0

    /// The first one that goes on the way the car is going. Nil if all of them turn it round at once.
    static func best(_ routes: [ActiveRoute], heading: Double) -> ActiveRoute? {
        routes.first { r in
            !r.maneuvers.contains { $0.kind == .uTurn && $0.along < onward }
                && !stride(from: 4, to: min(onward, r.path.length - 4), by: 6).contains { abs(Geo.wrap180(r.path.bearing(at: $0) - heading)) > 125 }
        }
    }
}
