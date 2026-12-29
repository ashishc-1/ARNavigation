import CoreLocation
import MapKit

struct Maneuver: Equatable, Identifiable {
    enum Kind: Equatable {
        case straight, slightLeft, slightRight, left, right, uTurn, merge, roundabout, arrive

        /// The side it goes to, where the instruction says so.
        var told: Int? {
            switch self {
            case .left, .slightLeft: -1
            case .right, .slightRight: 1
            default: nil
            }
        }

        var symbol: String {
            switch self {
            case .straight: "arrow.up"
            case .slightLeft: "arrow.up.left"
            case .slightRight: "arrow.up.right"
            case .left: "arrow.turn.up.left"
            case .right: "arrow.turn.up.right"
            case .uTurn: "arrow.uturn.down"
            case .merge: "arrow.triangle.merge"
            case .roundabout: "arrow.triangle.2.circlepath"
            case .arrive: "flag.checkered"
            }
        }

        init(instruction: String, turnAngle: Double, isLast: Bool) {
            let t = instruction.lowercased()
            if isLast { self = .arrive }
            else if t.contains("u-turn") { self = .uTurn }
            else if t.contains("roundabout") || t.contains("traffic circle") { self = .roundabout }
            else if t.contains("turn left") { self = .left }
            else if t.contains("turn right") { self = .right }
            else if t.contains("merge") { self = .merge }
            else if t.contains("keep left") { self = .slightLeft }
            else if t.contains("keep right") { self = .slightRight }
            else {
                switch turnAngle {
                case ..<(-45): self = .left
                case ..<(-15): self = .slightLeft
                case ...15: self = .straight
                case ...45: self = .slightRight
                default: self = .right
                }
            }
        }
    }

    let id: Int
    let along: Double
    let instruction: String
    let kind: Kind
    /// Degrees it really turns, right positive, where there is a corner.
    var angle = 0.0

    /// What to show for it. A hairpin gets the bent arrow too, whatever the words are. The arrow is drawn for a turn to
    /// the left; `mirrored` turns it over.
    var sign: (name: String, mirrored: Bool) {
        let bent = kind == .uTurn || ((kind == .left || kind == .right) && abs(angle) >= 118)
        return bent ? ("arrow.uturn.down", angle > 0) : (kind.symbol, false)
    }

    /// Text after "onto"/"toward", used for the sign floating over the junction.
    var signText: String {
        if kind == .arrive { return "Destination" }
        for key in [" onto ", " toward ", " towards "] {
            if let r = instruction.range(of: key) { return String(instruction[r.upperBound...]) }
        }
        return instruction
    }
}

struct ActiveRoute {
    let path: RoutePath
    let maneuvers: [Maneuver]
    let expectedTime: TimeInterval

    /// `car` is where the car is by now, when the route was asked for from a place ahead of it.
    init?(_ route: MKRoute, from car: CLLocationCoordinate2D? = nil) {
        var steps = route.steps.map { ($0.polyline.coordinates, $0.instructions) }
        if let car, !steps.isEmpty { steps[0].0.insert(car, at: 0) }
        self.init(steps: steps,
                  expectedTime: route.expectedTravelTime, cornerRadius: 9)
    }

    /// MapKit puts each instruction at the END of its step's polyline.
    init?(steps: [(coordinates: [CLLocationCoordinate2D], instruction: String)], expectedTime: TimeInterval,
          cornerRadius: Double = 7) {
        guard let path = RoutePath(steps.flatMap(\.coordinates), cornerRadius: cornerRadius) else { return nil }
        var found: [Maneuver] = [], floor = 0.0
        let usable = steps.filter { $0.coordinates.count > 1 }
        for (i, step) in usable.enumerated() {
            let stepLength = RoutePath(step.coordinates)?.length ?? 0
            var along = min(path.length, floor + stepLength)
            let isLast = i == usable.count - 1
            if !isLast, let bend = Self.bend(near: along, after: floor, step.instruction, path) { along = bend }
            floor = min(path.length, floor + stepLength)
            guard !step.instruction.isEmpty || isLast else { continue }
            let turn = Geo.wrap180(path.bearing(at: along + 20) - path.bearing(at: along - 20))
            let kind = Maneuver.Kind(instruction: step.instruction, turnAngle: turn, isLast: isLast)
            found.append(Maneuver(id: i, along: along,
                                  instruction: step.instruction.isEmpty ? "Arrive at the destination" : step.instruction,
                                  kind: kind, angle: isLast ? 0 : RouteCorner(path, at: along, side: kind.told)?.angle ?? turn))
        }
        self.path = path
        self.maneuvers = found
        self.expectedTime = expectedTime
    }

    /// MapKit sometimes ends a step well past the corner itself; this finds the corner the instruction is about.
    private static func bend(near s: Double, after floor: Double, _ instruction: String, _ path: RoutePath) -> Double? {
        let t = instruction.lowercased(), side = t.contains("left") ? -1.0 : t.contains("right") ? 1.0 : 0
        guard side != 0, t.contains("turn") else { return nil }
        func turn(_ x: Double) -> Double { side * Geo.wrap180(path.bearing(at: x + 14) - path.bearing(at: x - 14)) }
        let spots = stride(from: max(floor + 5, s - 70), through: min(path.length - 15, s + 15), by: 1)
        guard turn(s) < 45, let best = spots.max(by: { turn($0) < turn($1) }), turn(best) > 45 else { return nil }
        return best
    }

    func nextManeuver(after along: Double) -> Maneuver? { maneuvers.first { $0.along > along } }
}

extension Maneuver {
    /// The side of the road to be on for it, -1 or 1. A way back round to the right begins on the right.
    var side: Int? { kind == .uTurn ? (angle > 0 ? 1 : -1) : kind.side }
}

extension MKPolyline {
    var coordinates: [CLLocationCoordinate2D] {
        var c = [CLLocationCoordinate2D](repeating: .init(), count: pointCount)
        getCoordinates(&c, range: NSRange(location: 0, length: pointCount))
        return c
    }
}
