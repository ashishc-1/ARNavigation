import Foundation

/// Decides when the view from above is on screen, at which side, and how much road it shows. Nothing here draws or
/// loads anything, and it only ever gets to know the present moment.
struct TurnPreview {
    /// A place where the driver has to do something, in metres along the route.
    struct Turn: Equatable {
        var at: Double
        /// Where the new road has been reached.
        var end: Double
        /// -1 left, 1 right.
        var side: Int
        /// True for a real corner, false for a fork or an exit, which the car takes at speed.
        var sharp: Bool
    }

    /// What is on show. It stays set while the panel glides out, so the picture does not change under way.
    private(set) var turn: Turn?
    private(set) var isShown = false
    /// The side of the screen: -1 left, 1 right. Away from the turn, because the line swings toward it.
    private(set) var side = 1
    /// Metres of road ahead of the car that should fit in the panel.
    private(set) var reach = 240.0
    /// Where along the route the arrow head sits.
    private(set) var tip = 0.0
    /// True once it moves along with the car instead of marking the turn.
    private(set) var tipRuns = false
    /// The turns whose pictures are needed now or in a moment.
    private(set) var wanted: [Turn] = []

    /// Set where the panel can only be at one side.
    var onlySide: Int?

    private(set) var turns: [Turn] = []
    private var wantedSince: Double?, settledSince: Double?, strayedSince: Double?
    private var changedAt = -Double.infinity

    /// Early enough to be of use at any speed: 11 seconds, and never less than 150 metres.
    static func early(_ speed: Double) -> Double { max(150, speed * 11) }
    /// How long to hold back for a picture that is still loading.
    static let patience = 2.5

    mutating func begin(_ turns: [Turn]) {
        self.turns = turns.sorted { $0.at < $1.at }
        settledSince = nil
        wanted = []
        // A new route while the panel is up: the next update picks up its first turn, or lets the panel go.
        rerouted = isShown
    }
    private var rerouted = false

    mutating func end() {
        turns = []
        wanted = []
        rerouted = false
        hide(at: changedAt)
    }

    /// `offBy` is how many degrees the car points away from the road it should be on.
    /// `ready` tells whether the picture for a turn has been loaded, or is not going to be.
    mutating func update(time: Double, along: Double, speed: Double, offBy: Double, onRoute: Bool, ready: (Turn) -> Bool) {
        let early = Self.early(speed), next = turns.first { $0.end > along }
        wanted = Array(turns.filter { $0.end + 60 > along && $0.at - along < early + max(150, speed * 12) }.prefix(2))
        strayedSince = onRoute ? nil : strayedSince ?? time
        if rerouted {
            rerouted = false
            if let next, next.at - along < early * 1.3 { turn = next } else { hide(at: time) }
        }
        if isShown, let now = turn {
            let settled = along - now.end > max(12, speed * 1.2) && offBy < 14
            settledSince = settled ? settledSince ?? time : nil
            if let s = strayedSince, time - s > 4 {
                hide(at: time)
            } else if side == now.side, along > now.at - 8 {
                // The line now runs behind the panel, and which way to go is clear.
                hide(at: time)
            } else if let s = settledSince, time - s > 0.8 {
                settledSince = nil
                // With the next turn close there is no point in leaving, unless that one is better seen from the other side.
                if let next, next.at - along < early + speed * 6, place(for: next) == side || next.at - now.end < 70 {
                    turn = next
                } else { hide(at: time) }
            }
        } else if !isShown, onRoute, let next, next.at - along < early, next.at - along > 12, time - changedAt > 0.7 {
            // Better a moment later than with an empty picture.
            let since = wantedSince ?? time
            wantedSince = since
            if ready(next) || time - since > Self.patience {
                turn = next
                side = place(for: next)
                isShown = true
                changedAt = time
            }
        } else { wantedSince = nil }
        guard isShown, let turn else { return }
        reach = Self.reach(to: turn, along: along, speed: speed)
        // Two turns in quick succession are one manoeuvre: the arrow comes after the second.
        var last = turn
        for t in turns where t.at > last.at && t.at - last.end < 45 { last = t }
        // Once through, the line runs on ahead of the car until the panel leaves.
        let rest = last.end + (last.sharp ? 18 : 45), ahead = along + reach * 0.62
        tip = max(rest, ahead)
        tipRuns = ahead > rest
    }

    private func place(for t: Turn) -> Int { onlySide ?? (t.side == 0 ? 1 : -t.side) }

    private mutating func hide(at time: Double) {
        if isShown { changedAt = time }
        isShown = false
        wantedSince = nil
        settledSince = nil
        strayedSince = nil
    }

    /// Both the car and the way out of the junction stay in view; near the junction, no closer than what the car
    /// covers in the next seconds.
    static func reach(to turn: Turn, along: Double, speed: Double) -> Double {
        let least = max(58, min(115, 38 + speed * (turn.sharp ? 1.6 : 2.5)))
        return max(least, min(240, turn.end + (turn.sharp ? 24 : 50) - along))
    }

    /// The places on a route worth a look from above: turns, forks and exits, but not a road that merely changes its name.
    static func turns(on route: ActiveRoute) -> [Turn] {
        route.maneuvers.compactMap { m in
            let text = m.instruction.lowercased()
            let angle = Geo.wrap180(route.path.bearing(at: m.along + 25) - route.path.bearing(at: m.along - 20))
            let bySign = angle < 0 ? -1 : 1
            let side: Int
            switch m.kind {
            case .left, .slightLeft: side = -1
            case .uTurn: side = (RouteCorner(route.path, at: m.along)?.angle ?? -1) < 0 ? -1 : 1
            case .right, .slightRight: side = 1
            case .roundabout: side = bySign
            case .straight, .merge:
                guard ["exit", "ramp", "keep", "fork"].contains(where: text.contains) else { return nil }
                side = text.contains("left") ? -1 : text.contains("right") ? 1 : bySign
            case .arrive: return nil
            }
            let corner = RouteCorner(route.path, at: m.along, side: m.kind.told)
            return Turn(at: m.along, end: max(m.along + 6, corner?.end ?? 0), side: side, sharp: corner != nil || m.kind == .uTurn || m.kind == .roundabout)
        }
    }
}
