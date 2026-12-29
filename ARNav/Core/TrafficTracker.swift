import Foundation

/// Follows the vehicles ahead to estimate how fast each lane is moving. Rough by nature: one camera, no radar.
struct TrafficTracker {
    private struct Track { var id: Int; var history: [(time: Double, x: Double, distance: Double, own: Double)] }
    private var tracks: [Track] = []
    private var nextID = 0

    mutating func add(_ seen: [RoadReading.Vehicle], ownSpeed: Double, at time: Double) {
        tracks.removeAll { time - $0.history.last!.time > 0.8 }
        var free = Set(tracks.indices)
        for v in seen.sorted(by: { $0.distance < $1.distance }) {
            let match = free.min { cost(tracks[$0], v) < cost(tracks[$1], v) }
            if let m = match, cost(tracks[m], v) < 1 {
                free.remove(m)
                tracks[m].history.append((time, v.x, v.distance, ownSpeed))
                tracks[m].history.removeAll { time - $0.time > 2.5 }
            } else {
                tracks.append(Track(id: nextID, history: [(time, v.x, v.distance, ownSpeed)]))
                nextID += 1
            }
        }
    }

    private func cost(_ t: Track, _ v: RoadReading.Vehicle) -> Double {
        let last = t.history.last!
        return abs(v.x - last.x) / 1.6 + abs(v.distance - last.distance) / max(3, last.distance * 0.25)
    }

    /// Speed over the ground of the nearest measurable vehicle in a lane; 0 is the car's own lane, -1 one to the left.
    func speed(inLane lane: Int, layout: LaneLayout) -> Double? { nearest(inLane: lane, layout: layout).map { max(0, $0) } }

    /// Vehicles that stand still, metres right of the car, while the car drives past them: parked, or a queue in another lane.
    func standing(ownSpeed: Double) -> [Double] {
        guard ownSpeed > 5 else { return [] }
        return tracks.compactMap { t in
            guard let last = t.history.last, let first = t.history.first, last.time - first.time > 0.7, t.history.count >= 4 else { return nil }
            let speed = (last.distance - first.distance) / (last.time - first.time) + t.history.map(\.own).reduce(0, +) / Double(t.history.count)
            return abs(speed) < max(1.5, ownSpeed * 0.2) ? last.x : nil
        }
    }

    /// True when something in that lane is coming toward the car.
    func isOncoming(lane: Int, layout: LaneLayout) -> Bool { (nearest(inLane: lane, layout: layout) ?? 0) < -3 }

    private func nearest(inLane lane: Int, layout: LaneLayout) -> Double? {
        tracks.compactMap { t -> (distance: Double, speed: Double)? in
            guard let last = t.history.last, let first = t.history.first, last.time - first.time > 1.2, t.history.count >= 5,
                  last.distance < 50 else { return nil }
            let place = (last.x - layout.slope * last.distance - layout.center) / layout.width
            guard abs(place - Double(lane)) < 0.45 else { return nil }
            // Straight-line fit of the gap over time.
            let n = Double(t.history.count), mt = t.history.map(\.time).reduce(0, +) / n, md = t.history.map(\.distance).reduce(0, +) / n
            let top = t.history.reduce(0) { $0 + ($1.time - mt) * ($1.distance - md) }
            let bottom = t.history.reduce(0) { $0 + ($1.time - mt) * ($1.time - mt) }
            let own = t.history.map(\.own).reduce(0, +) / n
            return (last.distance, own + top / bottom)
        }.min { $0.distance < $1.distance }?.speed
    }
}

/// Decides which lane to suggest. The next turn always wins; faster traffic only matters when no turn is near.
struct LanePlanner {
    private(set) var advice: LaneAdvice?
    private var candidate: Int?
    private var since = 0.0
    private var supported = 0.0
    private var shownAt = 0.0
    private var weakSince: Double?
    private var quietUntil = 0.0
    private var leftClosedUntil = 0.0
    private var rightProvenAt = -Double.infinity
    private var turnCandidate: (advice: LaneAdvice, since: Double)?
    /// The turn for which it is too late to change lanes, and when that was last seen.
    private var tooLate: (turn: Double, time: Double)?

    static let gain = 3.0, confirm = 5.0, hold = 8.0, release = 4.0, rest = 20.0

    mutating func reset() { self = LanePlanner() }

    /// The car has just moved over a lane. Until the lanes around it have been read anew, no other is suggested.
    mutating func arrive() {
        guard var a = advice, a.reason == .turn, let n = a.lanes, n > 0 else { return }
        a.lanes = n - 1
        advice = a
        turnCandidate = nil
        settledUntil = arrivedAt + 6
    }
    private var arrivedAt = 0.0, settledUntil = -Double.infinity

    mutating func update(time: Double, maneuver: Maneuver?, distance: Double, speed: Double,
                         layout seen: LaneLayout?, traffic: TrafficTracker, turning: Int = 1) {
        var layout = seen
        arrivedAt = time
        if let l = seen, l.left > 0, traffic.isOncoming(lane: -1, layout: l) { leftClosedUntil = time + 10 }
        if time < leftClosedUntil { layout?.left = 0 }
        // Someone driving in it shows that the road on the right is a lane.
        if let l = seen, l.rightMaybe {
            if let v = traffic.speed(inLane: 1, layout: l), v > 5 { rightProvenAt = time }
            if time - rightProvenAt < 6 { layout?.right = 1; layout?.rightKnown = true }
        }
        // Once the line beside the car is solid it stays so up to the junction, also when it can no longer be read.
        if let m = maneuver, let side = m.side, let l = layout {
            if side < 0 ? l.leftBarred : l.rightBarred { tooLate = (m.along, time) }
            else if side < 0 ? l.left > 0 : l.right > 0 { tooLate = nil }
        }
        let late = tooLate.map { t in time - t.time < 20 && maneuver.map { abs($0.along - t.turn) < 1 } ?? false } ?? false
        if !late, var turn = LaneAdvice.advise(for: maneuver, distance: distance, speed: speed, layout: layout, turning: turning,
                                        stretch: advice?.reason == .turn ? 1.25 : 1) {
            // Mirror, signal, move: with less time than that before the turn, a move is not begun any more.
            if (turn.lanes ?? 0) > 0, (advice?.lanes ?? 0) == 0, distance < max(70, speed * 9) { turn.lanes = nil }
            candidate = nil
            weakSince = nil
            if time < settledUntil, let a = advice, a.reason == .turn, a.side == turn.side { turn.lanes = min(turn.lanes ?? 0, a.lanes ?? 0) }
            // A changed reading has to last a second before the suggestion changes.
            // A lane that turns out to carry oncoming traffic is dropped at once.
            let oncoming = time < leftClosedUntil && turn.side < 0 && (advice?.lanes ?? 0) > 0
            if advice?.reason != .turn || advice?.side != turn.side || oncoming { advice = turn; turnCandidate = nil }
            else if turn == advice { turnCandidate = nil }
            else if turnCandidate?.advice != turn { turnCandidate = (turn, time) }
            // Losing sight of the lines for a moment is no reason to change what was known.
            else if let c = turnCandidate, time - c.since > (turn.lanes == nil ? 12 : advice?.lanes == nil ? 0.5 : (turn.lanes ?? 0) > 0 ? 2 : 1.5) { advice = turn; turnCandidate = nil }
            return
        }
        if advice?.reason == .turn { advice = nil; quietUntil = time + 5 }

        // Close enough to a turn that changing lanes for speed would have to be undone.
        let nearTurn = maneuver?.side != nil && distance < max(600, speed * 45)
        guard let layout, !nearTurn, speed > 6 else {
            if advice != nil { advice = nil; quietUntil = time + Self.rest }
            candidate = nil
            return
        }
        let better = [-1, 1].filter { $0 < 0 ? layout.left > 0 : layout.right > 0 }.compactMap { side -> (Int, Double)? in
            guard let mine = traffic.speed(inLane: 0, layout: layout),
                  let other = traffic.speed(inLane: side, layout: layout), other - mine > Self.gain else { return nil }
            return (side, other - mine)
        }.max { $0.1 < $1.1 }?.0

        if let shown = advice {
            if better == shown.side { weakSince = nil } else if weakSince == nil { weakSince = time }
            if let w = weakSince, time - w > Self.release, time - shownAt > Self.hold { advice = nil; weakSince = nil; quietUntil = time + Self.rest }
            return
        }
        // Cars drop out of view for a moment all the time, so a short gap does not restart the count.
        guard let better else { if time - supported > 2 { candidate = nil }; return }
        supported = time
        if candidate != better { candidate = better; since = time }
        if time - since > Self.confirm, time > quietUntil {
            advice = LaneAdvice(side: better, lanes: 1, reason: .traffic)
            shownAt = time
        }
    }
}
