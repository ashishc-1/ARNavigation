import CoreLocation
import CoreVideo
import simd

/// Everything a view needs to draw one frame.
struct RenderState {
    var car: CLLocationCoordinate2D
    var heading: Double
    var along: Double
    var path: RoutePath?
    var maneuver: Maneuver?
    var pose: CameraPose
    var profile = RoadProfile.flat
    var lanes: LaneLayout?
    var advice: LaneAdvice?
    var speed = 0.0
    /// The line to draw, already steadied. Nil until there is enough to go on.
    var line: RoadLine?
    /// The band as wide as the car around it, which moves far less.
    var band: RoadLine?
    /// The line fades out toward this place, in metres driven, because the road beyond is out of view.
    var sight = Double.infinity
    var light = Light.none
    /// Where to stop, in metres driven, and 0 to 1: how much the light says to. The line beyond is only hinted at then.
    var stop: Double?
    /// The way the road runs there, clockwise radians from straight ahead. The bar lies square to it.
    var stopFace = 0.0
    var hold = 0.0
    /// The bar across the lane: how strongly to show it, and how red it is rather than amber.
    var bar = 0.0, red = 0.0
    /// 0 to 1: how far the line stays clear up to its end, because it shows a whole turn.
    var clear = 0.0
    /// The line ends here, in metres driven: something stands before the rest of it.
    var cut = Double.infinity
    /// The vehicle ahead, metres right of and ahead of the camera. The line passes behind it.
    var lead: SIMD2<Double>?
    /// Where the line begins: always the same place in the picture, on the road just beyond the hood. Right of and below
    /// the middle, for one metre of depth.
    var start = SIMD2(0.0, 0.6)
    /// Radians turned since the newest outline of vehicles, clockwise.
    var swing = 0.0
    /// Arrows floating over the junction: where, which way, and how strongly.
    var turnSign: TurnSign?
    /// 0 to 1: how strongly to show the lane to move into, and which side it is on.
    var laneCue = 0.0
    var laneSide = 0
    var laneWidth = 3.5

    /// The line with heights and directions, out to `range` metres.
    func points(range: Double = 110, wholeRoute: Bool = false, wide: Bool = false) -> [LinePoint] {
        guard let line = wide ? band : line, line.points.count > 3 else { return [] }
        // A long soft end: it shows how sure the far part is, and hides small changes in how far that is.
        let long = max(5, min(30, (sight - (line.along.first ?? 0)) * 0.4)), fade = long + (6 - long) * clear
        var out: [LinePoint] = []
        for i in 1..<line.points.count {
            let d = Double(i) * RoadLine.step
            guard d <= range, wholeRoute || line.along[i] <= min(sight, cut + 0.4) else { break }
            let a = line.points[i - 1], b = line.points[min(i + 1, line.points.count - 1)], v = b - a
            guard simd_length(v) > 0.05 else { continue }
            let t = simd_normalize(v)
            out.append(LinePoint(x: line.points[i].x, y: line.points[i].y, z: profile.height(at: d), nx: t.y, ny: -t.x,
                                 s: line.along[i], ahead: d, seen: wholeRoute ? 1 : max(0, min(1, (sight - line.along[i]) / fade, (cut + 0.4 - line.along[i]) / 0.9))))
        }
        return out
    }
}

/// The chevrons at a junction: where their foot stands, in metres right of, ahead of and above the road under the camera.
/// They stay in one place, like a real sign: the car drives past them.
struct TurnSign: Equatable {
    var x, y, z: Double
    /// Which way the sign's back points, clockwise radians from straight ahead.
    var face = 0.0
    /// -1 left, 1 right.
    var side: Int
    var strength: Double
    /// One bent arrow, for a U-turn or a hairpin, in place of the three chevrons.
    var bent = false
    /// The ways its right hand and its top point, and how high the chevrons are carried.
    var across = SIMD3(1.0, 0, 0), up = SIMD3(0.0, 0, 1), high = 2.7
    /// How free the view of the left and the right post is. Only where a vehicle is known to be in between may its
    /// outline hide them: outlines come late, and would cut holes where a car has just been.
    var posts = SIMD2(1.0, 1)
}

/// Works out where the car is and what to show, from sensor readings up to the present moment.
/// Live driving and recorded drives both go through here; it has no access to anything later.
struct GuidanceTracker {
    private(set) var route: ActiveRoute?
    private(set) var along = 0.0
    private(set) var speed = 0.0
    /// Metres per second right now, for moving everything drawn on the road.
    private(set) var pace = 0.0
    /// What the picture says, how far it is off by GPS, and the part of that already made up for.
    private var paceSeen = 0.0, paceOff = 0.0, paceMend = 0.0
    /// What the picture said over the last seconds, to hold against a GPS speed that comes late.
    private var paces: [(time: Double, pace: Double)] = []
    private(set) var onRoute = true
    private(set) var heading = HeadingFilter()
    private var fixAlong = 0.0
    private var fixTime = 0.0
    private var fixGone = 0.0
    private var clock = 0.0
    private var position: CLLocationCoordinate2D?
    private var bias = (east: 0.0, north: 0.0)
    /// The car in the map's own frame.
    private var placed: CLLocationCoordinate2D?
    private var strayFixes = 0
    private(set) var lastFix: CLLocation?

    private(set) var pitch = RoadPitchFilter()
    private var lean = RoadRoll()
    private var plan: [SIMD2<Double>] = []
    private var trust = Eased(0)
    /// When the last corner was done.
    private var turnedAt = -Double.infinity
    private var roll: Double { lean.value }
    private(set) var headingBias = 0.0
    private var gyroError = 0.0
    private(set) var hill = 0.0
    private var lanes = LaneTracker()
    /// Metres driven at which the unbroken lines beside the own lane end.
    private var solid = (left: -Double.infinity, right: -Double.infinity)
    private var traffic = TrafficTracker()
    private var planner = LanePlanner()
    private var corners: [RouteCorner] = []
    private var corner: RouteCorner?
    /// The corner just taken. The map's rounding of it should not bend the road that follows.
    private var behind: RouteCorner?
    /// The lane of the new road at the current corner, fixed to the ground.
    private var newRoad: NewRoad?
    /// When the model's path last said something about it.
    private var newRoadSeen = 0.0
    /// Pictures from above of the junctions on the route, as far as there are any.
    var pictures: [RoadPicture] = [] { didSet { for i in pictures.indices { if let e = exits.first(where: { $0.corner == pictures[i].corner }), pictures[i].lane.right != e.lane.right { pictures[i].lane = e.lane } } } }
    /// What the map of lanes knows of a turn on the route: the lane it ends in and how many lanes may turn that way.
    struct Exit { var corner: RouteCorner, lane: RoadPicture.Lane, turning: Int }
    private(set) var exits: [Exit] = []
    private var map: LaneMap?
    /// How many lanes further in than the nearest one this turn has to end.
    private var furtherIn = 0
    /// Only of use where there is a picture too. With nothing but GPS to place the car by, holding to a lane did more harm than good.
    private func exit(_ c: RouteCorner) -> Exit? { pictures.contains { $0.corner == c } ? exits.first { $0.corner == c && $0.lane.known } : nil }
    /// How far off the known lane the line may come out: with the car's place found on the picture, and with only GPS to go by.
    private static let tight = 0.4, loose = 2.5
    /// The lane there is known. Past the middle of the turn the driver has settled for one, and any of the new road's lanes is as good.
    private func laneIsLikely(_ c: RouteCorner) -> Bool { exit(c) != nil && (direction.map { abs(c.left(from: $0)) > abs(c.angle) * 0.5 } ?? true) }
    /// And so is where the car stands on the picture of the junction.
    private func laneIsKnown(_ c: RouteCorner) -> Bool { laneIsLikely(c) && onPicture?.picture.corner == c && onPicture?.isTrusted == true }
    /// Works out the lanes of the whole route before the drive begins.
    mutating func plan(with map: LaneMap) {
        self.map = map
        guard let path = route?.path else { return }
        exits = corners.compactMap { c in
            guard let e = map.exit(of: c) else { return nil }
            let turning = map.turning(c.angle < 0 ? -1 : 1, at: path.coordinate(at: max(0, c.start - 8)), heading: c.entry) ?? 1
            return Exit(corner: c, lane: .init(right: e.certain ? e.right : max(e.right, RouteCorner.usualShift(c.angle)), slant: e.slant, known: e.certain, more: e.count - 1), turning: turning)
        }
        let p = pictures
        pictures = p
    }
    /// The car on the picture of the junction ahead, and metres driven at the last look at its paint.
    private var onPicture: PicturePlace?
    private var laidAt = -Double.infinity
    /// Paint waiting to be laid on the picture, and whether some is being laid right now.
    private var fresh: (place: PicturePlace, spots: [PicturePlace.Spot])?
    private var laying = false
    /// The turns still to come.
    var turns: [RouteCorner] { corners }
    /// The vehicle being waited behind, on the ground, and when it was last seen there.
    private var queue: (place: SIMD2<Double>, time: Double)?
    /// Where the vehicle ahead was about a second ago, and how fast it has moved over the ground since.
    private var leadWas: (place: SIMD2<Double>, time: Double)?
    private var leadPace = Double.infinity
    /// Metres driven at which the line leaves the old road for the turn.
    private var turnAt: Double?
    /// 0 to 1: how far the model's own path round the corner agrees with where the new road is believed to be.
    private var fit = 0.0
    /// Place along the route beyond which the road cannot be seen.
    private var sight = Double.infinity
    private var lastMotion: Double?
    private var steadier = LineSteadier()
    /// The band as wide as the car that the line runs in. It lies still while the line makes its small corrections inside it,
    /// and moves, slowly, only when the plan really changes. It never lets the line out.
    private var band = LineSteadier(time: 0.25, slack: 0.15, most: 0.25)
    private var leader = Leader()
    /// 0 to 1: how far the car ahead is the guide.
    private var following = Eased(0)
    private var guide: (at: Double, off: Double)?
    /// Where something begins to hide the line, in metres driven, and when that was read.
    private var cutAt: (place: Double, time: Double)?
    /// The latest looks, nil where nothing stood in the way.
    private var cuts: [(place: Double?, time: Double)] = []
    /// Metres ahead at which the line ends for it now.
    private var cutShown = Eased(200)
    /// The outlines show the way free well past where the driving model puts the vehicle ahead: then its distance is off.
    private var leadOff = false
    /// The right edge of the road as the driving model sees it, on the ground, and how likely a painted line is on the way there.
    private var kerb: (points: [SIMD2<Double>], time: Double) = ([], -.infinity), lineBeside = 0.0
    /// Metres the line moves over toward the kerb before a right turn.
    private var over = Eased(0)
    /// 1 once the driving model's own path takes the turn the route wants, into the road the route goes on.
    private var ownTurn = Eased(0)
    /// 1 while a whole turn is shown: then the line stays clear to its end instead of fading over the last part.
    private var softEnd = Eased(0)
    /// The edge of the hood in the picture, and which way the car runs when it goes straight. Neither ever moves, so what
    /// is learned about them comes in too slowly to be seen.
    private var hoodAt: Double?, startSide = Eased(0), startDown: Eased?
    /// When the driver last went past a vehicle that had been waited behind.
    private var passedAt = -Double.infinity
    private var odometer = Odometer()
    /// The way ahead as the driving model last saw it, fixed to the ground.
    private var view: DrivingView?
    /// Compass-like directions of the model's path for every metre from `start` on, averaged over its last few looks,
    /// and how far ahead it could tell. `near` and `soon` are how far the car gets in one second and in three by its plan:
    /// that far the path has proved right nearly always, and mostly.
    private var trend = (start: 0.0, ways: [Double](), reach: 0.0, near: 0.0, soon: 0.0)
    /// How far ahead the model's path is used.
    private var credit = Eased(0)
    private var learnedAt = 0.0
    /// 0 to 1: how far the model is taking the turn the route asks for.
    private var accord = 1.0
    private var yaw = 0.0, yawLooks = 0
    private var rise: [Double] = []
    private var signals = SignalTracker()
    private var stops = StopLineTracker()
    /// The junction being approached: where to stop for it, in metres driven, and whether that has been passed.
    private var stopAt: Double?
    private var stopFound = false
    private var stopFace = 0.0
    /// The back of the nearest vehicle straight ahead, in metres driven, and when it was seen.
    private var tail: (place: Double, time: Double)?
    /// The turn the car has already driven into. From then on neither its stop line nor its lights matter.
    private var entered: RouteCorner?
    /// The vehicle ahead, fixed to the ground between looks.
    private var leadAt: (place: SIMD2<Double>, time: Double)?
    /// The camera's own outline agreed that a vehicle is there, and by how much it placed it elsewhere.
    private var maskFacing: Double?
    private var hold = Eased(0), bar = Eased(0), red = Eased(1)
    /// The road has seemed to end sooner since this moment.
    private var shorterSince: Double?
    /// The corner that has had its sign.
    private var signed: RouteCorner?
    var driven: Double { odometer.gone }
    func frame(at time: Double) -> Odometer.Frame { odometer.frame(at: time) }
    var facing: Double { odometer.facing }
    var stopDistance: Double? { stopAt.map { $0 - odometer.gone } }
    var stopSeen: Bool { stopFound }
    var signIsFixed: Bool { sign.stands }
    /// How the camera really moves through the scene, from the picture itself.
    private(set) var scene = SceneLock()
    /// The last reading of the gyro, clockwise, and how far the car had turned when the scene was last moved on.
    private var turnRate = 0.0, aimed = 0.0
    /// When the picture's turning was last held against the gyro, and how often.
    private var spunAt = 0.0, spins = 0
    /// Once the car has driven fast enough for GPS to show which way it points.
    private var headingSure = false
    private var sign = SignAnchor(), wish: SignAnchor.Wish?
    /// The pose the last picture was drawn with, half its width at one metre, and its height as a share of its width.
    private var drawn: (pose: CameraPose, half: Double, shape: Double)?
    private var looked = -Double.infinity
    private var seenHeight: Double?
    /// Place along the route where guidance stops: the pin, or where the map leaves the road to reach it.
    private var finish = Double.infinity
    /// How tightly the car is turning now, in radians per metre, clockwise positive.
    private var bend = 0.0
    private var laneShift = Eased(0)
    private var laneSeenAt = -Double.infinity
    private var hillShown = Eased(0)
    /// Metres ahead at which the line has faded out.
    private var reachShown = 30.0
    private var rollShown: Eased?
    private var cue = Eased(0)
    private var linesSeen = -Double.infinity
    private var cueSide = 0
    private var linesAt = -Double.infinity

    /// The line waits for a first look at the camera angle, and never more than two seconds.
    private var settled: Bool { pitch.looks >= 2 || clock - startedAt > 2 }
    private var startedAt = 0.0
    /// How far to search for the camera angle, in steps of the reader: wide until it is known.
    var pitchReach: Int { pitch.locked ? 6 : 24 }
    var layout: LaneLayout? { lanes.layout }
    /// Only what is known is said. With no lanes read, "use the right lane" would be a guess, and wrong as often as not;
    /// and on a road with one lane there is nothing to stay in.
    var advice: LaneAdvice? {
        guard let a = planner.advice, let n = a.lanes else { return nil }
        if n == 0 { guard let l = lanes.layout, l.left + l.right > 0 || l.leftBarred || l.rightBarred else { return nil } }
        return a
    }
    var maneuver: Maneuver? { route?.nextManeuver(after: along) }

    mutating func begin(_ active: ActiveRoute, at time: Double) {
        route = active
        along = 0
        if let c = lastFix?.coordinate, let m = active.path.nearest(to: c, within: 0...300) { along = m.along }
        fixAlong = along
        fixTime = time
        fixGone = odometer.gone
        clock = time
        startedAt = time
        strayFixes = 0
        onRoute = true
        placed = nil
        corners = active.maneuvers.filter { $0.kind != .arrive }.compactMap { RouteCorner(active.path, at: $0.along, side: $0.kind.told) }
        corner = nil
        behind = nil
        newRoad = nil
        pictures = []
        exits = []
        map = nil
        furtherIn = 0
        onPicture = nil
        fresh = nil
        laying = false
        turnAt = nil
        sight = .infinity
        steadier.reset()
        band.reset()
        leader.reset()
        following = Eased(0)
        guide = nil
        cutAt = nil
        cuts = []
        cutShown = Eased(200)
        leadOff = false
        kerb = ([], -.infinity)
        over = Eased(0)
        ownTurn = Eased(0)
        softEnd = Eased(0)
        reachShown = 30
        view = nil
        signals.reset()
        stops.reset()
        stopAt = nil
        entered = nil
        signed = nil
        leadAt = nil
        turnedAt = -.infinity
        hold = Eased(0)
        bar = Eased(0)
        shorterSince = nil
        sign.reset()
        scene.reset()
        queue = nil
        leadWas = nil
        leadPace = .infinity
        finish = Self.finish(of: active.path, after: active.maneuvers.filter { $0.kind != .arrive }.last?.along ?? 0)
        planner.reset()
    }

    mutating func end() { route = nil; planner.reset() }

    // MARK: Sensors

    /// `yawRate` in radians per second, counter-clockwise; pitch and roll from gravity.
    mutating func add(yawRate: Double, dt: Double) {
        // A parked car is not turning, so whatever the gyro says then is its own error.
        if speed < 0.3, abs(yawRate) < 0.06 { gyroError += (yawRate - gyroError) * (1 - exp(-dt / 0.6)) }
        heading.integrate(yawRate: yawRate - gyroError, dt: dt)
        // Averaged a little: it only bridges the moment up to the picture, and must not bring the gyro's own tremble into it.
        turnRate += (gyroError - yawRate - turnRate) * (1 - exp(-dt / 0.1))
    }

    mutating func add(pitch p: Double, roll r: Double, at time: Double) {
        let dt = min(0.5, max(0, time - (lastMotion ?? time)))
        lastMotion = time
        pitch.update(gravityPitch: p, moving: speed > 2, dt: dt)
        lean.gravity(r, still: lastFix != nil && speed < 0.3 && pace < 0.3, dt: dt)
    }

    /// Returns true when the car has left the route.
    mutating func add(_ fix: CLLocation, age: Double, at time: Double) -> Bool {
        advance(to: time)
        lastFix = fix
        let ahead = max(0, fix.speed) * age, a = max(0, fix.course) * .pi / 180
        let seen = Geo.coordinate(from: fix.coordinate, east: ahead * sin(a), north: ahead * cos(a))
        if let p = position, case let o = Geo.offset(from: p, to: seen), hypot(o.east, o.north) < 25 {
            position = Geo.coordinate(from: p, east: o.east * 0.3, north: o.north * 0.3)
        } else { position = seen }
        speed = max(0, fix.speed)
        fixTime = time - age
        fixGone = odometer.gone - pace * age
        // The speed is a good one, but of a moment ago: it is held against what the picture showed then.
        if fix.speed >= 0, let then = paces.last(where: { $0.time <= fixTime - 0.2 }) {
            paceOff = max(-3, min(3, paceOff + 0.8 * (speed - then.pace - paceOff)))
        }
        // At walking pace and in a bend GPS is a poor compass; the gyro carries on from the last good stretch by itself.
        if fix.course >= 0, speed > 2.5 {
            heading.correct(course: fix.course, gain: heading.heading == nil || !headingSure ? 0.35 : 0.35 * min(1, max(0.08, (speed - 2) / 5)) * (abs(turnRate) > 0.12 ? 0.3 : 1))
            if speed > 6 { headingSure = true }
        }
        guard let path = route?.path,
              let match = path.nearest(to: fix.coordinate, within: (along - 80)...(along + 400), heading: fix.course >= 0 && speed > 2.5 ? fix.course : nil) else { return false }
        let limit = max(30, fix.horizontalAccuracy * 1.5)
        let wrongWay = fix.course >= 0 && speed > 5 && abs(Geo.wrap180(fix.course - path.bearing(at: match.along))) > 120
        if match.lateral <= limit, !wrongWay {
            strayFixes = 0
            onRoute = true
            fixAlong = match.along
            return false
        }
        strayFixes += 1
        if strayFixes >= 3 { onRoute = false; return true }
        return false
    }

    mutating func add(_ r: RoadReading) {
        advance(to: r.time)
        // Lane lines give the best angle. The rougher cues fill in until it is confirmed, and when lines are missing.
        let needRough = !pitch.locked || r.time - linesAt > 4
        if let p = r.pitch { pitch.observe(p, gain: 0.12); linesAt = r.time }
        else if needRough, let p = r.carPitch, abs(p) < 0.35 { pitch.observe(p, gain: 0.04) }
        else if needRough, let p = r.horizonPitch, abs(p) < 0.35 {
            // Hills average out, so over a long stretch the end of the road also shows the camera angle.
            pitch.observe(p, gain: pitch.locked ? 0.012 : 0.03)
        }
        if let h = r.hill, pitch.locked { hill += (max(-0.05, min(0.07, h)) - hill) * 0.15 } else { hill *= 0.97 }
        findOnPicture(r)
        lanes.add(r.lanes, at: r.time)
        // One look now and then takes a dark patch of road for something in the way. So the middle one of three counts,
        // each moved on with the vehicle ahead. What really covers the line hides it in the picture at once anyway.
        // Close by only vehicles end the line: anything else there is paint, shade or a patch of new asphalt. And a planned
        // turn runs on behind a kerb, a hedge or a post.
        let anything = r.cutAt.flatMap { softEnd.value > 0.5 || $0 - odometer.gone < 25 ? nil : $0 }
        // Where the driving model sees the car ahead, nothing stands in front of it.
        let sees = leadAt.flatMap { abs($0.time - r.time) < 0.6 ? odometer.frame(at: r.time).view($0.place) : nil }.flatMap { abs($0.x) < 2.5 + $0.y * 0.05 ? odometer.frame(at: r.time).gone + $0.y : nil }
        let car = r.carAt.map { max($0, (sees ?? -.infinity) - 6) }
        cuts = cuts.suffix(2) + [([car, anything].compactMap { $0 }.min(), r.time)]
        let drives = leader.isSeen(at: clock) ? simd_length(leader.pace) : 0
        let sorted = cuts.filter { r.time - $0.time < 1.5 }.map { c in c.place.map { $0 + min(3, drives * (r.time - c.time)) } ?? .infinity }.sorted()
        cutAt = sorted[sorted.count / 2] < .infinity ? (sorted[sorted.count / 2], r.time) : nil
        if let l = r.lanes {
            // Where the unbroken line on each side ends, on the ground. No turn cuts across one.
            let g = odometer.frame(at: r.time).gone
            solid = (l.leftSolid > 14 ? g + l.leftSolid : -.infinity, l.rightSolid > 14 ? g + l.rightSolid : -.infinity)
        }
        if r.sightChecked {
            // Open up when the road appears; pull back only when it keeps being gone.
            let seen = r.sightEnd ?? odometer.gone + 150
            if !sight.isFinite { sight = seen }
            else if seen > sight - 4 { sight += (seen - sight) * 0.35; shorterSince = nil }
            else if let since = shorterSince { if r.time - since > 0.6 { sight += (seen - sight) * 0.25 } }
            else { shorterSince = r.time }
        }
        let seenFrom = odometer.frame(at: r.time)
        stops.add(r.stopLines, faces: r.stopFaces.map { $0 + seenFrom.facing }, clear: r.stopClear, gone: seenFrom.gone)
        signals.add(r.lamps, side: turning?.side ?? sideAhead, focal: r.focal, speed: speed, centre: r.middle / r.focal, facing: odometer.frame(at: r.time).facing, at: r.time)
        // The same picture gives the same answer: standing still it is hardly a new reading.
        if let vote = r.exitShift, let to = corner, !(exit(to) != nil) { let now = newRoadShift; newRoad?.place(vote - now, sigma: 2.5, share: speed < 1 ? 0.04 : 0.3) }
        maskFacing = odometer.frame(at: r.time).facing + (odometer.facing - odometer.frame.facing)
        do {
            let then = odometer.frame(at: r.time)
            // They were placed as if the road were flat. Where it rises, the same spot in the picture is nearer. Then from
            // the rear, which is what is seen, to the middle.
            let hills = profile, eye = max(0.8, seenHeight ?? 1.3)
            let cars = r.outlines.map { v -> SIMD2<Double> in
                let fall = eye / v.distance
                var d = 2.0
                while d < 90, (eye - hills.height(at: d)) / d > fall { d += 0.25 }
                let p = SIMD2(v.x, v.distance) * max(0.45, min(1.3, d / v.distance))
                return then.ground(p * (1 + Leader.tail / max(1, simd_length(p))))
            }
            let hint = leadAt.flatMap { abs($0.time - r.time) < 0.3 ? $0.place : nil }
            leader.look(cars, from: then.ground(.zero), along: steadier.line?.points.prefix(60).map(odometer.frame.ground) ?? [], hint: hint, time: r.time)
        }
        traffic.add(r.vehicles, ownSpeed: speed, at: r.time)
        note(r.outlines, at: r.time)
        if let h = r.hood { hoodAt = h }
        lampsAt = (r.lamps.map { SIMD2(($0.x - r.middle) / r.focal, (r.middle * (drawn?.shape ?? 0.75) - $0.y) / r.focal) }, odometer.frame(at: r.time).facing, r.time)
        if let near = r.vehicles.filter({ abs($0.x) < 1.4 && $0.distance > 2 }).map(\.distance).min() { tail = (odometer.frame(at: r.time).gone + near, r.time) }
        // On a straight stretch the painted lines show exactly which way the camera points relative to the road.
        if yawLooks < 20, let seen = r.lanes, let route, onRoute, let h = heading.heading, isStraight {
            let measured = Geo.wrap180(route.path.bearing(at: along + 18, span: 12) - atan(seen.slope) * 180 / .pi - h)
            if abs(measured) < 15 { headingBias += (measured - headingBias) * 0.12 }
        }
        planner.update(time: r.time, maneuver: maneuver, distance: (maneuver?.along ?? along) - along, speed: speed, layout: lanes.layout, traffic: traffic,
                       turning: maneuver?.kind.side.flatMap { side in route.flatMap { map?.turning(side, at: $0.path.coordinate(at: along), heading: $0.path.bearing(at: along)) } } ?? 1)
    }

    /// True when the route does not bend within the stretch where lines are read.
    var isStraight: Bool {
        guard let path = route?.path, let h = heading.heading else { return true }
        let now = path.bearing(at: along + 2, span: 6)
        return abs(Geo.wrap180(path.bearing(at: along + 32, span: 6) - now)) < 9 && abs(Geo.wrap180(h + headingBias - now)) < 14
    }

    // MARK: Pictures from above

    /// Keeps the car's place on the picture of the junction ahead, and hands out the paint in view to be laid on it.
    private mutating func findOnPicture(_ r: RoadReading) {
        guard let next = corner ?? corners.first(where: { $0.at > along - 4 }), let picture = pictures.first(where: { $0.corner == next }),
              let at = onPicture(next) else { onPicture = nil; return }
        guard max(abs(at.car.x), abs(at.car.y)) < picture.half - 12 else { onPicture = nil; return }
        if onPicture?.picture.corner != next {
            onPicture = PicturePlace(picture, car: at.car, turn: at.turn, here: odometer.here)
            laidAt = -.infinity
        }
        onPicture?.move(to: odometer.here, guess: at.car, turn: at.turn)
        let seen = odometer.frame(at: r.time)
        guard !laying, seen.gone - laidAt > 1.5, !r.paint.isEmpty, let place = onPicture else { return }
        laidAt = seen.gone
        fresh = (place, r.paint.map {
            .init(at: seen.ground(SIMD2($0.right, $0.ahead)) - odometer.here, paint: $0.paint, weight: Float(1 / (1 + pow($0.ahead / 9.0, 4))))
        })
    }

    /// Where GPS and the map have the car, metres east and north of a corner, and what turns the odometer's frame to north.
    private func onPicture(_ c: RouteCorner) -> (car: SIMD2<Double>, turn: Double)? {
        guard let car = placed, let h = direction else { return nil }
        let o = Geo.offset(from: c.exitPoint, to: car)
        return (SIMD2(o.east, o.north), h * .pi / 180 - odometer.facing)
    }

    /// Hands out paint to lay on the picture. That takes some milliseconds, so it is done on the side and given back.
    mutating func paintToLay() -> (place: PicturePlace, spots: [PicturePlace.Spot])? {
        guard let paint = fresh else { return nil }
        fresh = nil
        laying = true
        return paint
    }

    /// Takes back the place once the paint has been laid.
    mutating func add(_ place: PicturePlace) {
        laying = false
        guard onPicture?.picture.corner == place.picture.corner, let at = onPicture(place.picture.corner) else { return }
        var p = place
        p.move(to: odometer.here, guess: at.car, turn: at.turn)
        onPicture = p
    }

    // MARK: The driving model

    /// Every camera frame, once `advance` has brought the tracker to its moment. `pose` is the one it will be drawn with.
    /// Only near a turn is there anything to hold on to.
    mutating func look(_ frame: CVPixelBuffer, focal: Double, pose: CameraPose) {
        drawn = (pose, Double(CVPixelBufferGetWidth(frame)) / 2 / focal, Double(CVPixelBufferGetHeight(frame)) / Double(CVPixelBufferGetWidth(frame)))
        guard corner != nil || sign.stands else { scene.reset(); return }
        looked = clock
        LumaFrame.of(frame, focal: focal) {
            scene.follow($0, pose: pose, facing: odometer.facing, vehicles: around)
            if let camera = scene.camera { sign.look($0, wish, from: camera, pose: pose, vehicles: around) }
        }
    }

    /// Vehicles seen a moment ago, where they should be by now, metres right and ahead. One that goes unseen for a look or
    /// two is still there.
    private var around: [SIMD2<Double>] {
        others.filter { clock - $0.seen < 0.8 }.map { odometer.frame.view($0.place + $0.pace * (clock - $0.seen)) } + (leadShown.map { [$0] } ?? [])
    }
    private var others: [(place: SIMD2<Double>, pace: SIMD2<Double>, seen: Double)] = []

    private mutating func note(_ vehicles: [RoadReading.Vehicle], at time: Double) {
        let from = odometer.frame(at: time), across = SIMD2(from.c, -from.s)
        var old = others.filter { time - $0.seen < 0.8 }
        others = vehicles.map { v in
            let p = from.ground(SIMD2(v.x, v.distance))
            // The same one a look ago shows how it moves. Its distance is rough, so only the way across is believed.
            guard let i = old.indices.min(by: { simd_length(old[$0].place - p) < simd_length(old[$1].place - p) }), simd_length(old[i].place - p) < 5 else { return (p, .zero, time) }
            let was = old.remove(at: i), pace = simd_dot(p - was.place, across) / max(0.05, time - was.seen)
            return (p, across * max(-12, min(12, simd_dot(was.pace, across) * 0.4 + pace * 0.6)), time)
        } + old
    }

    /// Lit traffic lights seen a moment ago: metres right and up for every metre ahead.
    private var lit: [SIMD2<Double>] {
        clock - lampsAt.time < 1 ? lampsAt.ways.map { SIMD2(tan(atan($0.x) - remainder(odometer.facing - lampsAt.facing, 2 * .pi)), $0.y) } : []
    }
    private var lampsAt: (ways: [SIMD2<Double>], facing: Double, time: Double) = ([], 0, -.infinity)

    /// What the route says is coming, for the model to act on when it sees the place. Without being told, it knows nothing
    /// of a turn; once told, it looks for it. It counts as told when this changes, and remembers for 6.6 seconds. So a
    /// moment before that it is told again, but never with the wheel already turned: then it would turn too far.
    var hint: DrivingView.Hint {
        let now = coming, since = clock - askedAt
        if now != .none, since > 5, since.truncatingRemainder(dividingBy: 5.5) < 0.16, abs(bend) < 0.02 { return .none }
        return now
    }
    private var askedAt = 0.0, asked = DrivingView.Hint.none

    private var coming: DrivingView.Hint {
        // Eleven seconds ahead it is asked to keep to that side: where the road opens into a lane for the turn, it takes it.
        // Six seconds ahead it is told to turn. Any sooner, and it takes the first opening it sees.
        guard onRoute, let m = maneuver, m.along - along < max(50, pace * 11) else { return .none }
        let near = m.along - along < max(50, pace * 6)
        if let c = corner, let h = direction, abs(Geo.wrap180(c.exit - h)) < 25 { return .none }
        // A turn already made is not asked for again, though the map may still count it as ahead.
        if let b = behind, m.along <= b.at + 1 { return .none }
        switch m.kind {
        case .left: return near ? .turnLeft : .keepLeft
        // The model knows no U-turns: told to turn, it would take the road to the side.
        case .uTurn: return .none
        case .right: return near ? .turnRight : .keepRight
        case .slightLeft: return .keepLeft
        case .slightRight: return .keepRight
        default: return .none
        }
    }

    /// Takes in what the driving model saw. `mounting` is the one it was given for that frame.
    mutating func add(_ v: DrivingView, mounting: CameraPose) {
        view = v
        if v.lead.chance > 0.5, v.lead.y > 1.5, v.lead.y < 90 {
            let turn = -mounting.yawOffset, c = cos(turn), s = sin(turn)
            let seen = odometer.frame(at: v.time).ground(SIMD2(v.lead.x * c + v.lead.y * s, v.lead.y * c - v.lead.x * s))
            leadAt = (leadAt.map { clock - $0.time < 0.5 && simd_length(seen - $0.place) < 6 ? $0.place + (seen - $0.place) * 0.6 : seen } ?? seen, v.time)
        }
        plan = ground(v, turn: -mounting.yawOffset)
        do {
            let then = odometer.frame(at: v.time), c = cos(-mounting.yawOffset), s = sin(-mounting.yawOffset)
            let edge = v.edges[1].filter { $0.y > 3 && $0.y < 45 }.map { then.ground(SIMD2($0.x * c + $0.y * s, $0.y * c - $0.x * s)) }
            // A painted line on that side is the end of the lane, whatever lies beyond.
            kerb = v.edgeDoubt[1] < 2.6 ? (edge, v.time) : (kerb.points, kerb.time)
            lineBeside += (v.lineChance[2] - lineBeside) * (1 - exp(-0.1 / 0.3))
        }
        learn(v, turn: -mounting.yawOffset)
        noteNewRoad(v, turn: -mounting.yawOffset)
        // How fast the picture turns shows how far off the gyro is. Some are off by two degrees a second: between two GPS
        // fixes that turns the compass, and everything lying on the road with it.
        if speed > 3, v.time - spunAt > 0.01 {
            let since = min(0.3, v.time - spunAt)
            spunAt = v.time
            spins += 1
            let off = gyroError - turnRate + v.spin.z
            if abs(off) < 0.12 { gyroError += (off - gyroError) * (1 - exp(-since / min(8, 1 + Double(spins) * 0.1))) }
        }
        // Driving straight, the way the picture moves shows exactly how the camera is mounted.
        if v.motion.x > 5, speed > 4, abs(v.spin.z) < 0.035 {
            pitch.observe(mounting.pitch + atan2(v.motion.z, v.motion.x) + pitch.bounce, gain: 0.02)
            yawLooks += 1
            let side = mounting.yawOffset - atan2(v.motion.y, v.motion.x)
            yaw += (max(-0.12, min(0.12, side)) - yaw) / Double(min(300, 10 + yawLooks))
            headingBias = yaw * 180 / .pi
        }
        if speed > 2, let s = v.sideSlope { lean.see(slope: s.slope, used: mounting.roll, weight: s.weight) }
        // Lane lines and road edges also carry the height of the road.
        var sum = [Double](repeating: 0, count: DrivingView.count), weight = 0.0
        for (line, w) in zip(v.lines + v.edges, v.lineChance + v.edgeDoubt.map { $0 < 0.6 ? 0.4 : 0.05 }) {
            for i in sum.indices { sum[i] += line[i].down * w }
            weight += w
        }
        guard weight > 0.3 else { return }
        let down = sum.map { $0 / weight }
        seenHeight = seenHeight.map { $0 + (down[0] - $0) * 0.02 } ?? down[0]
        let fresh = (0...80).map { k -> Double in
            let d = Double(k) * RoadProfile.step, i = min(DrivingView.count - 2, Int(sqrt(d / 192) * 32))
            let a = DrivingView.distances[i], b = DrivingView.distances[i + 1]
            return down[0] - (down[i] + (down[i + 1] - down[i]) * (d - a) / (b - a))
        }
        rise = rise.isEmpty ? fresh : zip(rise, fresh).map { $0 + ($1 - $0) * 0.12 }
    }

    /// The model's path as it is, laid on the ground.
    private func ground(_ v: DrivingView, turn: Double) -> [SIMD2<Double>] {
        let then = odometer.frame(at: v.time), c = cos(turn), s = sin(turn)
        return v.path.map { then.ground(SIMD2($0.x * c + $0.y * s, $0.y * c - $0.x * s)) }
    }

    /// The model's path seen from where the car is now, one spot a metre. Beyond its end it goes on as `other` does.
    private func plain(_ other: RoadLine, upTo limit: Int = .max) -> (line: RoadLine, reach: Int)? {
        guard plan.count > 3, let v = view, clock - v.time < 0.7 else { return nil }
        let seen = plan.map(odometer.frame.view)
        // The stretch driven since then is behind the car.
        guard let k = seen.indices.dropLast().first(where: { seen[$0 + 1].y > 0.3 }) else { return nil }
        let a = seen[k], b = seen[k + 1], t = max(0, min(1, -a.y / max(0.01, b.y - a.y)))
        let raw = [a + (b - a) * t] + seen[(k + 1)...]
        var line = RoadLine(points: [raw[0]], along: []), left = RoadLine.step
        for (a, b) in zip(raw, raw.dropFirst()) {
            var at = a, l = simd_length(b - a)
            while l >= left, line.points.count < RoadLine.count { at += (b - at) * (left / l); l -= left; left = RoadLine.step; line.points.append(at) }
            left -= l
        }
        if line.points.count - 1 > limit { line.points.removeLast(line.points.count - 1 - max(1, limit)) }
        let reach = line.points.count - 1, last = line.points[reach]
        guard var j = other.points.indices.min(by: { simd_length_squared(other.points[$0] - last) < simd_length_squared(other.points[$1] - last) }) else { return (line, reach) }
        // The way it was going eases into the way the other goes, so that there is no jog where one hands over to the other.
        let before = line.points[reach] - line.points[max(0, reach - 2)], own = atan2(before.x, before.y)
        var beyond = 0.0
        while line.points.count < other.points.count, j < other.points.count - 1 {
            beyond += 1
            let step = other.points[j + 1] - other.points[j], t = min(1, beyond / 9), a = atan2(step.x, step.y)
            let way = own + remainder(a - own, 2 * .pi) * (t * t * (3 - 2 * t))
            line.points.append(line.points[line.points.count - 1] + SIMD2(sin(way), cos(way)) * simd_length(step))
            j += 1
        }
        return (line, reach)
    }

    /// Metres to where a U-turn begins, if one is next. The model knows none, so its path counts only up to there.
    private var untilRound: Int {
        guard let c = corner, c.around, let h = direction, let curve = turnCurve(c, heading: h) else { return .max }
        return Int(curve.straight)
    }

    /// How far the model goes where the route goes. It drives well but does not know the way: before a turn it may go
    /// straight on or pick another road. Another lane, or a turn begun a little sooner or later, is no disagreement.
    private func shared(_ m: RoadLine, _ reach: Int, with way: RoadLine) -> Int {
        let used = trust.value > 0.5
        // Standing or creeping, its path is a stub that points anywhere.
        guard reach > 7, pace > 0.5 else { return 0 }
        var close = 0
        for d in 3...max(3, min(reach, 45, m.points.count - 2)) {
            let q = m.points[d]
            guard let j = way.points.indices.dropLast().min(by: { simd_length_squared(way.points[$0] - q) < simd_length_squared(way.points[$1] - q) }) else { return d }
            let a = m.points[d + 1] - m.points[max(0, d - 2)], b = way.points[j + 1] - way.points[max(0, j - 2)]
            let bent = abs(remainder(atan2(a.x, a.y) - atan2(b.x, b.y), 2 * .pi)), gap = simd_length(way.points[j] - q)
            // Where they part for good, the route takes over from the last place where they ran side by side.
            guard gap < (used ? 6 : 3) + Double(d) * 0.08, bent < (used ? 1.2 : 0.8) else { return close }
            if bent < 0.3 { close = d }
        }
        return reach
    }

    /// Adds one look at the path to the running average. Only directions are kept: the line always starts at the car.
    private mutating func learn(_ v: DrivingView, turn: Double) {
        let then = odometer.frame(at: v.time), facing = atan2(then.s, then.c)
        defer { learnedAt = v.time }
        var ways: [Double] = [], length = 0.0
        let whole = zip(v.path.dropFirst(), v.path).reduce(0) { $0 + hypot($1.0.x - $1.1.x, $1.0.y - $1.1.y) }
        for i in 1..<v.path.count {
            let step = SIMD2(v.path[i].x - v.path[i - 1].x, v.path[i].y - v.path[i - 1].y), l = simd_length(step)
            guard v.doubt[i] < 1 + length * 0.03 else { break }
            // Standing still, the path shrinks to a dot and its direction means nothing.
            guard l > 0.02 else { continue }
            // Where it comes to a stop the last few centimetres point anywhere.
            if length > 3, whole - length < 0.7 { break }
            length += l
            while Double(ways.count) + 0.5 < length { ways.append(atan2(step.x, step.y) + turn + facing) }
        }
        let start = then.gone, shift = Int((start - trend.start).rounded())
        func far(_ i: Int) -> Double { min(Double(ways.count), zip(v.path.prefix(i + 1).dropFirst(), v.path).reduce(0) { $0 + hypot($1.0.x - $1.1.x, $1.0.y - $1.1.y) }) }
        let near = far(10), soon = far(18)
        guard !trend.ways.isEmpty, shift >= 0, clock - (view?.time ?? 0) < 1 else { trend = (start, ways, Double(ways.count), near, soon); return }
        // By the clock, so it settles equally fast however often the model looks.
        let since = max(0.02, min(0.5, v.time - learnedAt))
        // Standing still nothing moves on the ground, so there is time to average out the model's changes of mind.
        let blend = 1 - exp(-since / (pace < 0.3 ? 3 : 0.2)), stretch = 1 - exp(-since / 0.4)
        // Whole metres only, so nothing slides between one look and the next.
        var old = Array(trend.ways.dropFirst(shift))
        for k in ways.indices {
            if k < old.count { old[k] += remainder(ways[k] - old[k], 2 * .pi) * blend } else { old.append(ways[k]) }
        }
        trend = (trend.start + Double(shift), old, max(0, trend.reach - Double(shift)), max(0, trend.near - Double(shift)), max(0, trend.soon - Double(shift)))
        trend.reach += (Double(ways.count) - trend.reach) * stretch
        trend.near += (near - trend.near) * stretch
        trend.soon += (soon - trend.soon) * stretch
    }

    /// The line as the driving model sees it, as far as it can tell. Beyond that `expected`, which comes from the map,
    /// only gives the direction: the line carries on from where the model's path ends and is not pulled anywhere.
    /// At a corner `turnLine` draws it instead.
    private mutating func seenLine(expected: RoadLine, _ dt: Double) -> RoadLine? {
        guard let v = view, clock - v.time < 0.7, expected.points.count > 4 else { credit = Eased(0); return nil }
        let skip = max(0, odometer.gone - trend.start)
        var reach = min(Double(trend.ways.count) - skip, trend.reach - skip)
        // Read between the metre marks, so the line glides as the car moves.
        var way: [Double] = (0..<max(0, Int(reach))).map { i in
            let p = skip + Double(i), k = min(Int(p), trend.ways.count - 1), n = min(k + 1, trend.ways.count - 1)
            return remainder(trend.ways[k] + remainder(trend.ways[n] - trend.ways[k], 2 * .pi) * (p - Double(k)) - odometer.facing, 2 * .pi)
        }
        func turn(_ l: RoadLine, _ i: Int) -> Double {
            let a = max(0, min(l.points.count - 2, i)), d = l.points[a + 1] - l.points[a]
            return atan2(d.x, d.y)
        }
        // Waiting or creeping behind someone, the line runs straight up to them and no further by the model's path:
        // at walking pace that path is short and wavers, and now and then it steers round the car in front.
        var waiting: Double?
        if let q = queue, case let p = odometer.frame.view(q.place), p.y > 2 {
            // Someone a little to one side in the lane is no reason to leave its middle.
            way = [Double](repeating: atan2(max(-0.8, min(0.8, p.x)), max(10, p.y)), count: Int(p.y) + 4)
            reach = Double(way.count)
            waiting = p.y
        }
        // Where the route simply goes on, the model may still fancy a side road or a driveway. A bend that the map knows
        // nothing of at all is not taken.
        if self.corner == nil, waiting == nil, way.count > 12, let path = route?.path {
            let here = way[0..<5].reduce(0, +) / 5, base = path.bearing(at: along + 3), on = min(path.length - 1, along + 45)
            if along + 30 < path.length, abs(Geo.wrap180(path.bearing(at: on) - base)) < 25 {
                for i in 5..<way.count {
                    let map = Geo.wrap180(path.bearing(at: min(on, along + 3 + Double(i))) - base) * .pi / 180
                    // Only ever a bend less, never one more: where the road goes, the camera knows better.
                    let most = abs(map) + 0.28
                    way[i] = here + max(-most, min(most, remainder(way[i] - here, 2 * .pi)))
                }
            }
        }
        var use = max(0, reach)
        let corner = self.corner.flatMap { c in direction.map { (c, c.left(from: $0) * .pi / 180) } }.flatMap { abs($0.1) > 0.25 ? $0 : nil }
        if let c = self.corner, !c.around, let h = direction, let line = turnLine(c, left: Geo.wrap180(c.exit - h) * .pi / 180, way: way, firm: waiting == nil ? Int(max(0, trend.near - skip)) : way.count, soon: waiting == nil ? Int(max(0, trend.soon - skip)) : way.count, behind: waiting, count: expected.points.count, dt) { return line }
        turnAt = nil
        if let (_, left) = corner, way.count > 4 {
            // Where the turn is due but the model is not taking it, only its path up to there counts.
            var begin = way.count
            for i in 0..<min(way.count, expected.points.count - 1) where abs(turn(expected, i)) > 0.2 && turn(expected, i) * left > 0 { begin = i; break }
            let due = abs(turn(expected, way.count - 1)), taken = way[way.count - 1] * (left < 0 ? -1 : 1)
            // Changing its mind for a moment does not count: agreement builds up and fades over about a second.
            let agrees = begin < way.count && due > 0.4 ? max(0, min(1, taken / due / 0.35)) : 1
            accord += (agrees - accord) * (1 - exp(-dt / 0.6))
            use = use * accord + min(use, Double(max(3, begin - 2))) * (1 - accord)
        } else { accord = 1 }
        if credit.value == 0 { credit = Eased(use) } else { credit.move(to: use, time: use < credit.value ? 0.5 : 0.35, dt: dt) }
        let edge = min(reach, credit.value)
        // Beyond the path: painted lines and road edges first, then the bends the map expects.
        let count = expected.points.count
        var directions = [Double](repeating: 0, count: count)
        let end = way.isEmpty ? turn(expected, 0) : way[max(0, min(way.count - 1, Int(edge) - 1))]
        let base = turn(expected, max(0, Int(edge) - 1))
        for i in 0..<count {
            let d = Double(i), ahead = turn(expected, i)
            // At a corner the map knows the new road's direction; elsewhere only how much the road bends from here.
            let guess = corner != nil ? ahead : end + max(-0.6, min(0.6, ahead - base))
            let w = max(0, min(1, (edge - d) / min(8, max(1, edge * 0.6))))
            directions[i] = i < way.count ? way[i] * w + guess * (1 - w) : guess
        }
        var out = RoadLine(points: [.zero], along: [])
        for i in 0..<(count - 1) { out.points.append(out.points[i] + SIMD2(sin(directions[i]), cos(directions[i])) * RoadLine.step) }
        return out
    }

    /// The line through a corner as one curve: the model's path for the next few seconds, the old road on to the
    /// junction, then round into the new road's lane, wherever on the ground that is thought to be. Nothing here is
    /// read off the map by distance, so a map corner that lies a few metres wrong cannot kink it.
    private mutating func turnLine(_ c: RouteCorner, left: Double, way seen: [Double], firm: Int, soon: Int, behind queued: Double? = nil, count: Int, _ dt: Double) -> RoadLine? {
        guard let road = newRoadHere(), let path = route?.path else { return nil }
        // The first metres go the way the car is being steered this moment: the gyro knows that better than the model,
        // which is a little late into a turn and out of it.
        var way = seen
        if pace > 2, queued == nil {
            let reach = max(5, min(12, pace * 1.5)), from = -headingBias * .pi / 180 + bend * LineSteadier.leadOfRearWheels
            for i in way.indices where Double(i) < reach {
                let w = pow(1 - Double(i) / reach, 2)
                way[i] += remainder(from + bend * (Double(i) + 0.5) - way[i], 2 * .pi) * w
            }
        }
        let to = atan2(road.way.x, road.way.y), side = left < 0 ? -1.0 : 1.0
        // A turn does not begin by swinging the other way: where the path does that just before, that bit is left out.
        func fair(_ k: Int) -> Int {
            var j = k
            while j > 6, j > k - 14, (way[j - 1] - way[j - 6]) * side < -0.04 { j -= 1 }
            return j
        }
        // Further out than three seconds the model's path is too often wrong near a junction to draw by, unless the car
        // is moving and the path comes round into the new road's lane about where that is believed to be: then all
        // the model is sure of counts.
        var spot = SIMD2<Double>.zero, lands = false
        for i in way.indices {
            if abs(remainder(to - way[i], 2 * .pi)) < 0.26 { lands = abs(simd_dot(spot - road.point, SIMD2(road.way.y, -road.way.x))) < 3; break }
            spot += SIMD2(sin(way[i]), cos(way[i])) * RoadLine.step
        }
        fit += ((lands ? max(0, min(1, pace / 1.5)) : 0) - fit) * (1 - exp(-dt / 0.4))
        // Nobody keeps turning past the road they are turning onto: a path that swings on beyond it ends there.
        let over = way.firstIndex { remainder($0 - to, 2 * .pi) * side > 0.1 } ?? way.count
        let n = fair(min(way.count, over, soon + Int(Double(max(0, way.count - soon)) * fit)))
        // Past it the old road runs on as the map bends it, as far as the junction.
        let last = n > 2 ? (way[n - 1] + way[n - 2] + way[n - 3]) / 3 : n > 0 ? way[n - 1] : -headingBias * .pi / 180 + bend * LineSteadier.leadOfRearWheels
        let from = path.bearing(at: min(along + Double(n), c.start))
        func old(_ i: Int) -> Double {
            i < n ? way[i] : last + max(-0.6, min(0.6, Geo.wrap180(path.bearing(at: min(along + Double(i), c.start)) - from) * .pi / 180))
        }
        func ahead(_ q: SIMD2<Double>, _ d: Double) -> Double? {
            let cross = sin(d) * road.way.y - cos(d) * road.way.x, gap = road.point - q
            return abs(cross) > 0.12 ? (gap.x * road.way.y - gap.y * road.way.x) / cross : nil
        }
        // Walk out along it to where an ordinary turn has to begin to come out in the new lane. Where the model shows
        // the road that is as late as can be; beyond, a slip lane or ramp on the map may begin it sooner.
        var spots: [SIMD2<Double>] = [.zero], begin: Int?, arrive: Int?
        for i in 0..<(count - 1) {
            let d = old(i), q = spots[i], remaining = remainder(to - d, 2 * .pi)
            if arrive == nil, abs(remaining) < 0.26 { arrive = i }
            // No turn begins before a vehicle that is waiting for the same junction.
            if begin == nil, arrive == nil, Double(i) > (queued ?? -9) + 3, let a = ahead(q, d) {
                let usual = RouteCorner.tangent(for: remaining * 180 / .pi)
                if a < (i < n || c.sweep <= 22 ? usual : max(usual, min(45, c.sweep))) { begin = i }
            }
            if i >= n, begin != nil || arrive != nil { break }
            spots.append(q + SIMD2(sin(d), cos(d)) * RoadLine.step)
        }
        guard begin != nil || arrive != nil else { return nil }
        // The junction is already behind, or the new road lies the other way: nothing to curve onto.
        if begin == 0, let a = ahead(.zero, old(0)), a < -6 { return nil }
        if queued != nil, let b = begin, let a = ahead(spots[b], old(b)), a < -6 { return nil }
        if let b = begin, b <= n, arrive == nil || arrive! > b { begin = fair(b) }
        let geometric = min(begin ?? count, arrive ?? count), there = arrive.map { $0 < n } ?? false
        // Is the model itself turning, a fair part of what a turn begun there would have by the end of its path? Changing its mind for a moment does not count: agreement builds up and fades over about a second.
        let room = 2 * RouteCorner.tangent(for: left * 180 / .pi) + 2
        if there { accord += (1 - accord) * (1 - exp(-dt / 0.6)) } else if n > 3 {
            let due = abs(left) * max(0, min(1, Double(n - 1 - geometric) / room)), taken = (way[n - 1] - way[0]) * side
            accord += (max(0, min(1, taken / (0.15 + due * 0.35))) - accord) * (1 - exp(-dt / 0.6))
        }
        // Where it is, its path counts to the end and the curve carries on from there. Where it is not, the map may
        // begin the turn sooner, but never within the next second's driving: that far the car's way is as good as known.
        var wish = odometer.gone + Double(max(geometric, n)) * accord + Double(max(geometric, min(firm, n))) * (1 - accord)
        // A solid line on that side runs up to the junction: the turn begins only where it ends. Unless the model is
        // plainly turning already.
        let open = queued == nil ? (side < 0 ? solid.left : solid.right) - 4 : -.infinity
        wish += max(0, min(25, open - wish)) * (1 - accord)
        // Kept as a place on the ground, so it does not lag as the car comes up to it.
        turnAt = turnAt.map { $0 + (wish - $0) * (1 - exp(-dt / 0.4)) } ?? wish
        let start = max(0, min(Double(spots.count - 1), turnAt! - odometer.gone)), k = min(Int(start), max(0, spots.count - 2))
        let d = old(Int(start)), ray = SIMD2(sin(d), cos(d)), q = spots.count > 1 ? spots[k] + (spots[k + 1] - spots[k]) * (start - Double(k)) : .zero
        var line = RoadLine(points: Array(spots.prefix(Int(start) + 1)), along: [])
        // From there on, one metre at a time: the curve, then the new road.
        var tail: [SIMD2<Double>] = [q], p = q, far = 0.0, lean = remainder(to - d, 2 * .pi), end = to
        // A path that has already come round to the new road and gone on is on it, wherever it points by then.
        if arrive.map({ Double($0) < start }) ?? false { if abs(lean) > 0.4 { end = d; lean = 0 } }
        // Most of the way round, the car is coming out wherever in the new road's width it will: only the direction
        // is left to finish. Before that the curve aims for the lane.
        else if abs(left) >= 0.7, abs(lean) >= 0.26, let a = ahead(q, d) {
            // At its speed the car cannot turn tighter than this, braking as hard as people do. If the new road
            // would need it to, the road must lie further on than was thought.
            let tight = max(4, min(RouteCorner.tangent(for: lean * 180 / .pi), max(0, pace * pace - 8 * start) / 4 * tan(abs(lean) / 2)))
            let push = start < Double(max(firm, Int(Double(n) * accord))) ? max(0, tight - a) : 0
            if push > 0.5, corner.map({ !laneIsKnown($0) }) ?? true { newRoad?.place(push * (ray.x * road.way.y - ray.y * road.way.x), sigma: 2, share: dt / 0.5) }
            guard let curve = TurnCurve(exit: road.point - q + ray * push, way: road.way, ray: ray, sweep: c.sweep > 22 ? c.sweep : 0) else { return nil }
            tail = curve.points(step: RoadLine.step).map { q + $0 }
            far = Double(tail.count) - curve.joins
            p = q + curve.landing + road.way * far
            tail.append(p)
            lean = 0
        }
        // Along the new road, with the bends the map shows there.
        let mapPoint = direction.flatMap { mapped(c, $0) }.map { odometer.frame.view($0.point) } ?? road.point
        let first = c.end + 4 + max(0, simd_dot(p - mapPoint, road.way) - far)
        while tail.count + line.points.count < count + 1 {
            // Coming out of the model's own turn, the last few degrees ease in.
            let t = min(1, far / (8 + 16 * abs(lean))), ease = lean * (1 - t * t * (3 - 2 * t))
            let b = end - ease + max(-0.6, min(0.6, Geo.wrap180(path.bearing(at: min(path.length, first + far + 0.5)) - c.exit) * .pi / 180))
            p += SIMD2(sin(b), cos(b)) * RoadLine.step
            far += RoadLine.step
            tail.append(p)
        }
        var t = Double(line.points.count) - start
        while line.points.count < count, t < Double(tail.count - 1) {
            let i = Int(t)
            line.points.append(tail[i] + (tail[i + 1] - tail[i]) * (t - Double(i)))
            t += RoadLine.step
        }
        credit = Eased(start)
        return line
    }

    // MARK: Junctions

    /// The turn being approached or taken, while there is still a real change of direction to come.
    private var turning: (corner: RouteCorner, side: Int, left: Double)? {
        guard let c = corner, let h = direction, abs(c.angle) > 45 else { return nil }
        let left = c.left(from: h)
        return abs(left) > 28 && left * c.angle > 0 ? (c, c.angle < 0 ? -1 : 1, left) : nil
    }

    /// The turn the route has next, for a car that has not moved yet and so does not know which way it faces.
    private var sideAhead: Int {
        guard direction == nil || corner == nil, onRoute, let m = maneuver, m.along - along < 45 else { return 0 }
        switch m.kind {
        case .left, .uTurn: return -1
        case .right: return 1
        default: return 0
        }
    }

    /// The light that counts right now; nothing once the car is past the stop line.
    var signalNow: Light {
        // Only a line that was really seen can be behind the car: a guess must not hide a red light.
        if let s = stopAt, stopFound, odometer.gone > s + 1 { return .none }
        if let c = corner, c == entered { return .none }
        return signals.light
    }

    /// Works out where to stop for the junction ahead, how far the line may run, and where the turn arrows go.
    private mutating func approach(_ line: RoadLine, _ h: Double, _ dt: Double) {
        let gone = odometer.gone, turn = turning
        var expected: Double?
        if let turn {
            // The line starts to swing round about where the junction starts.
            let begin = line.points.indices.dropLast().first { i in
                let d = line.points[i + 1] - line.points[i]
                return abs(atan2(d.x, d.y)) > 0.16 && atan2(d.x, d.y) * turn.left > 0
            }
            expected = begin.map { Double($0) } ?? max(0, turn.corner.start - along)
        } else if signals.light != .none, let d = signals.distance {
            // American signals hang on the far side.
            expected = view?.halt ?? max(6, d - 26)
        }
        if let s = stopAt, stopFound, gone > s + (turn == nil ? 6 : 60) {
            stopAt = nil
            stopFound = false
            stops.reset()
            // Lamps still far off belong to a junction yet to come.
            if (signals.distance ?? 0) < 60 { signals.leave(at: clock) }
        }
        if let turn, let s = stopAt, (stopFound && gone > s + 1) || (Geo.wrap180(h - turn.corner.entry) * Double(turn.side) > 14 && turn.corner.at - along < 25) {
            entered = turn.corner
        }
        let passed = stopFound && stopAt.map { gone > $0 + 1 } ?? false || (turn != nil && turn!.corner == entered)
        if let e = expected, !passed {
            // Lamps hang at the line or up to 60 metres behind it. How far they are is known roughly, from their size.
            let lamps = signals.light == .none ? nil : signals.distance
            let from = max(1, min(e - 14, lamps.map { $0 - 60 } ?? .infinity)), to = max(from + 1, turn == nil ? (lamps ?? 20) * 1.5 + 4 : e + 7)
            if let line = stops.first(in: (gone + from)...(gone + to), chosen: stopFound ? stopAt : nil, gone: gone) {
                // Found: from now on it is tied to the ground, and only better looks at it move it a little.
                stopAt = stopFound ? stopAt! + (line - stopAt!) * (1 - exp(-dt / 0.12)) : line
                stopFound = true
            } else if stopFound {
                // Close up the hood covers the line, so there it stays where it was last seen.
                if stopAt! - gone > 7 { stopFound = false }
            } else {
                // A guess always stays ahead of the car.
                let guess = gone + max(2.5, e - 1)
                stopAt = max(gone + 2.5, stopAt.map { $0 + (guess - $0) * (1 - exp(-dt / 0.7)) } ?? guess)
            }
        } else if turn == nil, expected == nil, !passed { stopAt = nil; stopFound = false }

        let view = drawn?.pose ?? pose(height: 1.3)
        if scene.camera == nil { scene.start(pose: view, facing: odometer.facing) }
        wish = nil
        if let turn, let camera = scene.camera, !sign.stands, turn.corner != signed, let curve = turnCurve(turn.corner, heading: h) {
            // On the far side of the junction, straight in front of the driver, where a real sign for a sharp bend
            // would stand, square to the old road and turned a little toward the new one.
            let left = turn.left * .pi / 180, start = curve.lead > 0 ? line.at(curve.lead) : .zero
            // The roads of a hairpin only cross far beyond the junction, if at all: there its own beginning counts.
            let sharp = turn.corner.hairpin && !turn.corner.around
            let across = sharp ? min(curve.ahead, max(4, curve.ahead - RouteCorner.tangent(for: turn.corner.angle)) + 20) : curve.ahead
            let spot = start + curve.ray * (across + 5) + SIMD2(sin(left), cos(left)) * 1.5
            let w = SignAnchor.Wish(place: SIMD3(spot.x, spot.y, profile.height(at: simd_length(spot))), face: (Geo.wrap180(turn.corner.entry - h) + turn.corner.angle * 0.15) * .pi / 180,
                                    side: turn.side, left: across + curve.lead - (sharp ? 6 : 0), bent: turn.corner.hairpin, early: pace * 8)
            wish = w
            if sign.stand(w, from: camera, pose: view, seeing: clock - looked < 0.5, vehicles: around, lamps: lit) { signed = turn.corner }
        }
        if let camera = scene.camera { sign.ease(wanted: turn != nil, from: camera, edge: drawn?.half ?? 0.6, vehicles: around, dt: dt) }

        // Red and yellow both mean stopping here. The line keeps its colour: the bar says where, and what lies beyond
        // waits faintly until the light turns.
        let now = signalNow, stopping = now == .red || now == .yellow
        hold.move(to: stopping ? 1 : 0, time: stopping ? 0.6 : 0.8, dt: dt)
        // A bar only on a line that was really seen.
        let sure = stopFound
        if let s = stopAt, s - gone > 3 {
            // The bar lies along the paint, whichever way the blue line already bends there.
            let face = stops.face(at: s) ?? odometer.facing
            stopFace = bar.value < 0.02 ? face : stopFace + remainder(face - stopFace, 2 * .pi) * (1 - exp(-dt / 0.3))
        }
        // Queueing behind someone, their bumper is the place to stop.
        let behind = [leadNow.map { gone + $0.y }, leader.isSeen(at: clock) ? { p in abs(p.x) < 1.6 && p.y > 3 ? gone + p.y - Leader.tail : nil }(odometer.frame.view(leader.now(at: clock))) : nil, tail.flatMap { clock - $0.time < 0.8 ? $0.place : nil }].compactMap { $0 }.min()
        let queueing = behind.map { b in stopAt.map { b < $0 + 5 } ?? true } ?? false
        bar.move(to: stopping && sure && !queueing ? 1 : 0, time: 0.4, dt: dt)
        if stopping { red.move(to: now == .red ? 1 : 0, time: 0.3, dt: dt) }
    }

    /// The rear of the car ahead.
    private var leadNow: SIMD2<Double>? {
        guard leader.isSeen(at: clock) else { return nil }
        let p = odometer.frame.view(leader.now(at: clock)), rear = p * (1 - Leader.tail / max(Leader.tail, simd_length(p)))
        return rear.y > 2 ? rear : nil
    }

    /// The line as it is held now.
    private var drivenLine: RoadLine? {
        steadier.line
    }

    /// For hiding the line. A vehicle that was right in front a moment ago is still there, even if neither model says so.
    private var leadShown: SIMD2<Double>? {
        // Only while both stand: once they move, it is no longer where it waited.
        leadOff ? nil : leadNow ?? queue.flatMap { q in clock - q.time < 1.5 && pace < 0.7 && simd_length(leader.pace) < 1 ? odometer.frame.view(q.place) : nil }.flatMap { $0.y > 2 ? $0 : nil }
    }

    /// Where the map stops being a road: the last stretch often swings off it to reach a pin in a car park or a yard.
    static func finish(of path: RoutePath, after last: Double) -> Double {
        let end = path.length
        for s in stride(from: max(last + 25, end - 70), to: end - 4, by: 2) where s > 20 {
            let before = Geo.bearing(path.coordinate(at: s - 18), path.coordinate(at: s - 1))
            let after = Geo.bearing(path.coordinate(at: s + 1), path.coordinate(at: min(end, s + 10)))
            if abs(Geo.wrap180(after - before)) > 40 { return s }
        }
        return end
    }

    /// GPS gives a speed once a second and late. The picture shows the car's motion twenty times a second, but may be a
    /// bit off. So the picture sets the pace, put right by GPS. Taking GPS for the speed of this very moment would have
    /// the car metres too far on after braking, right where a turn begins.
    private mutating func settlePace(_ dt: Double) {
        guard let v = view, clock - v.time < 0.4 else { pace += (speed - pace) * (1 - exp(-dt / 0.3)); return }
        let seen = max(0, v.motion.x)
        paceSeen += (seen - paceSeen) * (1 - exp(-dt / 0.12))
        paces.append((clock, paceSeen))
        if paces.count > 150 { paces.removeFirst(60) }
        paceMend += (paceOff - paceMend) * (1 - exp(-dt / 0.25))
        // Both say the car stands still: then it does, whatever the picture's small tremble.
        pace = speed < 0.4 && paceSeen < 0.7 ? 0 : max(0, paceSeen + paceMend)
    }

    // MARK: Position

    mutating func advance(to time: Double) {
        let dt = min(0.5, max(0, time - clock))
        clock = max(clock, time)
        guard let path = route?.path, dt > 0 else { return }
        settlePace(dt)
        if case let now = coming, now != asked { asked = now; askedAt = clock }
        let predicted = fixAlong + min(2 * max(speed, pace), max(0, odometer.gone - fixGone)) + pace * dt
        along += pace * dt
        let error = predicted - along
        along += abs(error) > 50 ? error : error * (1 - exp(-dt / 0.5))
        followCorner(path, dt)
        followNewRoad(dt)
        along = max(0, min(path.length, along))
        if let g = position, let h = direction {
            position = Geo.coordinate(from: g, east: pace * dt * sin(h * .pi / 180), north: pace * dt * cos(h * .pi / 180))
        }
        reckon(path, dt)
        // The gyro's last reading is a little older than the picture, now by nothing and now by a whole reading. In a turn that
        // is many pixels, and everything drawn would tremble against the road. So the time in between is made up for.
        let aim = heading.turned * .pi / 180 + turnRate * max(0, min(0.1, clock - (lastMotion ?? clock))), turned = aim - aimed
        aimed = aim
        let before = odometer.frame
        odometer.move(pace * dt, turned: turned, drift: -headingBias * .pi / 180, at: clock)
        let went = before.view(odometer.here)
        scene.carry(right: went.x, ahead: went.y, turned: turned, dt: dt)
        steady(path, turned, dt)
    }

    /// Moves the car by speed and gyro heading. On a straight road it is held to the route; in a turn it runs
    /// free, because drivers do not follow the square corners on the map.
    private mutating func reckon(_ path: RoutePath, _ dt: Double) {
        let onLine = onRoad(along) ?? path.smoothed(at: along)
        guard let h = direction, var p = placed else { placed = onLine; return }
        let a = h * .pi / 180
        p = Geo.coordinate(from: p, east: pace * dt * sin(a), north: pace * dt * cos(a))
        let bend = abs(Geo.wrap180(path.bearing(at: along + 14) - path.bearing(at: along - 8)))
        let aligned = (bend < 12 || (behind.map { along < $0.end + 20 } ?? false)) && abs(Geo.wrap180(h - (behind.map { along < $0.end + 16 ? $0.exit : path.bearing(at: along) } ?? path.bearing(at: along)))) < (behind.map { along < $0.end + 20 } ?? false ? 16 : 9) && corner.map { along < $0.start - 12 } ?? true
        let gap = Geo.offset(from: p, to: onLine)
        if aligned || hypot(gap.east, gap.north) > 30 {
            let k = hypot(gap.east, gap.north) > 30 ? 1 : 1 - exp(-dt / 0.7)
            p = Geo.coordinate(from: p, east: gap.east * k, north: gap.north * k)
            if let g = position {
                let o = Geo.offset(from: p, to: g), j = 1 - exp(-dt / 2)
                bias.east += (o.east - bias.east) * j
                bias.north += (o.north - bias.north) * j
            }
        } else if let g = position {
            // GPS keeps only a light hand on it, minus the error it had on the straight.
            // GPS wanders while the car stands still, so then it is ignored.
            let o = Geo.offset(from: p, to: g), k = speed < 1 ? 0 : 1 - exp(-dt / 12)
            p = Geo.coordinate(from: p, east: (o.east - bias.east) * k, north: (o.north - bias.north) * k)
        }
        placed = p
    }

    private var direction: Double? { heading.heading.map { Geo.wrap360($0 + headingBias) } }
    // MARK: Corners

    /// The route line, kept straight where it leaves the last corner.
    private func onRoad(_ s: Double) -> CLLocationCoordinate2D? {
        guard let path = route?.path else { return nil }
        guard let b = behind, s < b.end + 16 else { return path.smoothed(at: s) }
        let joint = path.smoothed(at: min(path.length, b.end + 16)), back = s - (b.end + 16), a = b.exit * .pi / 180
        return Geo.coordinate(from: joint, east: back * sin(a), north: back * cos(a))
    }

    /// Keeps track of the corner being approached or taken, and of how far through it the car is.
    private mutating func followCorner(_ path: RoutePath, _ dt: Double) {
        if corner == nil, let next = corners.first(where: { $0.at > along - 4 && $0.start - along < 75 }) {
            corner = next
            newRoad = nil
            turnAt = nil
            accord = 0
            fit = 0
        }
        guard let c = corner, let h = direction else { return }
        let side = c.angle > 0 ? 1.0 : -1.0, done = c.around ? 1 - c.left(from: h) * side / abs(c.angle) : Geo.wrap180(h - c.entry) * side / abs(c.angle)
        guard let here = placed else { return }
        // Distance past the start of the new road, measured along it.
        let o = Geo.offset(from: c.exitPoint, to: here), a = c.exit * .pi / 180
        let past = o.east * sin(a) + o.north * cos(a) + 4, aside = o.east * cos(a) - o.north * sin(a)
        if abs(Geo.wrap180(c.exit - h)) < 13 || done > 1 || (done > 0.6 && past > 22) {
            // Round the corner: pick the route up again on the new road.
            along = max(along, min(path.length, c.end + max(0, past)))
            fixAlong = along
            fixTime = clock
            fixGone = odometer.gone
            if past > -4 || abs(aside) < 7 { finishCorner() }
        } else if done > 0.12 {
            // Turning: the distance along the map means little here, the turn itself shows the progress.
            let target = c.at - 8 + (c.around ? 7.5 : 16) * max(0, min(1, (done - 0.12) / 0.74))
            along += (target - along) * (1 - exp(-dt / 0.25))
        } else if along > c.at - 5 {
            // The map says the corner is here but the car has not turned yet, so it is not.
            along = c.at - 5
        } else if along > c.end + 30 { corner = nil }
        // How tightly the car is turning shows how far away the new road is: on an arc the two are tied together.
        if !c.around, !laneIsKnown(c), done > 0.1, done < 0.8, speed > 2.5, bend * side > 0.022, let curve = turnCurve(c, heading: h) {
            let left = max(8, abs(Geo.wrap180(c.exit - h))) * .pi / 180
            let felt = tan(left / 2) / (bend * side), error = max(-6, min(6, felt - curve.ahead))
            newRoad?.place(-side * error * sin(left), sigma: 2, share: dt / 0.35)
        }
    }

    private mutating func finishCorner() {
        guard let c = corner else { return }
        corners.removeAll { $0.at <= c.at }
        corner = nil
        stopAt = nil
        stopFound = false
        stops.reset()
        signals.leave(at: clock)
        // From here the car counts as being on the new road, wherever in its width it came out.
        behind = c
        turnedAt = clock
        placed = onRoad(along)
        // Which side of its lane the car kept on the old road says nothing about the new one.
        laneShift = Eased(0)
        laneSeenAt = -.infinity
        lanes.reset()
        newRoad = nil
        turnAt = nil
        furtherIn = 0
    }

    /// The new road as the map has it, laid on the ground from where the car is thought to be.
    private func mapped(_ c: RouteCorner, _ h: Double) -> (point: SIMD2<Double>, way: Double)? {
        // Further into the road is to the left after a right turn, and to the right after a left turn.
        let further = Double(furtherIn) * LaneMap.laneWidth * (c.angle < 0 ? 1 : -1)
        if laneIsKnown(c), let road = onPicture?.road { return (road.point + SIMD2(cos(road.way), -sin(road.way)) * further, road.way) }
        guard let car = placed else { return nil }
        let lane = exits.first { $0.corner == c }?.lane ?? .init(right: RouteCorner.usualShift(c.angle))
        let a = h * .pi / 180, b = (c.exit - h) * .pi / 180, o = Geo.offset(from: car, to: c.exitPoint)
        let p = SIMD2(o.east * cos(a) - o.north * sin(a), o.east * sin(a) + o.north * cos(a)) + SIMD2(cos(b), -sin(b)) * (lane.right + (exit(c) == nil ? 0 : further))
        return (odometer.frame.ground(p), odometer.facing + b + lane.slant)
    }

    /// Which of the new road's lanes to come out in: the nearest one. From the second of two lanes that turn it is the second,
    /// and with the car already too close to get into the nearest one without a jerk, the next.
    private mutating func chooseLane(_ c: RouteCorner) {
        guard let e = exit(c), furtherIn < e.lane.more, laneIsLikely(c) else { return }
        let side = c.angle < 0 ? -1 : 1, togo = c.start - along
        if e.turning > 1, furtherIn == 0, togo < 60, togo > 4, let l = lanes.layout {
            let inside = side < 0 ? max(l.left, l.leftBarred ? 1 : 0) : max(l.right, l.rightBarred ? 1 : 0)
            furtherIn = min(inside, e.turning - 1, e.lane.more)
        }
        guard laneIsKnown(c), let left = turning?.left, let road = newRoadHere(), road.way.x * Double(side) > 0.3 else { return }
        // Metres straight on to where the lane is crossed, and how many a turn at this speed needs at least.
        let ahead = road.point.x * road.way.y / road.way.x * -1 + road.point.y
        let radius = max(side < 0 ? 6.5 : 6, min(side < 0 ? 12 : 9, pace * pace / 4))
        if ahead < radius * tan(min(abs(left), 120) * .pi / 360) - 0.5 { furtherIn += 1 }
    }

    /// Keeps the new road's place. It starts where the map has it and then lies still on the ground; the map only
    /// counts as one more reading for every stretch driven, because GPS is no wiser standing still.
    private mutating func followNewRoad(_ dt: Double) {
        if let c = corner { chooseLane(c) }
        guard let c = corner, let h = direction, let m = mapped(c, h) else { newRoad = nil; return }
        guard var e = newRoad else {
            newRoad = NewRoad(point: m.point, way: m.way, weight: 1 / 16)
            newRoad?.slide(to: odometer.here)
            return
        }
        // Lanes and small errors shift it by a few metres. Far more than that means the car itself was thought to be somewhere
        // else, as after a tunnel or before the first good fix: then the map's word is fresh, and what was held is not.
        if abs(e.right(of: m)) > 15 {
            newRoad = NewRoad(point: m.point, way: m.way, weight: 1 / 16)
            newRoad?.slide(to: odometer.here)
            turnAt = nil
            return
        }
        // Both the lane and the car's place are known: then that is where it goes, and nothing seen on the way moves it.
        if laneIsKnown(c) {
            let k = 1 - exp(-dt / 0.4)
            e.slide(to: odometer.here)
            e.point -= e.across * (e.right(of: m) * k)
            e.way += remainder(m.way - e.way, 2 * .pi) * k
            e.weight = 4
            newRoad = e
            return
        }
        // What was learned far back fades as the car nears and sees better.
        e.weight = max(1 / 16, e.weight * exp(-pace * dt / 25))
        e.place(-e.right(of: m), sigma: exit(c) != nil ? 3 : 4, share: pace * dt / 30)
        e.way += remainder(m.way - e.way, 2 * .pi) * (1 - exp(-pace * dt / 30))
        newRoad = e
    }

    /// Where the model's path has swung round to run the way of the new road, it shows where that road's lane is.
    /// (Its direction there was tried as evidence too, and misled more often than it helped.)
    private mutating func noteNewRoad(_ v: DrivingView, turn: Double) {
        defer { newRoadSeen = v.time }
        // It knows no U-turns: what it draws then is some other road, or the way of the car ahead.
        guard var e = newRoad, let to = corner, !to.around, !(exit(to) != nil) else { return }
        let then = odometer.frame(at: v.time), c = cos(turn), s = sin(turn)
        let spots = v.path.map { then.ground(SIMD2($0.x * c + $0.y * s, $0.y * c - $0.x * s)) }
        var length = 0.0
        for i in 1..<(spots.count - 1) {
            length += simd_length(spots[i] - spots[i - 1])
            let d = spots[i + 1] - spots[i - 1]
            guard length > 3, simd_length(d) > 0.3, abs(remainder(atan2(d.x, d.y) - e.way, 2 * .pi)) < 0.26 else { continue }
            // The further into its plan, the less the model knows. Looks close together mostly repeat each other, all
            // the more with the car standing.
            let t = DrivingView.times[i], share = max(0.02, min(0.5, v.time - newRoadSeen)) / 0.5 * (pace < 0.5 ? 0.3 : 1)
            e.slide(to: spots[i])
            e.place(simd_dot((spots[i] + spots[i + 1]) / 2 - e.point, e.across), sigma: 1 + 0.15 * t * t + 0.3 * v.doubt[i], share: share)
            newRoad = e
            return
        }
    }

    /// The new road seen from the car: a point on its lane and the way it runs. `extra` tries it further right.
    private func newRoadHere(extra: Double = 0) -> (point: SIMD2<Double>, way: SIMD2<Double>)? {
        guard let e = newRoad else { return nil }
        let b = e.way - odometer.facing, way = SIMD2(sin(b), cos(b))
        return (odometer.frame.view(e.point) + SIMD2(way.y, -way.x) * extra, way)
    }

    /// How far right of the map's place the new road is thought to be.
    private var newRoadShift: Double {
        guard let e = newRoad, let c = corner, let h = direction, let m = mapped(c, h) else { return 0 }
        return e.right(of: m)
    }

    /// The curve onto the new road. `extra` tries the new road a little further right or left. When the corner is
    /// still a way off and the road bends on the way there, the curve begins from a point further up the road.
    private func turnCurve(_ c: RouteCorner, heading h: Double, extra: Double = 0) -> TurnCurve? {
        guard let car = placed, let path = route?.path, let road = newRoadHere(extra: extra) else { return nil }
        let a = h * .pi / 180, way = road.way, exit = road.point
        func local(_ p: CLLocationCoordinate2D) -> SIMD2<Double> {
            let o = Geo.offset(from: car, to: p)
            return [o.east * cos(a) - o.north * sin(a), o.east * sin(a) + o.north * cos(a)]
        }
        if c.around {
            let left = c.left(from: h), done = 1 - abs(left) / abs(c.angle), lean = bend * LineSteadier.leadOfRearWheels
            guard abs(left) > 35 else { return TurnCurve(exit: exit, way: way, ray: SIMD2(sin(lean), cos(lean))) }
            // The map's corner lies about where the car is furthest round. Once the wheel is turned, the turn is on.
            let radius = max(TurnCurve.tightest, min(TurnCurve.widest, abs(simd_dot(exit, SIMD2(way.y, -way.x))) / 2))
            let until = max(0, c.at - along - radius + 1.5) * max(0, 1 - max(0, done - 0.04) / 0.08)
            return TurnCurve(around: exit, way: way, ray: SIMD2(sin(lean), cos(lean)), left: left * .pi / 180 - lean, until: until)
        }
        let off = Geo.wrap180(c.entry - h)
        if c.start - along > 32, abs(off) > 9 {
            let from = c.start - 30, r = off * .pi / 180
            var curve = TurnCurve(exit: exit - local(path.smoothed(at: from)), way: way, ray: SIMD2(sin(r), cos(r)), sweep: c.sweep > 22 ? c.sweep : 0)
            curve?.lead = from - along
            return curve
        }
        // Where the car points says more about the next stretch than the map's idea of the road's direction.
        let hold = max(0, 1 - max(0, abs(off) - 6) / 8) * 0.3, r = off * hold * .pi / 180 + bend * LineSteadier.leadOfRearWheels
        return TurnCurve(exit: exit, way: way, ray: SIMD2(sin(r), cos(r)), sweep: c.sweep > 22 ? c.sweep : 0)
    }

    /// The line with the new road moved sideways by different amounts, for the camera to choose between.
    func cornerChoices() -> [(shift: Double, line: [LinePoint])] {
        guard let route, onRoute, let c = corner, !c.around, let h = direction, abs(Geo.wrap180(c.exit - h)) > 14 else { return [] }
        let shift = newRoadShift
        return stride(from: -6.0, through: 6, by: 1).compactMap { extra in
            guard abs(shift + extra) < 9, let line = freshLine(route.path, heading: h, extra: extra) else { return nil }
            var state = RenderState(car: route.path.coordinate(at: along), heading: h, along: along, pose: CameraPose())
            state.line = line
            state.profile = profile
            return (shift + extra, state.points(range: 55, wholeRoute: true))
        }
    }

    // MARK: Output

    /// `trim` is the hand-set alignment from the phone.
    func pose(height: Double, pitchTrim: Double = 0, yawOffset: Double = 0) -> CameraPose {
        CameraPose(height: seenHeight ?? height, pitch: (pitch.pitch ?? 0) + pitchTrim, roll: roll, yawOffset: yawOffset)
    }

    /// How the camera is mounted, relative to the way the car travels. This is what the driving model needs.
    var mounting: CameraPose { CameraPose(pitch: pitch.fixed ?? 0, roll: roll, yawOffset: yaw) }

    var profile: RoadProfile { rise.isEmpty ? RoadProfile(angle: hillShown.value) : RoadProfile(heights: rise) }

    /// Redraws the line for this moment and eases it toward the newest information.
    private mutating func steady(_ path: RoutePath, _ turned: Double, _ dt: Double) {
        if let l = lanes.layout { laneSeenAt = clock; laneShift.move(to: l.center, time: 0.7, dt: dt) }
        // Lines vanish for a second at every junction; hold the place in the lane before letting it go.
        else if clock - laneSeenAt > 2.5 { laneShift.move(to: 0, time: 3, dt: dt) }
        hillShown.move(to: hill, time: 1.2, dt: dt)
        startSide.move(to: tan(-headingBias * .pi / 180), time: 4, dt: dt)
        if let hoodAt { if startDown == nil { startDown = Eased(hoodAt) }; startDown?.move(to: hoodAt, time: 2, dt: dt) }
        // Only as far as the car gets in the next few seconds: further out the path is a guess, and nobody needs it yet.
        // At a junction that includes the way through. Never over a hilltop, where the road cannot be seen. The end glides,
        // so it does not run out or in faster than the eye takes for granted.
        // A turn that is planned is shown whole, from well before the wheel has to be turned until the car is in the new
        // road: whoever steers has to know it that early. That the camera cannot see round the corner yet changes nothing.
        let through = corner.map { $0.start - along < 22 } ?? false, round = roundTheCorner
        let wish = round ?? max(10, min(sight - odometer.gone, crest, min(70, max(through ? 32 : 24, pace * 3.5))))
        softEnd.move(to: round == nil ? 0 : 1, time: 0.6, dt: dt)
        reachShown += max(-24, min(round == nil ? 18 : 45, (wish - reachShown) / 0.6)) * dt
        // Close behind a vehicle straight ahead, slowly and not turning, is waiting behind it. It may go unseen for a
        // moment. Following someone round a corner is not waiting.
        let turning = pace > 2 && abs(bend) > 0.04
        if let l = leadNow {
            let seen = odometer.frame.ground(l)
            if let was = leadWas, clock - was.time < 3 {
                if clock - was.time >= 1 { leadPace = simd_length(seen - was.place) / (clock - was.time); leadWas = (seen, clock) }
            } else { leadWas = (seen, clock); leadPace = .infinity }
        }
        // Someone driving on at a fair pace is being followed, not waited behind: then the model's path is the guide.
        // And with the car pointing past the vehicle, the driver has made up their mind to go round it.
        let past = leadNow.map { abs($0.x) > (queue == nil ? 1.0 : 1.25) + $0.y * 0.02 } ?? false
        if past, queue != nil, pace > 0.7 { passedAt = clock }
        if let l = leadNow, !past, clock - passedAt > 5, pace < 5.5, leadPace < 2, !turning, l.y < max(16, pace * 3.5) {
            let seen = odometer.frame.ground(l)
            queue = (queue.map { $0.place + (seen - $0.place) * (1 - exp(-dt / 0.5)) } ?? seen, clock)
        } else if let q = queue, past || clock - q.time > 1.5 || pace > 5.5 || turning || leadPace > 3 { queue = nil }
        // Lines that go unread for a moment do not end the suggestion.
        if lanes.layout != nil { linesSeen = clock }
        let target = (planner.advice?.lanes ?? 0) > 0 && clock - linesSeen < 3 ? 1.0 : 0
        if target > 0 { cueSide = planner.advice!.side }
        cue.move(to: target, time: 0.8, dt: dt)
        // Before the car has moved, GPS cannot say which way it faces. It is taken to stand along the route; the model's
        // path needs no compass anyway.
        let h = direction ?? path.bearing(at: along + 6)
        // Below walking pace the ratio means nothing, so the last known bend is kept.
        if pace > 2 {
            bend += (max(-0.15, min(0.15, turned / max(0.01, pace * dt))) - bend) * (1 - exp(-dt / 0.13))
        }
        // Facing away from the route with no turn under way: any line drawn now would be nonsense.
        let lost = corner == nil && abs(Geo.wrap180(h - path.bearing(at: along))) > 100
        guard !lost, var fresh = freshLine(path, heading: h) else { steadier.reset(); band.reset(); return }
        // At a turn the route decides. The model follows the road, or the car ahead, straight on until it sees for itself
        // where to turn; only from then on is its path the better one.
        if let t = self.turning { ownTurn.move(to: takesTheTurn(t.left * .pi / 180) ? 1 : 0, time: 0.4, dt: dt) } else { ownTurn = Eased(0) }
        // Once a U-turn has begun there is nothing the model could add until the car is nearly round.
        let circling = corner.map { $0.around && abs($0.left(from: h)) > 40 && untilRound < 2 } ?? false
        if !circling, let seen = seenLine(expected: fresh, dt) { fresh = seen } else { turnAt = nil }
        // The model drives, the map only knows the way. As long as the two mean the same road, the model's path is the
        // line, as it is: it is right to a few centimetres, and nothing done to it here ever made it better. Where the
        // model would go another way than the route, the line built from the map stands in until they agree again.
        var fits = false
        if queue == nil, !circling, self.turning == nil || ownTurn.value > 0.5 || untilRound < .max, let whole = plain(fresh), let p = plain(fresh, upTo: min(untilRound, shared(whole.line, whole.reach, with: fresh))) {
            fits = p.reach > 9
            let w = max(0, min(1, trust.value))
            for i in fresh.points.indices where i < p.line.points.count { fresh.points[i] += (p.line.points[i] - fresh.points[i]) * w }
        }
        trust.move(to: fits ? 1 : 0, time: 0.5, dt: dt)
        if !circling { join(&fresh) }
        // Behind a car that goes the same way, the line leads up to it.
        var share = 0.0
        if let a = aim(fresh) {
            guide = guide.map { ($0.at + (a.at - $0.at) * (1 - exp(-dt / 0.3)), $0.off + (a.off - $0.off) * (1 - exp(-dt / 0.3))) } ?? (a.at, a.off)
            share = a.share
        } else if following.value < 0.02 { guide = nil }
        following.move(to: share, time: 0.6, dt: dt)
        if following.value > 0.01, let g = guide {
            // As if steering a little more or a little less all the way there.
            let share = min(1, following.value), was = fresh.points
            for i in was.indices.dropFirst() {
                let d = was[min(was.count - 1, i + 1)] - was[i - 1], n = max(0.01, simd_length(d)), t = Double(i) / g.at
                fresh.points[i] += SIMD2(d.y, -d.x) / n * (g.off * share * (t < 1 ? t * t : 1))
            }
        }
        moveOver(&fresh, dt)
        straighten(&fresh)
        approach(fresh, h, dt)
        // The pin only says how far to go. The line stays on the road and stops there.
        let left = max(0, Int(finish - along))
        if left < fresh.points.count { fresh.points.removeLast(fresh.points.count - left) }
        fresh.along = fresh.points.indices.map { odometer.gone + Double($0) }
        steadier.update(fresh, moved: pace * dt, turned: turned, drift: -headingBias * .pi / 180, dt: dt, still: pace < 0.3)
        if let line = steadier.line { band.update(line, moved: pace * dt, turned: turned, drift: -headingBias * .pi / 180, dt: dt, still: pace < 0.3) }

        // One unbroken line, up to the first thing in the way.
        var end = 200.0, beside = 200.0, onIt = false
        // Driving, nobody can be a step ahead of the bumper: then it has turned off, and only its last speed was carried on.
        if leader.isSeen(at: clock), let rear = leadNow, rear.y > 3 || pace < 1, let line = drivenLine { (beside, onIt) = Self.end(of: line, at: odometer.frame.view(leader.now(at: clock))) }
        if let c = cutAt, clock - c.time < 1 {
            // The outline is a little old, and the vehicle has driven on since.
            end = c.place - odometer.gone + (abs(beside - (c.place - odometer.gone)) < 6 ? min(3, simd_length(leader.pace) * (clock - c.time)) : 0)
        }
        // Thought to be right in front, but look after look shows free road there and the car is moving: it has driven off.
        let gone = pace > 1 && cutAt == nil && cuts.count > 1 && cuts.allSatisfy { clock - $0.time < 1.6 } && (leadNow.map { $0.y < 6 } ?? false)
        // The outline shows exactly where the vehicle stands. Its distance as the driving model has it is rougher, but it
        // also ends a line that would run past beside it.
        if !gone, beside < end - (onIt ? 14 : 5) { end = beside }
        leadOff = gone
        if let c = cutAt, clock - c.time < 0.6, pace > 1, let l = leadNow, let line = drivenLine,
           let i = line.points.indices.min(by: { simd_length_squared(line.points[$0] - l) < simd_length_squared(line.points[$1] - l) }) { leadOff = Double(i) < min(end, c.place - odometer.gone) - 2.5 }
        // Where it passes behind that vehicle in the picture, it does not come out again on the other side.
        if let l = leadShown, let line = drivenLine {
            for (i, p) in line.points.enumerated() where Double(i) < end && p.y > l.y && abs(p.x / p.y - l.x / l.y) < 1.1 / l.y { end = Double(i); break }
        }
        // It ends a little short of the bumper, so that the outlines, which waver, have nothing left to cut off.
        end = min(max(2, end - max(0, min(1.2, (end - 6) * 0.15))), 80)
        if cutShown.value > 80 { cutShown = Eased(80) }
        let coming = end < cutShown.value
        cutShown.move(to: end, time: coming ? 0.3 : 0.9, dt: dt)
    }

    /// Up to a turn people drive straight on, or lean over evenly, and then turn. The pieces the line is made of there, the
    /// model's way, the kerb and the map, each add a small bend of their own, and together they look like a snake. So from
    /// the car to where the turn begins it is one even curve that bends only one way.
    private func straighten(_ line: inout RoadLine) {
        guard let t = turning, !t.corner.around else { return }
        let p = line.points, side = Double(t.side)
        func way(_ i: Int) -> Double { let d = p[i + 1] - p[i]; return atan2(d.x, d.y) }
        // Well into the turn, and from there back to where it began.
        guard let deep = (0..<max(0, p.count - 1)).first(where: { way($0) * side > abs(t.left) * .pi / 180 * 0.4 }), deep > 10 else { return }
        var b = deep
        while b > 6, way(b) * side > atan2(p[b].x, p[b].y) * side + 0.14 { b -= 1 }
        guard b > 9 else { return }
        // It starts the way the car is going and reaches that place with a single, even bend.
        let end = p[b], first = p[1] - p[0], start = simd_length(first) > 0.01 ? simd_normalize(first) : [0, 1]
        let middle = start * (simd_dot(end, start) / 2)
        // Close to the turn there is no room left to change anything.
        let share = min(1, Double(b - 9) / 8)
        for i in 1..<b {
            let u = Double(i) / Double(b), q = middle * (2 * u * (1 - u)) + end * (u * u)
            line.points[i] += (q - p[i]) * share
        }
    }

    /// How far from the kerb people drive up to a right turn; measured on the test drives, 2.1 to 3.2 metres.
    private static let berth = 2.6
    /// Before a right turn the way leads along the kerb. Where the road widens into a lane for the turn, the model stays with
    /// the lane that goes straight on, and so would the line.
    private mutating func moveOver(_ line: inout RoadLine, _ dt: Double) {
        let p = line.points
        var want = 0.0, begin = p.count
        if let t = turning, t.side > 0, !t.corner.around, queue == nil, pace > 2, clock - kerb.time < 0.7, p.count > 20 {
            begin = (0..<p.count - 1).first { let d = p[$0 + 1] - p[$0]; return atan2(d.x, d.y) > 0.17 } ?? p.count
            if Double(begin) < pace * 8, begin > 8 {
                let edge = kerb.points.map(odometer.frame.view)
                // How far the kerb lies beside the line where it can be seen, well before the corner opens.
                let gaps = stride(from: 5, through: min(36, begin - 3), by: 1).compactMap { i -> Double? in
                    let way = simd_normalize(p[i + 1] - p[i - 1]), across = SIMD2(way.y, -way.x)
                    for (a, b) in zip(edge, edge.dropFirst()) {
                        let u = simd_dot(a - p[i], way), v = simd_dot(b - p[i], way)
                        if u <= 0, v > 0 { let q = a + (b - a) * (-u / max(0.01, v - u)); return simd_dot(q - p[i], across) }
                    }
                    return nil
                }.sorted()
                // The narrowest place on the way counts. At a side street the kerb is gone for a few metres, and moving over
                // into that gap and back again would look as if the way were not clear.
                if gaps.count > 8, lineBeside < 0.35 { want = max(0, min(2.4, gaps[gaps.count / 10] - Self.berth)) }
            }
        }
        over.move(to: want * (1 - min(1, max(0, ownTurn.value))), time: 0.7, dt: dt)
        guard over.value > 0.03, p.count > 6 else { return }
        // Across the first seconds' driving, then held to the corner, and gone by the time the new road is reached.
        let reach = max(12, pace * 1.8), from = Double(min(begin, p.count))
        for i in 1..<(p.count - 1) {
            let d = p[i + 1] - p[i - 1], n = max(0.01, simd_length(d))
            let u = min(1, Double(i) / reach), rise = u * u * (3 - 2 * u), v = max(0, min(1, (Double(i) - from) / 16)), fall = 1 - v * v * (3 - 2 * v)
            line.points[i] += SIMD2(d.y, -d.x) / n * (over.value * rise * fall)
        }
    }

    /// Metres beside the lane expected there that are left alone, a lane more and what GPS may be off, and over how many the line comes back.
    private static let lanes = 4.5, back = 14.0
    /// Whatever way the line comes round a corner, it goes on in the road the route takes: not on the pavement beside it, nor
    /// across the island into the other half. A lane more or less is left to whoever drew the turn.
    private func join(_ line: inout RoadLine) {
        guard let t = turning, !t.corner.around, let road = newRoadHere() else { return }
        let across = SIMD2(road.way.y, -road.way.x), to = atan2(road.way.x, road.way.y), p = line.points
        guard let from = (0..<p.count - 1).first(where: { let d = p[$0 + 1] - p[$0]; return abs(remainder(to - atan2(d.x, d.y), 2 * .pi)) < 0.7 }) else { return }
        for i in from..<p.count {
            let off = simd_dot(p[i] - road.point, across), band = laneIsKnown(t.corner) ? max(Self.tight, onPicture?.spread ?? 0) : laneIsLikely(t.corner) ? Self.loose : Self.lanes, over = off - max(-band, min(band, off))
            let u = min(1, Double(i - from) / Self.back), w = u * u * u * (u * (6 * u - 15) + 10)
            line.points[i] -= across * (over * w)
        }
    }

    /// Does the driving model's path go round the corner itself, and come out about where the new road is?
    private func takesTheTurn(_ left: Double) -> Bool {
        guard plan.count > 4, let road = newRoadHere() else { return false }
        let p = plan.map(odometer.frame.view), side = left < 0 ? -1.0 : 1.0, to = atan2(road.way.x, road.way.y)
        for i in p.indices.dropFirst(2) where p[i].y > 1 || abs(p[i].x) > 2 {
            let d = p[i] - p[i - 1]
            guard simd_length(d) > 0.2 else { continue }
            let way = atan2(d.x, d.y)
            // Most of the way round is enough: how it goes on from there is plain.
            if way * side > abs(left) * 0.6 {
                let off = simd_dot(p[i] - road.point, SIMD2(road.way.y, -road.way.x)), togo = remainder(to - way, 2 * .pi)
                guard let c = corner, laneIsLikely(c) else { return abs(off) < 4 + 14 * abs(sin(togo)) }
                // Where the lane is known, a path into another one is not the turn that is wanted. What is left of the turn
                // still takes the path a few metres on towards the new road.
                let room = laneIsKnown(c) ? 1.2 : Self.loose - 0.3, rest = 1 - cos(togo), short = off * side
                return short > 3 * rest - room && short < 16 * rest + room
            }
        }
        return false
    }

    /// How far along the line the car has taken the turn that comes next, once that turn is near.
    private var roundTheCorner: Double? {
        guard let t = turning, let line = drivenLine, line.points.count > 12 else { return nil }
        let p = line.points, side = Double(t.side)
        func way(_ i: Int) -> Double { let d = p[i + 1] - p[i]; return atan2(d.x, d.y) * side }
        guard let begin = (0..<p.count - 1).first(where: { way($0) > 0.17 }), Double(begin) < max(45, pace * 8) else { return nil }
        let whole = abs(t.left) * .pi / 180 * 0.85
        // Past half a turn the angle starts over, so it is added up on the way.
        var sum = way(begin)
        for i in (begin + 1)..<(p.count - 1) {
            sum += remainder(way(i) - way(i - 1), 2 * .pi)
            if sum > whole { return min(80, Double(i) + 9) }
        }
        return min(80, Double(p.count - 1))
    }

    /// How far ahead the road can be seen before it drops away behind a rise.
    private var crest: Double {
        let hills = profile, eye = max(0.8, seenHeight ?? 1.3)
        var top = -Double.infinity, at = 0.0
        for d in stride(from: 8.0, through: 110, by: 2) {
            let look = (hills.height(at: d) - eye) / d
            if look > top { top = look; at = d } else if look < top - 0.003 { return at }
        }
        return .infinity
    }

    /// How far along the line a vehicle stands on it, up to its rear bumper; a long way off when it is beside it.
    private static func end(of line: RoadLine, at car: SIMD2<Double>) -> (Double, onIt: Bool) {
        guard let i = line.points.indices.min(by: { simd_length_squared(line.points[$0] - car) < simd_length_squared(line.points[$1] - car) }),
              simd_length(line.points[i] - car) < 2.6 else { return (200, false) }
        return (Double(i) - 1, simd_length(line.points[i] - car) < 1.3)
    }

    /// Where the car ahead drives beside the line, if it is on the same way: how far along, how far to the right, and how
    /// much that counts. Which way it stands is seen exactly and how far only roughly, so its place now is a better guide
    /// than the track it left.
    private func aim(_ line: RoadLine) -> (at: Double, off: Double, share: Double)? {
        guard leader.isSeen(at: clock), corner != nil || clock - turnedAt < 5 else { return nil }
        let car = odometer.frame.view(leader.now(at: clock)), last = line.points.count - 2
        guard last > 6, let i = line.points[...last].indices.min(by: { simd_length_squared(line.points[$0] - car) < simd_length_squared(line.points[$1] - car) }), i > 4, i < last, i < 45 else { return nil }
        let d = simd_normalize(line.points[i + 1] - line.points[i - 1]), gap = car - line.points[i], off = gap.x * d.y - gap.y * d.x
        // A car crossing, or coming the other way, is not one to follow.
        if simd_length(leader.pace) > 1.5 {
            let way = leader.pace / simd_length(leader.pace), a = odometer.facing, seen = SIMD2(way.x * cos(a) - way.y * sin(a), way.x * sin(a) + way.y * cos(a))
            // Before a turn that has to be the way we go there, not the road straight on.
            guard simd_dot(seen, d) > (corner == nil ? 0.75 : 0.9) else { return nil }
        }
        // The model sees that car too. Only where the line would plainly miss it is something wrong; far to the side of it
        // there is another lane.
        let most = min(2.2, 1 + Double(i) * 0.06)
        return (Double(i), off > 0 ? max(0, off - 0.8) : min(0, off + 0.8), max(0, min(1, (most * 1.5 - abs(off)) / (most * 0.5))))
    }

    /// The line as the latest readings alone would have it.
    private func freshLine(_ path: RoutePath, heading h: Double, extra: Double = 0) -> RoadLine? {
        let car = placed ?? path.smoothed(at: along), a = h * .pi / 180
        func local(_ s: Double) -> SIMD2<Double> {
            let o = Geo.offset(from: car, to: onRoad(s) ?? path.smoothed(at: s))
            return [o.east * cos(a) - o.north * sin(a), o.east * sin(a) + o.north * cos(a)]
        }
        func side(_ s: Double) -> SIMD2<Double> {
            let t = local(min(path.length, s + 1.5)) - local(max(0, s - 1.5)), n = simd_length(t) > 0.1 ? simd_normalize(t) : [0, 1]
            return SIMD2(n.y, -n.x)
        }
        var line = RoadLine(points: [], along: [])
        var steer = max(14, min(38, speed * 3))
        var turning = false
        if let c = corner, let curve = turnCurve(c, heading: h, extra: extra), curve.ahead > -6 {
            let bend = curve.points(step: RoadLine.step), begin = c.at - curve.straight - curve.length / 2 - curve.lead
            let lead = Int(curve.lead), origin = lead > 0 ? local(along + Double(lead)) : .zero, reach = curve.lead + curve.straight
            for i in 0..<lead where i < RoadLine.count {
                line.points.append(local(along + Double(i)) + side(along + Double(i)) * laneShift.value)
                line.along.append(along + Double(i))
            }
            // Lane position holds until the turn begins.
            for (i, p) in bend.enumerated() where line.points.count < RoadLine.count {
                let d = Double(lead + i), keep = max(0, min(1, (reach - d) / 14)), across = SIMD2(curve.ray.y, -curve.ray.x)
                line.points.append(origin + p + across * laneShift.value * keep * min(1, d / 10))
                line.along.append(max(line.along.last ?? 0, begin + d))
            }
            // Then along the new road, easing from where drivers land to the map's own line.
            let land = origin + curve.landing, exit = local(c.end + 4), way = curve.way
            let first = c.end + 4 + simd_dot(land - exit, way), off = land - local(max(0, min(path.length, first)))
            var d = Double(line.points.count) - curve.joins - curve.lead
            while line.points.count < RoadLine.count {
                let s = first + d
                guard s < path.length else { break }
                line.points.append(local(s) + off * max(0, 1 - d / 60))
                line.along.append(max(line.along.last ?? 0, s))
                d += RoadLine.step
            }
            // Once the wheel is turned, the next stretch goes where it points.
            turning = true
            steer = c.around ? 8 : max(abs(self.bend) > 0.02 ? 22 : 10, min(steer, reach + 4))
        } else {
            for i in 0..<RoadLine.count {
                let d = Double(i) * RoadLine.step, s = along + d
                guard s < path.length else { break }
                line.points.append(local(s) + side(s) * laneShift.value)
                line.along.append(s)
            }
        }
        // The line leaves the car the way it is being steered. Only the difference from the road's own direction and
        // curve is added, and it fades out, so a bending road keeps its bend from the first metre.
        guard line.points.count > 16 else { return line.points.count > 4 ? line : nil }
        func way(_ a: Int, _ b: Int) -> Double { let v = line.points[b] - line.points[a]; return atan2(v.x, v.y) }
        let drift = -headingBias * .pi / 180, first = way(0, 4), road = max(-0.12, min(0.12, (way(9, 13) - first) / 9)), start = line.points[0]
        // Nobody keeps turning past the road they are turning onto: the steering counts until the line would point
        // the way the road ahead does, plus a little.
        let aim = way(max(0, min(line.points.count - 5, Int(steer))), min(line.points.count - 1, Int(steer) + 4)) - drift
        let most = bend < 0 ? min(-0.05, aim) - 0.03 : max(0.05, aim) + 0.03
        var steered = SIMD2<Double>.zero
        for i in line.points.indices {
            let d = Double(i) * RoadLine.step
            guard d < steer else { break }
            let t = d / steer, w = t * t * (3 - 2 * t), b = first + road * d / 2
            let plain = start + SIMD2(d * sin(b), d * cos(b)), old = line.points[i]
            // Taking a corner is different: there the steering itself is the best guide to the next stretch.
            line.points[i] = turning ? steered * (1 - w) + old * w : old + (steered - plain) * (1 - w)
            let swing = bend * (d + RoadLine.step / 2), a = drift + bend * LineSteadier.leadOfRearWheels + (bend < 0 ? max(swing, most) : min(swing, most))
            steered += SIMD2(sin(a), cos(a)) * RoadLine.step
        }
        return line.points.count > 4 ? line : nil
    }

    func state(pose: CameraPose) -> RenderState? {
        if let route, onRoute {
            return RenderState(car: placed ?? route.path.smoothed(at: along), heading: direction ?? route.path.bearing(at: along),
                               along: along, path: route.path, maneuver: maneuver, pose: pose,
                               profile: profile, lanes: lanes.layout, advice: advice, speed: speed,
                               line: settled ? drivenLine : nil, band: settled ? band.line : nil, sight: min(odometer.gone + reachShown, odometer.gone + max(0, finish - along)), light: signalNow, stop: stopAt,
                               stopFace: remainder(stopFace - odometer.facing, 2 * .pi),
                               hold: max(0, min(1, hold.value)), bar: max(0, min(1, bar.value)), red: max(0, min(1, red.value)), clear: max(0, min(1, softEnd.value)), cut: odometer.gone + cutShown.value, lead: leadShown, start: [startSide.value, startDown?.value ?? .infinity],
                               swing: maskFacing.map { max(-0.2, min(0.2, odometer.facing - $0)) } ?? 0, turnSign: scene.camera.flatMap { sign.seen(from: $0, pose: pose) },
                               laneCue: max(0, min(1, cue.value)), laneSide: cueSide, laneWidth: lanes.layout?.width ?? 3.5)
        }
        guard let lastFix else { return nil }
        let h = direction ?? 0
        let travelled = speed * min(2, max(0, clock - fixTime)), a = h * .pi / 180
        return RenderState(car: Geo.coordinate(from: lastFix.coordinate, east: travelled * sin(a), north: travelled * cos(a)),
                           heading: h, along: 0, path: nil, maneuver: nil, pose: pose, speed: speed)
    }
}
