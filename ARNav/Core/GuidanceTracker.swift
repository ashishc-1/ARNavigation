import CoreLocation
import CoreVideo
import simd

/// Everything a view needs to draw one frame.
struct RenderState {
    /// The lane the next turn ends in, metres right of the route's line on the new road, where that is known; for the view from above.
    var landing: (turn: Double, right: Double)?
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
    /// The way in the car's own lane while the band swings over into the next, and how far to the side of it that one lies.
    var laneWay: RoadLine?
    var laneAside: Double?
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
    /// Set when the driver has passed the turn or left the route another way. From then on nothing of the old route counts: the
    /// line follows the road the car is on, until there is a new route.
    private(set) var isLost = false
    /// Since when the turn ahead cannot be made any more.
    private var hopelessSince: Double?
    /// The hardest anyone brakes for a turn they mean to take, and pulls to the side in it, m/s². In 19 real turns nobody
    /// ever needed more than half of it.
    private static let brake = 4.5, grip = 4.5
    /// With another lane between the car and the turn, whoever would have to brake harder than any of them by now is driving on.
    private static let easy = 2.3
    /// Since when, and when last, camera and photo both had such a lane there, and how far right the car was then.
    private var laneBetween: (since: Double, last: Double, moved: Double)?
    /// The car is not in a lane that takes the coming turn, and has not moved over since that was seen.
    private func isInWrongLane(for c: RouteCorner) -> Bool {
        guard let l = laneBetween, l.last - l.since > 0.8, clock - l.last < 3 else { return false }
        return (sense.moved - l.moved) * (c.angle < 0 ? -1 : 1) < 1.2
    }
    private(set) var heading = HeadingFilter()
    private var fixAlong = 0.0
    private var fixTime = 0.0
    private var fixGone = 0.0
    private var clock = 0.0
    private(set) var position: CLLocationCoordinate2D?
    private var bias = (east: 0.0, north: 0.0)
    /// The car in the map's own frame.
    private var placed: CLLocationCoordinate2D?
    private var strayFixes = 0
    private(set) var lastFix: CLLocation?

    private(set) var pitch = RoadPitchFilter()
    private var lean = RoadRoll()
    private var plan: [SIMD2<Double>] = []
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
    var pictures: [RoadPicture] = [] { didSet { matchLanes() } }
    /// The lanes of the road along the route, read from photos, as far as they have come.
    var book: RoadBook?
    private var sense = LaneSense()
    /// Lines and road edges beside the car as the driving model sees them, metres right of it.
    private var beside: (lines: [Double?], edges: [Double?], blur: [Double], tracks: [(at: Double, blur: Double)], time: Double)?
    /// The lanes around the car by photo and camera together. The camera alone often misses that there is another lane.
    private(set) var road: LaneLayout?
    private var roadSeen = -Double.infinity
    /// How likely there is a lane to go to on either side.
    private(set) var likely = (left: 0.0, right: 0.0)
    private var firmAt = 0.0
    private var saw = [0.0, 0.0], sawAt = [0.0, 0.0]
    private var barredAt = (left: -Double.infinity, right: -Double.infinity), parkedAt = -Double.infinity, readAt = -Double.infinity
    /// A lane change that is due and possible: to which side, where the new lane's middle lies, on the scale of `moved`, and how
    /// far the band has swung over to it, 0 to 1.
    private var moved: Double { sense.moved }
    private var ownLane: RoadLine?
    private var placedAt = -Double.infinity, restUntil = -Double.infinity
    private var change: (side: Int, to: Double, line: Double)?, swing = Eased(0), dueSince: Double?
    private var ahead: (cars: [RoadReading.Vehicle], time: Double) = ([], -.infinity)
    /// What the map of lanes knows of a turn on the route: the lane it ends in and how many lanes may turn that way.
    struct Exit { var corner: RouteCorner, lane: RoadPicture.Lane, turning: Int
        /// The way of a ramp or slip lane, where it has one of its own; see `LaneMap.bend`.
        var bend: [SIMD2<Double>]?
        /// Whether the photo has been asked where the lane really lies.
        var looked = false }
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
            return Exit(corner: c, lane: .init(right: e.certain ? e.right : max(e.right, RouteCorner.usualShift(c.angle)), slant: e.slant, known: e.certain, more: e.count - 1), turning: turning, bend: map.bend(of: c))
        }
        matchLanes()
    }

    /// Puts the lane each turn ends in where the photo shows it, and tells the photo. A left turn ends in the leftmost lane, and
    /// that lies beside the left edge of the road, wherever the map's line runs; a right turn beside the right edge.
    private mutating func matchLanes() {
        for i in exits.indices where !exits[i].looked && !exits[i].corner.around {
            guard let picture = pictures.first(where: { $0.corner == exits[i].corner }) else { continue }
            exits[i].looked = true
            let c = exits[i].corner, way = exits[i].bend ?? laneSpots(c, exits[i].lane)
            // Only what lies on the new road itself.
            let from = exits[i].bend == nil ? 2 : max(0, (way.indices.min { simd_length_squared(way[$0]) < simd_length_squared(way[$1]) } ?? 0) - 2)
            let spots = way.indices.map { k -> (at: SIMD2<Double>, right: SIMD2<Double>) in
                let d = way[min(way.count - 1, k + 4)] - way[max(0, k - 4)], n = max(0.01, simd_length(d))
                return (way[k], SIMD2(d.y, -d.x) / n)
            }
            let part = Array(spots[min(from, spots.count)..<min(spots.count, from + (exits[i].bend == nil ? 28 : 38))])
            let left = c.angle < 0
            guard let edge = left ? picture.leftEdge(along: part) : picture.rightEdge(along: part) else { continue }
            let half = Double(part.count) / 2
            func shift(_ k: Double) -> Double { edge.right + (left ? RoadPicture.halfLane : -RoadPicture.halfLane) + edge.slant * (k - half) }
            if let bend = exits[i].bend {
                // Over to that lane by the time the ramp is reached.
                exits[i].bend = bend.indices.map { k in
                    let t = max(0, min(1, Double(k) / Double(max(1, from)))), w = t * t * (3 - 2 * t)
                    return bend[k] + spots[k].right * (shift(Double(min(max(0, k - from), part.count))) * w)
                }
            }
            // Read off where the new road begins.
            exits[i].lane.right += shift(-Double(from) - 3)
            exits[i].lane.slant += atan(edge.slant)
            exits[i].lane.known = true
        }
        for i in pictures.indices {
            if let e = exits.first(where: { $0.corner == pictures[i].corner }), pictures[i].lane.right != e.lane.right { pictures[i].lane = e.lane }
        }
    }

    /// The lane of a turn's new road as the map has it, one spot a metre, metres east and north of the corner's own point.
    private func laneSpots(_ c: RouteCorner, _ lane: RoadPicture.Lane) -> [SIMD2<Double>] {
        guard let path = route?.path else { return [] }
        let first = c.exit * .pi / 180 + lane.slant
        var at = SIMD2(cos(first), -sin(first)) * lane.right, out: [SIMD2<Double>] = []
        for d in 0..<32 {
            let a = first + bendBeyond(c, Double(d), path)
            at += SIMD2(sin(a), cos(a))
            if d >= 3 { out.append(at) }
        }
        return out
    }
    /// The car on the picture of the junction ahead, and metres driven at the last look at its paint.
    private var onPicture: PicturePlace?
    /// How far off GPS was when a photo last showed it, metres east and north, how sure that is, and when: as read off by now, and
    /// as it was known before the photo in use.
    private var learnt: (off: SIMD2<Double>, spreads: simd_double2x2, time: Double)?, known: (off: SIMD2<Double>, spreads: simd_double2x2, time: Double)?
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
    /// Place along the route beyond which the road cannot be seen.
    private var sight = Double.infinity
    private var lastMotion: Double?
    private var steadier = LineSteadier()
    /// The band as wide as the car that the line runs in. It lies still while the line makes its small corrections inside it,
    /// and moves, slowly, only when the plan really changes. It never lets the line out.
    private var band = LineSteadier(time: 0.25, slack: 0.15, most: 0.25)
    private var leader = Leader()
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
    /// How far to the left and the right the screen shows the picture, at one metre, with nothing in front of it. A phone held
    /// upright shows only its middle.
    var window: (left: Double, right: Double)?
    private var edge: (left: Double, right: Double) {
        let half = drawn?.half ?? 0.6
        return (min(half, window?.left ?? half), min(half, window?.right ?? half))
    }
    /// The side the next turn goes to, -1 or 1, once it is near enough to get a sign; else 0.
    var turnAhead: Int { corner.map { $0.start - along < 130 ? $0.angle < 0 ? -1 : 1 : 0 } ?? 0 }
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
        if n == 0 { guard let l = road ?? lanes.layout, l.left + l.right > 0 || l.leftBarred || l.rightBarred else { return nil } }
        return a
    }
    var maneuver: Maneuver? { isLost ? nil : route?.nextManeuver(after: along) }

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
        // With a new route on the way, what the camera has seen of the road stays true.
        let going = isLost
        book = nil
        laneSaid = nil
        sense.reset()
        road = nil
        saw = [0, 0]
        change = nil
        dueSince = nil
        swing = Eased(0)
        isLost = false
        hopelessSince = nil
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
        finish = Self.finish(of: active.path, after: active.maneuvers.filter { $0.kind != .arrive }.last?.along ?? 0)
        planner.reset()
        turnedAt = -.infinity
        entered = nil
        signed = nil
        choice = nil
        roadView = nil
        sign.reset()
        if going { return }
        sight = .infinity
        steadier.reset()
        band.reset()
        leader.reset()
        cutAt = nil
        cuts = []
        cutShown = Eased(200)
        leadOff = false
        kerb = ([], -.infinity)
        softEnd = Eased(0)
        reachShown = 30
        view = nil
        signals.reset()
        stops.reset()
        stopAt = nil
        leadAt = nil
        hold = Eased(0)
        bar = Eased(0)
        shorterSince = nil
        scene.reset()
        queue = nil
        leadWas = nil
        leadPace = .infinity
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
        if isLost { straightOn(); return true }
        guard let path = route?.path,
              let match = path.nearest(to: fix.coordinate, within: (along - 80)...(along + 400), heading: fix.course >= 0 && speed > 2.5 ? fix.course : nil) else { return false }
        let limit = max(30, fix.horizontalAccuracy * 1.5)
        let wrongWay = fix.course >= 0 && speed > 5 && abs(Geo.wrap180(fix.course - path.bearing(at: match.along))) > 120
        // Turned off where the route goes straight on: no need to wait until that is far away.
        let turnedOff = corner == nil && fix.course >= 0 && speed > 4 && match.lateral > 12 && abs(Geo.wrap180(fix.course - path.bearing(at: match.along))) > 50
        if match.lateral <= limit, !wrongWay, !turnedOff {
            strayFixes = 0
            onRoute = true
            fixAlong = match.along
            return false
        }
        strayFixes += 1
        if strayFixes >= 3 { letGo(); return true }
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
        if let v = r.view { roadView = (v, r.time) }
        if let h = r.hood { hoodAt = h }
        lampsAt = (r.lamps.map { SIMD2(($0.x - r.middle) / r.focal, (r.middle * (drawn?.shape ?? 0.75) - $0.y) / r.focal) }, odometer.frame(at: r.time).facing, r.time)
        if let near = r.vehicles.filter({ abs($0.x) < 1.4 && $0.distance > 2 }).map(\.distance).min() { tail = (odometer.frame(at: r.time).gone + near, r.time) }
        // On a straight stretch the painted lines show exactly which way the camera points relative to the road.
        if yawLooks < 20, let seen = r.lanes, let route, onRoute, let h = heading.heading, isStraight {
            let measured = Geo.wrap180(route.path.bearing(at: along + 18, span: 12) - atan(seen.slope) * 180 / .pi - h)
            if abs(measured) < 15 { headingBias += (measured - headingBias) * 0.12 }
        }
        ahead = (r.vehicles, r.time)
        senseLane(at: r.time)
        // Where there are photos but they do not settle it, the camera alone is not enough to send anyone into another lane.
        var layout = road ?? lanes.layout
        if road == nil, book != nil { layout?.left = 0; layout?.right = 0 }
        planner.update(time: r.time, maneuver: maneuver, distance: (maneuver?.along ?? along) - along, speed: speed, layout: layout, traffic: traffic,
                       turning: max(maneuver?.side.flatMap { side in route.flatMap { map?.turning(side, at: $0.path.coordinate(at: along), heading: $0.path.bearing(at: along)) } } ?? 1,
                                    // Near the junction there may be more lanes to turn from than here.
                                    maneuver.flatMap { m in exits.first { abs($0.corner.at - m.along) < 1 }?.turning } ?? 1))
    }

    /// Finds the car's lane among those the photos show, and from it how many lie to either side.
    private mutating func senseLane(at time: Double) {
        if clock - roadSeen > 2 { road = nil }
        guard onRoute, let path = route?.path, let here = book?[along], let h = direction, corner.map({ along < $0.start - 8 }) ?? true, pace > 1 || road == nil else { return }
        let way = path.bearing(at: along, span: 24), a = way * .pi / 180
        var s = LaneSense.Signs()
        if let b = beside, abs(b.time - time) < 0.6 {
            s.left = b.lines[1]
            s.right = b.lines[2]
            s.beyondLeft = b.lines[0] != nil
            s.beyondRight = b.lines[3] != nil
            s.edgeLeft = b.edges[0]
            s.edgeRight = b.edges[1]
            s.blurLeft = b.blur[0]
            s.blurRight = b.blur[1]
            s.tracks = b.tracks
        }
        let seen = lanes.layout
        s.yellow = seen.flatMap { l in l.lines.last { $0.x < l.center }?.yellow } ?? false
        if let g = position {
            let o = Geo.offset(from: path.coordinate(at: along), to: g), off = learnt?.off ?? .zero
            s.gps = (o.east + off.x) * cos(a) - (o.north + off.y) * sin(a)
        }
        // The map's line may run at a slant to the road: then the lanes slide sideways under it.
        let slant = (book?.shift(from: along, to: along + 16) ?? 0) / 16
        sense.look(s, on: here, drift: pace * (sin(Geo.wrap180(h - way) * .pi / 180) - slant), at: time)
        // How likely the photos have a lane one or two lanes over, on the road ahead, where the change would happen.
        guard let book else { return }
        let end = min(max(50, pace * 5), max(20, (maneuver?.along ?? .infinity) - along - 12)), wide = max(3, min(4, seen?.width ?? here.width))
        let places = stride(from: 0.0, through: end, by: 5).filter { book[along + $0] != nil }.map { (at: along + $0, over: book.shift(from: along, to: along + $0)) }
        guard places.count > 5 || places.count * 5 > Int(end) else { return }
        let own = s.left.flatMap { l in s.right.map { (l + $0) / 2 } } ?? 0
        func photo(_ side: Double) -> Double {
            let v = places.map { p in sense.mean { y in book.lane(at: p.at, right: y + own + p.over + side * wide) } }.sorted()
            return v[v.count / 2]
        }
        // Where even the best reading of the photo fits badly, it says little.
        let clear = max(0, min(1, places.compactMap { book[$0.at]?.sure }.sorted().dropFirst(places.count / 2).first ?? 0) / 1.5)
        /// The same with what the camera sees: a line beyond our own means a lane, and the road has to reach that far.
        let missing = places.compactMap { book[$0.at] }.filter { $0.told > $0.count }.count * 2 > places.count
        /// How much more likely what the camera sees makes a lane there, as a logarithm; nil when it sees nothing of it just now.
        func signs(_ side: Double) -> Double? {
            if side > 0 ? s.beyondRight : s.beyondLeft { return log(12) }
            var sum = 0.0, any = false
            if let e = side > 0 ? s.edgeRight : s.edgeLeft {
                let line = (side > 0 ? s.right : s.left) ?? own + side * wide / 2, blur = 0.4 + (side > 0 ? s.blurRight : s.blurLeft)
                let fits = 1 / (1 + exp(-1.7 * (abs(e - line) - 2.5) / blur))
                sum += log(max(0.05, min(4, fits / (1 - fits))))
                // The map counts more lanes than the photo shows, and there is room for one.
                if missing, fits > 0.6 { sum += log(2.5) }
                any = true
            }
            // A broken white line is painted between lanes that go the same way, not along parked cars or a bicycle lane.
            let mine = seen.flatMap { l in side > 0 ? l.lines.first { $0.x > l.center } : l.lines.last { $0.x < l.center } }
            if let mine, mine.crossable, !mine.closes { sum += log(4); any = true }
            return any ? sum : nil
        }
        // What was seen a moment ago still holds: lines and edges go unread for a second all the time.
        func odds(_ side: Double) -> Double {
            let k = side > 0 ? 1 : 0, dt = min(1, max(0, time - sawAt[k]))
            if let now = signs(side) { saw[k] += (now - saw[k]) * (1 - exp(-dt / 0.6)) } else { saw[k] *= exp(-dt / 6) }
            sawAt[k] = time
            let p = max(0.01, min(0.99, 0.5 + (photo(side) - 0.5) * clear)), o = p / (1 - p) * exp(saw[k])
            return o / (1 + o)
        }
        // What forbids a change is remembered for a while: a solid line, yellow paint, and cars parked along the kerb.
        if let l = seen {
            readAt = time
            let going = planner.advice.flatMap { $0.reason == .turn && ($0.lanes ?? 0) > 0 ? $0.side : nil }
            Self.bar(l.leftBarred || s.yellow, open: l.left > 0, going: going == -1, since: &barredSince.left, last: &barredAt.left, at: time)
            Self.bar(l.rightBarred, open: l.right > 0, going: going == 1, since: &barredSince.right, last: &barredAt.right, at: time)
        }
        if traffic.standing(ownSpeed: pace).contains(where: { abs($0 - own - wide) < 1.4 }) { parkedAt = time }
        var l = seen ?? LaneLayout(lines: [], slope: 0, center: own, width: wide, left: 0, right: 0)
        var onLeft = odds(-1), onRight = odds(1)
        let spots = places.compactMap { book[$0.at] }
        func mostly(_ holds: (LaneBook.Spot) -> Bool) -> Bool { spots.filter(holds).count * 2 > spots.count }
        // On a road for both ways, what lies to the left is most likely oncoming traffic. Only a white broken line that the camera
        // sees there says otherwise.
        if !mostly(\.apart), (seen?.left ?? 0) == 0 || photo(-1) < 0.4 { onLeft = 0 }
        // One lane more than the map knows, along the kerb: more often a place to park or a bicycle lane.
        if mostly({ $0.told > 0 && $0.count > $0.told }), (seen?.right ?? 0) == 0, !s.beyondRight { onRight = onRight * 0.25 / (1 - onRight * 0.75) }
        l.leftBarred = time - barredAt.left < 15
        l.rightBarred = time - barredAt.right < 15
        if l.leftBarred { onLeft = 0 }
        if l.rightBarred { onRight = 0 }
        if time - parkedAt < 8 { onRight = 0 }
        // Nobody is sent across a line that the camera has not seen yet: it may be a solid one.
        if time - readAt > 10 { onLeft = min(onLeft, 0.8); onRight = min(onRight, 0.8) }
        // A suggestion that no longer holds goes at once, and one that nothing bears out any more after three seconds.
        if let a = planner.advice, a.reason == .turn, (a.lanes ?? 0) > 0, case let now = a.side > 0 ? onRight : onLeft {
            if now > 0.85 { firmAt = time }
            if change == nil, now < 0.5 || time - firmAt > 3 { if a.side > 0 { onRight = 0 } else { onLeft = 0 } }
        } else { firmAt = time }
        if onLeft > 0.85 { l.left = max(l.left, min(photo(-2), onLeft) > 0.85 ? 2 : 1) } else if onLeft < 0.15 { l.left = 0 }
        if onRight > 0.85 { l.right = max(l.right, min(photo(2), onRight) > 0.85 ? 2 : 1) } else if onRight < 0.15 { l.right = 0 }
        likely = (onLeft, onRight)
        l.leftKnown = onLeft > 0.85 || onLeft < 0.15 || seen?.leftKnown ?? false
        l.rightKnown = onRight > 0.85 || onRight < 0.15 || seen?.rightKnown ?? false
        // Lanes that would have to be crossed for the coming turn, beyond those that may turn from further in.
        if let c = corner, !c.around, let seen {
            let left = c.angle < 0, over = left ? min(seen.left, l.left) : min(seen.right, l.right)
            if over >= max(1, exits.first { $0.corner == c }?.turning ?? 1) { laneBetween = (laneBetween?.since ?? clock, clock, sense.moved) }
            // One look without it says nothing. And up to the junction the line beside such a lane gets solid, which is no sign that it ends.
            else if left ? seen.leftKnown && !seen.leftBarred : seen.rightKnown && !seen.rightBarred, let b = laneBetween, clock - b.last > 0.6 { laneBetween = nil }
        }
        guard l.leftKnown || l.rightKnown else { return }
        road = l
        roadSeen = clock
    }

    /// Notes a line that may not be crossed. With a lane change suggested, one look at a dirty line is not enough to call it off: it
    /// has to last for half a second.
    private static func bar(_ now: Bool, open: Bool, going: Bool, since: inout Double?, last: inout Double, at time: Double) {
        if now {
            let first = since ?? time
            since = first
            if !going || time - first >= 0.5 { last = time }
        } else {
            since = nil
            if open { last = -.infinity }
        }
    }
    private var barredSince: (left: Double?, right: Double?) = (nil, nil)

    /// Swings the band over into the next lane when a turn needs it, as soon as that lane is free. Nobody has to begin to steer
    /// first. What drives behind the car cannot be seen, so it is up to the driver to look.
    private mutating func changeLane(_ dt: Double) {
        let due = planner.advice.flatMap { a in a.reason == .turn && (a.lanes ?? 0) > 0 ? a.side : nil }
        if due == nil { dueSince = nil } else if dueSince == nil { dueSince = clock }
        // The new lane lies beyond one certain line. That one is followed while the car crosses it, however faint it gets.
        if var c = change, let b = beside, b.time > placedAt, clock - b.time < 0.6 {
            placedAt = b.time
            let now = c.line - moved, side = Double(c.side), k = c.side > 0 ? 1 : 0
            if let near = b.tracks.prefix(4).min(by: { abs($0.at - now) < abs($1.at - now) }), abs(near.at - now) < 1.4 {
                c.line += (near.at - now) * 0.12 / near.blur * 0.3
            }
            var to = c.line - moved + side * (road?.width ?? 3.5) / 2
            // And the car stays clear of where the road ends.
            if let e = b.edges[k], b.blur[k] < 0.6 { to = side > 0 ? min(to, max(0, e - 1.5)) : max(to, min(0, e + 1.5)) }
            c.to += (moved + to - c.to) * 0.4
            change = c
        }
        if let c = change {
            let left = c.to - moved, wide = road?.width ?? 3.5
            // Done, no longer wanted, or the car turned out to be in another lane than thought.
            // With the line a metre to the other side, the car is in its new lane, in the middle of it or not.
            let there = left * Double(c.side) < wide / 2 - 0.9
            if there { restUntil = clock + 3; planner.arrive() }
            if there || abs(left) > wide * 1.7 || (due != c.side && abs(left) > wide * 0.6) || clock - roadSeen > 2 { change = nil }
        }
        if change == nil, clock > restUntil, let side = due, let l = road, (side > 0 ? l.right : l.left) > 0, pace > 3, clock - (dueSince ?? clock) > 0.5, let here = book?[along] {
            // The middle of the next lane over: from the lines beside the car if they are seen, or else by the photo.
            let mine = beside.flatMap { b in clock - b.time < 0.6 ? b.lines[1].flatMap { a in b.lines[2].map { (a + $0) / 2 } } : nil }
            let photo = (0..<here.count).map { here.middle($0) - sense.place }.filter { Double(side) * $0 > l.width * 0.55 }.min { abs($0) < abs($1) }
            // A lane is a lane wide, and the car stays clear of where the road ends.
            var next = mine.map { $0 + Double(side) * l.width } ?? Double(side) * max(l.width * 0.8, min(l.width * 1.2, photo.map(abs) ?? l.width))
            if let b = beside, clock - b.time < 0.6, let e = b.edges[side > 0 ? 1 : 0], b.blur[side > 0 ? 1 : 0] < 0.8 { next = side > 0 ? max(l.width * 0.7, min(next, e - 1.6)) : min(-l.width * 0.7, max(next, e + 1.6)) }
            if isFree(next) {
                let line = beside.map { $0.tracks[side > 0 ? 2 : 1].at } ?? next, between = next - Double(side) * l.width / 2
                change = (side, moved + next, moved + (abs(line - between) < 1.2 ? line : between))
                swing = Eased(0)
            }
        }
        swing.move(to: change.map { isFree($0.to - moved) || abs($0.to - moved) < 1.8 ? 1 : 0 } ?? 0, time: 1.2, dt: dt)
    }

    /// Whether nobody drives in the lane that far to the right, beside the car's nose or shortly ahead.
    private func isFree(_ aside: Double) -> Bool {
        guard clock - ahead.time < 1 else { return true }
        return !ahead.cars.contains { abs($0.x - aside) < 1.5 && $0.distance < 5 + pace * 0.9 }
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
        noteLane()
        func inside(_ c: RouteCorner?) -> (picture: RoadPicture, at: (car: SIMD2<Double>, sure: simd_double2x2, turn: Double))? {
            guard let c, let picture = pictures.first(where: { $0.corner == c }), let at = onPicture(c), max(abs(at.car.x), abs(at.car.y)) < picture.half - 12 else { return nil }
            return (picture, at)
        }
        // Until the next junction's photo begins, the last one still shows how far off GPS is.
        guard let (picture, at) = inside(corner ?? corners.first { $0.at > along - 4 }) ?? inside(corner == nil ? behind : nil) else { onPicture = nil; return }
        let next = picture.corner
        if onPicture?.picture.corner != next {
            // What one photo showed counts for the next, but not as proof of itself.
            known = learnt
            onPicture = PicturePlace(picture, car: at.car, turn: at.turn, here: odometer.here)
            laidAt = -.infinity
        }
        onPicture?.move(to: odometer.here, guess: at.car, sure: at.sure, turn: at.turn)
        let seen = odometer.frame(at: r.time)
        guard !laying, seen.gone - laidAt > 1.5, !r.paint.isEmpty, let place = onPicture else { return }
        laidAt = seen.gone
        fresh = (place, r.paint.map {
            .init(at: seen.ground(SIMD2($0.right, $0.ahead)) - odometer.here, paint: $0.paint, weight: Float(1 / (1 + pow($0.ahead / 9.0, 4))))
        })
    }

    /// Where GPS and the map have the car, metres east and north of a corner, how sure that is, and what turns the odometer's
    /// frame to north.
    private func onPicture(_ c: RouteCorner) -> (car: SIMD2<Double>, sure: simd_double2x2, turn: Double)? {
        guard let best = bestPlace, let h = direction else { return nil }
        let o = Geo.offset(from: c.exitPoint, to: best.at)
        return (SIMD2(o.east, o.north), best.sure, h * .pi / 180 - odometer.facing)
    }

    /// The likeliest place of the car without the photo of the junction ahead, and one over its squared error, east and north. What
    /// GPS is off changes slowly: 20 seconds and a turn after a photo has shown it, GPS put right by it is off half as much.
    private var bestPlace: (at: CLLocationCoordinate2D, sure: simd_double2x2)? {
        guard let car = placed else { return nil }
        var both = simd_double2x2(diagonal: SIMD2(repeating: 1 / (PicturePlace.gps * PicturePlace.gps))), pull = SIMD2<Double>.zero
        if let k = known, let gps = position {
            let better = (k.spreads + simd_double2x2(diagonal: SIMD2(repeating: 0.16 + 0.03 * max(0, clock - k.time)))).inverse
            let there = Geo.offset(from: car, to: gps)
            both += better
            pull += better * (SIMD2(there.east, there.north) + k.off)
        }
        // Which lane it is in, and so its place across the road, the lanes on the photos of the road show best.
        if let l = laneSaid, odometer.gone - l.gone < 60 {
            let sure = 1 / pow(1.2 + 0.04 * (odometer.gone - l.gone), 2)
            both += simd_double2x2(l.across * l.across.x, l.across * l.across.y) * sure
            pull += l.across * (l.off * sure)
        }
        let move = both.inverse * pull
        return (Geo.coordinate(from: car, east: move.x, north: move.y), both)
    }

    /// How far to the side of its place by GPS and map the lanes last showed the car to be, metres along `across`, and where that was.
    /// What GPS is off changes slowly, so this holds on for a while: at a light, or once the car is turning.
    private var laneSaid: (off: Double, across: SIMD2<Double>, gone: Double)?

    private mutating func noteLane() {
        guard sense.chance > 0.8, let path = route?.path, book?[along] != nil, clock - readAt < 1, let h = direction, let car = placed else { return }
        let way = path.bearing(at: along, span: 12)
        guard abs(Geo.wrap180(h - way)) < 12, abs(Geo.wrap180(path.bearing(at: along + 10, span: 8) - way)) < 8 else { return }
        let b = way * .pi / 180, v = SIMD2(cos(b), -sin(b)), o = Geo.offset(from: car, to: path.coordinate(at: along))
        laneSaid = (simd_dot(v, SIMD2(o.east, o.north)) + sense.place, v, odometer.gone)
    }

    /// Reads off the photo how far off GPS is.
    private mutating func learn(from p: PicturePlace) {
        guard let gps = position, p.agreed >= 3 else { return }
        let o = Geo.offset(from: p.picture.corner.exitPoint, to: gps), off = p.middle - SIMD2(o.east, o.north)
        // So far off GPS hardly ever is: then it is the photo that was read wrong.
        guard simd_length(off) < 12 else { return }
        learnt = (off, p.spreads, clock)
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
        p.move(to: odometer.here, guess: at.car, sure: at.sure, turn: at.turn)
        onPicture = p
        learn(from: p)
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
        do {
            // Nearly seven metres ahead, the closest place that is well in view.
            let a = -mounting.yawOffset
            func at(_ line: [DrivingView.Spot]) -> Double { line[6].x * cos(a) + line[6].y * sin(a) }
            beside = (zip(v.lines, v.lineChance).map { $1 > 0.5 ? at($0) : nil }, zip(v.edges, v.edgeDoubt).map { $1 < 2 ? at($0) : nil }, v.edgeDoubt,
                      zip(v.lines, v.lineChance).map { (at($0), 0.2 + 0.4 * (1 - $1)) } + zip(v.edges, v.edgeDoubt).map { (at($0), 0.3 + $1) }, v.time)
        }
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

    /// Metres to where a U-turn begins, if one is next. The model knows none, so its path counts only up to there.
    private var untilRound: Int {
        guard let c = corner, c.around, let h = direction, let curve = turnCurve(c, heading: h) else { return .max }
        return Int(curve.straight)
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

    /// What lies round the junction ahead, what that was read from, and the place its sign has or is to have, on the photo.
    private var ground: (corner: RouteCorner, from: Int, what: SignGround)?, spot: SIMD2<Double>?
    /// The last choice, when it was made, and which way the sign's back points against north.
    private var choice: (what: SignSpot.Choice, time: Double, north: Double)?
    /// Whether the car's place on the photo was clear when the sign was stood up.
    private var spotIsSure = false
    /// What the camera saw last.
    private var roadView: (view: RoadView, time: Double)?

    /// Where the photo of the junction shows the car, which way it faces there, and how far off that may be, any way.
    private func onSignPhoto(_ c: RouteCorner) -> (car: SIMD2<Double>, turn: Double, off: Double)? {
        guard let on = onPicture, on.picture.corner == c, on.agreed >= 3 else { return nil }
        let s = on.spreads, half = (s[0][0] + s[1][1]) / 2, off = (half + (pow((s[0][0] - s[1][1]) / 2, 2) + s[0][1] * s[0][1]).squareRoot()).squareRoot()
        guard off < 2, let guess = onPicture(c)?.car, simd_length(on.middle - guess) < 7 else { return nil }
        // Paint looks much the same from one lane to the next: where the lanes say otherwise, one of the two is wrong.
        if sense.chance > 0.5, book?[along] != nil, let path = route?.path, let h = direction, abs(Geo.wrap180(h - path.bearing(at: along, span: 12))) < 12 {
            let b = path.bearing(at: along, span: 12) * .pi / 180, v = SIMD2(cos(b), -sin(b)), o = Geo.offset(from: c.exitPoint, to: path.coordinate(at: along))
            guard abs(simd_dot(v, on.middle - SIMD2(o.east, o.north)) - sense.place) < 3.5 else { return nil }
        }
        return (on.middle, odometer.facing + on.turn, off)
    }

    /// How much of the ground at a place, metres right of and ahead of the car, the camera sees to be road.
    private func pavedSeen(_ p: SIMD2<Double>) -> Double? {
        guard let v = roadView, clock - v.time < 0.6 else { return nil }
        let q = odometer.frame(at: v.time).view(odometer.frame.ground(p))
        return q.y > 6 ? v.view.road(at: SIMD3(q.x, q.y, profile.height(at: simd_length(q)))) : nil
    }

    /// Where the sign for a turn belongs, metres right of and ahead of the car.
    private mutating func signPlace(_ c: RouteCorner, _ line: RoadLine, _ h: Double) -> SignSpot.Choice? {
        guard c.start - along < 130, let path = route?.path, let guess = onPicture(c) else { return nil }
        let picture = pictures.first { $0.corner == c }, from = (picture == nil ? 0 : 1) + (map == nil ? 0 : 2)
        if ground?.corner != c { spot = nil; choice = nil }
        if ground?.corner != c || ground?.from != from {
            let way = stride(from: max(0, c.start - 70), through: min(path.length, c.end + 70), by: 4).map { s -> SIMD2<Double> in let o = Geo.offset(from: c.exitPoint, to: path.coordinate(at: s)); return [o.east, o.north] }
            ground = (c, from, SignGround(picture, map: map, route: way, corner: c))
            choice = nil
        }
        // From the car to the photo and back.
        let known = onSignPhoto(c), car = known?.car ?? guess.car, turn = known?.turn ?? h * .pi / 180
        // A few times a second is plenty, and in between it stays where it is on the photo.
        if let choice, let spot, clock - choice.time < 0.15 {
            var same = choice.what
            same.place = PicturePlace.rotate(spot - car, -turn)
            same.face = choice.north - turn
            same.begin -= pace * (clock - choice.time)
            return same
        }
        let what = ground!.what
        let best = SignSpot.choose(line.points, side: c.angle < 0 ? -1 : 1, open: { what.open(at: car + PicturePlace.rotate($0, turn)) }, road: pavedSeen, trust: known == nil ? 0.4 : 1, view: (atan(edge.left), atan(edge.right)),
                                   kept: spot.map { PicturePlace.rotate($0 - car, -turn) })
        spot = best.map { car + PicturePlace.rotate($0.place, turn) }
        choice = best.map { ($0, clock, $0.face + turn) }
        return best
    }

    /// Holds the sign to its place on the photo while the car drives up to it.
    private mutating func holdSign(_ c: RouteCorner, _ camera: CameraPlace, _ view: CameraPose, _ dt: Double) {
        guard let (car, turn, off) = onSignPhoto(c), let what = ground?.what else { return }
        if !spotIsSure {
            // Only now is it clear where on the photo it stands. If that is beside the road, there it stays.
            spotIsSure = true
            let q = sign.place(from: camera, pose: view), here = car + PicturePlace.rotate(SIMD2(q.x, q.y), turn)
            if what.open(at: here) > 0.5 { spot = here }
        }
        guard let spot else { return }
        sign.settle(to: PicturePlace.rotate(spot - car, -turn), off: max(0.4, off), from: camera, pose: view, dt: dt)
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
        if let turn, let camera = scene.camera, !sign.stands, turn.corner != signed {
            // Beside the road just beyond the turn, where photo and map show that nobody drives.
            if let at = signPlace(turn.corner, line, h) {
                let p = at.place, north = choice?.north ?? 0, across = SIMD2(cos(north), -sin(north))
                // The photo has shown where the car is, or at least the camera sees that there is no road right there.
                let sure = onSignPhoto(turn.corner) != nil, far = sure ? 62.0 : pavedSeen(p).map { $0 < 0.2 } ?? false ? 45 : 32
                wish = SignAnchor.Wish(place: SIMD3(p.x, p.y, profile.height(at: simd_length(p))), face: at.face, side: turn.side, left: at.begin + 12, bent: turn.corner.hairpin, early: pace * 8, far: far,
                                       sides: SignAnchor.sides.filter { off in off == 0 || spot.map { ground!.what.open(at: $0 + across * off) > 0.6 } ?? false })
            }
            if let w = wish, sign.stand(w, from: camera, pose: view, seeing: clock - looked < 0.5, vehicles: around, lamps: lit) {
                signed = turn.corner
                spotIsSure = onSignPhoto(turn.corner) != nil
            }
        } else if let turn, let camera = scene.camera, sign.stands, turn.corner == signed { holdSign(turn.corner, camera, view, dt) }
        if let camera = scene.camera { sign.ease(wanted: turn != nil, from: camera, edge: edge, vehicles: around, dt: dt) }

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
        guard var path = route?.path, dt > 0 else { return }
        settlePace(dt)
        if case let now = coming, now != asked { asked = now; askedAt = clock }
        let predicted = fixAlong + min(2 * max(speed, pace), max(0, odometer.gone - fixGone)) + pace * dt
        along += pace * dt
        let error = predicted - along
        along += abs(error) > 50 ? error : error * (1 - exp(-dt / 0.5))
        followCorner(path, dt)
        if isLost, let now = route?.path { path = now }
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

    /// Which way the car is going, degrees from north.
    var travelling: Double? { direction }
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
            laneBetween = nil
        }
        guard let c = corner, let h = direction else { return }
        let side = c.angle > 0 ? 1.0 : -1.0, done = c.around ? 1 - c.left(from: h) * side / abs(c.angle) : Geo.wrap180(h - c.entry) * side / abs(c.angle)
        guard let here = placed else { return }
        // Distance past the start of the new road, measured along it.
        let o = Geo.offset(from: c.exitPoint, to: here), a = c.exit * .pi / 180
        let past = o.east * sin(a) + o.north * cos(a) + 4, aside = o.east * cos(a) - o.north * sin(a)
        // A turn that is not taken is over. Looking for it further on would have the line steer into front gardens.
        if pace > 2, cannotMake(c, done: done, heading: h, past: past) {
            if clock - (hopelessSince ?? clock) > 0.25 { letGo(); return }
            hopelessSince = hopelessSince ?? clock
        } else { hopelessSince = nil }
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

    /// Whether the driver is past the turn, too fast to brake for it, or has turned the other way.
    private func cannotMake(_ c: RouteCorner, done: Double, heading h: Double, past: Double) -> Bool {
        if done * abs(c.angle) < -35 { return true }
        guard done < 0.15 else { return false }
        // Steering into it already.
        if done > 0.03, bend * (c.angle > 0 ? 1 : -1) > 0.012 { return false }
        // The way back runs beside the old road, so there is no crossing to measure to.
        if c.around { return past < -14 }
        guard let road = newRoadHere(), abs(road.way.x) > 0.3 else { return false }
        // Metres straight on to the lane the turn ends in. GPS may have them wrong by a few.
        let ahead = road.point.y - road.point.x * road.way.y / road.way.x
        let unsure = laneIsKnown(c) ? 2 * (onPicture?.spread ?? 1) : 2
        if ahead < -3 - unsure { return true }
        // Braking evenly up to the bend, and through it at the speed the tyres are good for.
        let half = tan(min(abs(c.left(from: h)), 130) * .pi / 360), brake = isInWrongLane(for: c) ? Self.easy : Self.brake
        return !stride(from: min(2, pace), through: pace, by: 0.5).contains { v in
            let room = ahead + 1 + unsure - v * v / Self.grip * half
            return room > 0.5 && (pace * pace - v * v) / (2 * room) < brake
        }
    }

    private mutating func letGo() {
        isLost = true
        onRoute = false
        hopelessSince = nil
        laneBetween = nil
        corner = nil
        behind = nil
        corners = []
        newRoad = nil
        furtherIn = 0
        exits = []
        pictures = []
        onPicture = nil
        book = nil
        road = nil
        change = nil
        sign.reset()
        planner.reset()
        straightOn()
    }

    /// In place of the route: straight on from the car. It only gives the line a way to begin with; the road's bends come from the camera.
    private mutating func straightOn() {
        guard let h = direction, let p = position ?? placed else { return }
        let a = h * .pi / 180
        func at(_ d: Double) -> CLLocationCoordinate2D { Geo.coordinate(from: p, east: d * sin(a), north: d * cos(a)) }
        guard let on = ActiveRoute(steps: [([at(-20), at(1500)], "")], expectedTime: 0) else { return }
        route = on
        along = 20
        fixAlong = 20
        fixTime = clock
        fixGone = odometer.gone
        placed = p
        bias = (0, 0)
        finish = on.path.length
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
        furtherIn = 0
    }

    /// The new road as the map has it, laid on the ground from where the car is thought to be.
    private func mapped(_ c: RouteCorner, _ h: Double) -> (point: SIMD2<Double>, way: Double)? {
        // Further into the road is to the left after a right turn, and to the right after a left turn.
        let further = Double(furtherIn) * LaneMap.laneWidth * (c.angle < 0 ? 1 : -1)
        if laneIsKnown(c), let road = onPicture?.road { return (road.point + SIMD2(cos(road.way), -sin(road.way)) * further, road.way) }
        guard let car = bestPlace?.at else { return nil }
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
            var curve = TurnCurve(exit: exit - local(path.smoothed(at: from)), way: way, ray: SIMD2(sin(r), cos(r)), sweep: c.width)
            curve?.lead = from - along
            return curve
        }
        // Where the car points says more about the next stretch than the map's idea of the road's direction.
        let hold = max(0, 1 - max(0, abs(off) - 6) / 8) * 0.3, r = off * hold * .pi / 180 + bend * LineSteadier.leadOfRearWheels
        return TurnCurve(exit: exit, way: way, ray: SIMD2(sin(r), cos(r)), sweep: c.width)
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
        if lanes.layout != nil || (road != nil && clock - roadSeen < 0.5) { linesSeen = clock }
        changeLane(dt)
        // Nearly there, the band lies in that lane itself.
        let there = change.map { abs($0.to - moved) < (road?.width ?? 3.5) * 0.5 } ?? false
        let target = (planner.advice?.lanes ?? 0) > 0 && clock - linesSeen < 3 && clock > restUntil && !there ? 1.0 : 0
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
        let (points, stay) = chosen(path, round: fresh, heading: h)
        fresh.points = points
        ownLane = stay.map { p in RoadLine(points: p, along: p.indices.map { odometer.gone + Double($0) }) }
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

    /// The one path to take, seen from the car: chosen as a whole between the plan, the model's path and the car ahead.
    private func chosen(_ route: RoutePath, round line: RoadLine, heading h: Double) -> (way: [SIMD2<Double>], stay: [SIMD2<Double>]?) {
        var stay: [SIMD2<Double>]?
        let around = corner?.around == true, plain = around ? nil : plainWay(route, heading: h)
        guard var path = PathPlan(way: plain?.points ?? PathPlan.even(line.points)) else { return (line.points, nil) }
        let begin = around ? untilRound : Int.max, found = corner.map(laneIsKnown) ?? false
        if let q = queue, case let p = odometer.frame.view(q.place), p.y > 2 {
            // Behind a waiting car the way leads up to it. At walking pace the model's path is a stub that wavers, and now and
            // then it steers round the car in front. Someone a little to one side is no reason to leave the middle of the lane.
            let i = min(path.way.count - 1, Int(p.y))
            path.pass(at: i, off: simd_dot(SIMD2(max(-0.8, min(0.8, p.x)), p.y) - path.way[i], path.across(i)), spread: 0.3)
        } else if let v = view, clock - v.time < 0.7, plan.count == DrivingView.count {
            // Where the route simply goes on, the model may still fancy a side road or a driveway.
            path.follow(plan.map(odometer.frame.view), times: DrivingView.times, limit: begin, open: corner == nil, found: found)
        }
        if around { path.hold(from: begin) } else if let c = corner, let plain, !plain.aside.isEmpty {
            if c.angle > 0, queue == nil, pace > 2, clock - kerb.time < 0.7, lineBeside < 0.35 {
                path.lean(toKerb: kerb.points.map(odometer.frame.view), from: Int(max(12, pace * 1.8)), until: (plain.aside.keys.min() ?? 0) - 10)
            }
            path.end(in: found ? .found(spread: onPicture?.spread ?? 1) : laneIsLikely(c) ? .byGPS : .guessed, aside: plain.aside)
        } else { path.keep() }
        if let c = change, swing.value > 0.02 {
            stay = PathPlan.even(path.solve())
            // Evenly over, in two and a half seconds or what is left of them, and there before the turn begins. So it is beside the car
            // ahead, and to be seen, before it gets that far.
            let begin = max(3, Int(pace * 0.2)), limit = (plain?.aside.keys.min()).map { $0 - 8 } ?? .max, left = c.to - moved
            path.shift(to: left * min(1, swing.value), from: begin, until: min(limit, begin + max(13, Int(pace * 2.4 * max(0.55, min(1.1, (abs(left) / 3.5).squareRoot()))))))
        }
        if let a = aim(RoadLine(points: path.way, along: [])), a.share > 0.05 { path.pass(at: Int(a.at), off: a.off, spread: 0.8 / a.share.squareRoot()) }
        return (PathPlan.even(path.solve()), stay)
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

    /// Onto a ramp or slip lane, which the map draws as a bending road of its own: straight on to where it begins, or from
    /// wherever on it the car is, and then along it. Nil where there is none, or the car has not taken it.
    private func rampWay(_ c: RouteCorner, heading h: Double, first: Double) -> (points: [SIMD2<Double>], aside: [Int: Double], to: Double?)? {
        guard let bend = exits.first(where: { $0.corner == c })?.bend, let path = route?.path, let car = bestPlace?.at else { return nil }
        let a = h * .pi / 180, o = Geo.offset(from: car, to: c.exitPoint), known = laneIsKnown(c)
        let q = bend.map { p -> SIMD2<Double> in
            if known, let on = onPicture { return odometer.frame.view(on.ground(p)) }
            let e = SIMD2(o.east + p.x, o.north + p.y)
            return SIMD2(e.x * cos(a) - e.y * sin(a), e.x * sin(a) + e.y * cos(a))
        }
        func way(_ i: Int) -> SIMD2<Double> { simd_normalize(q[min(q.count - 1, i + 2)] - q[max(0, min(q.count - 3, i - 2))]) }
        let near = q.indices.min { simd_length_squared(q[$0]) < simd_length_squared(q[$1]) }!, go = SIMD2(sin(first), cos(first))
        var points = [SIMD2<Double>.zero], from = 0
        // Left across a junction the map's line is only a sketch up to where the ramp has its own pavement. That stretch is driven
        // as one even bend, as long before the meeting point of the two ways as after it.
        let own = bend.indices.min { simd_length_squared(bend[$0]) < simd_length_squared(bend[$1]) }!
        if c.angle < 0, own > near + 5, own < q.count - 14, case let e = q[own], case let w = way(own), abs(remainder(atan2(w.x, w.y) - first, 2 * .pi)) > 0.35, case let cross = go.x * w.y - go.y * w.x, abs(cross) > 0.12,
           case let out = simd_length(e - go * ((e.x * w.y - e.y * w.x) / cross)), let curve = TurnCurve(exit: e, way: w, ray: go, sweep: out), curve.ahead > 5, simd_dot(e - curve.landing, w) > -3 {
            points += curve.points(step: RoadLine.step).dropFirst()
            if simd_dot(e - points[points.count - 1], w) > 1 { points.append(e) }
            let on = Int(curve.joins)
            return rampOn(c, path, points + q[(own + 1)...].drop { simd_dot($0 - points[points.count - 1], w) <= 0 }, from: on, last: way(q.count - 3))
        }
        if near == 0, simd_dot(q[0], go) > 0 {
            // Still before it. The wheel is turned a little ahead, more so the more it bends away.
            let turn = abs(remainder(atan2(way(3).x, way(3).y) - first, 2 * .pi)), early = max(6, RouteCorner.tangent(for: turn * 180 / .pi)), far = simd_dot(q[0], go)
            while Double(points.count) < far - early, points.count < RoadLine.count { points.append(points[points.count - 1] + go) }
            from = min(q.count - 12, Int(early))
        } else {
            // Too far beside it: the driver has gone another way.
            guard near < q.count - 14, simd_length(q[near]) < 4 else { return nil }
            from = min(q.count - 12, near + max(8, Int(simd_length(q[near]) * 6)))
        }
        guard from > 0 else { return nil }
        // One even bend over to it.
        let p = points[points.count - 1], e = q[from], d = way(from), l = simd_length(e - p)
        guard l > 2, simd_dot(e - p, go) > 0 else { return nil }
        let steps = max(2, Int(l * 1.04))
        for k in 1...steps {
            let t = Double(k) / Double(steps), t2 = t * t, t3 = t2 * t
            points.append(p * (2 * t3 - 3 * t2 + 1) + go * (l * (t3 - 2 * t2 + t)) + e * (3 * t2 - 2 * t3) + d * (l * (t3 - t2)))
        }
        let on = points.count
        return rampOn(c, path, points + q[(from + 1)...], from: on, last: way(q.count - 3))
    }

    /// The way along a ramp carried on down the road it leads to. `from` is where it reaches the ramp's own pavement, `last` how the ramp ends.
    private func rampOn(_ c: RouteCorner, _ path: RoutePath, _ way: [SIMD2<Double>], from on: Int, last: SIMD2<Double>) -> (points: [SIMD2<Double>], aside: [Int: Double], to: Double?)? {
        var points = PathPlan.even(way)
        guard points.count > 8 else { return nil }
        while points.count < RoadLine.count {
            let b = points[points.count - 1] - points[points.count - 4], s = Double(points.count - on), w = atan2(b.x, b.y) + Geo.wrap180(path.bearing(at: min(path.length - 1, c.end + s + 1), span: 10) - path.bearing(at: min(path.length - 1, c.end + s), span: 10)) * .pi / 180
            points.append(points[points.count - 1] + SIMD2(sin(w), cos(w)))
        }
        return (points, Dictionary(uniqueKeysWithValues: (min(on, points.count - 1)..<min(points.count, on + 36)).map { ($0, 0.0) }), atan2(last.x, last.y))
    }

    /// How the new road bends on beyond a corner, `d` metres into it, clockwise radians. Right behind the corner the map's line
    /// is still coming round, and that is not the road's bend.
    private func bendBeyond(_ c: RouteCorner, _ d: Double, _ path: RoutePath) -> Double {
        let t = max(0, min(1, (d - 6) / 10)), bent = Geo.wrap180(path.bearing(at: min(path.length - 1, c.end + 6 + d), span: 10) - c.exit) * .pi / 180
        return max(-0.5, min(0.5, bent)) * t * t * (3 - 2 * t)
    }

    /// The way as the plan alone has it, seen from the car: on along the road, and at a turn one single bend onto the new road.
    /// Clean in shape before anything else. Where exactly the new road's lane lies is `aside`, metres right of this way for every
    /// metre of it on the new road, and pulls only as hard as it is known.
    private func plainWay(_ path: RoutePath, heading h: Double) -> (points: [SIMD2<Double>], aside: [Int: Double], to: Double?) {
        // It leaves the way the car is going.
        let first = -headingBias * .pi / 180 + bend * LineSteadier.leadOfRearWheels, n = RoadLine.count
        var points = [SIMD2<Double>.zero]
        func go(_ a: Double) { points.append(points[points.count - 1] + SIMD2(sin(a), cos(a)) * RoadLine.step) }
        /// How the route bends from one place on it to another, clockwise radians.
        func bends(_ from: Double, _ to: Double) -> Double { Geo.wrap180(path.bearing(at: min(path.length - 1, to), span: 8) - path.bearing(at: min(path.length - 1, from), span: 8)) * .pi / 180 }
        guard let c = corner, !c.around, let road = newRoadHere(), abs(c.left(from: h)) > 15 else {
            while points.count < n { go(first + bends(along + 2, along + 2 + Double(points.count))) }
            return (points, [:], nil)
        }
        let to = atan2(road.way.x, road.way.y), left = remainder(to - first, 2 * .pi), side = left < 0 ? -1.0 : 1.0
        var ray = first, lead = 0.0
        // While the corner is still a way off, the road leads up to it with whatever bends it has.
        if c.start - along > 32 {
            lead = c.start - along - 30
            while Double(points.count) < lead { go(first + bends(along + 2, along + 2 + Double(points.count))) }
            ray = first + bends(along + 2, c.start - 26)
        }
        if let ramp = rampWay(c, heading: h, first: first) { return ramp }
        let from = points[points.count - 1], turn = remainder(to - ray, 2 * .pi)
        let least = 5.5 * tan(min(abs(turn), 2.1) / 2)
        if turn * side > 0.2, let curve = TurnCurve(exit: road.point - from, way: road.way, ray: SIMD2(sin(ray), cos(ray)), sweep: c.width), curve.ahead > least {
            for p in curve.points(step: RoadLine.step).dropFirst() where points.count < n { points.append(from + p) }
        } else {
            // No room left for a bend that ends in that lane, or nearly round already: the wheel comes back evenly from here.
            let felt = bend * side > 0.02 ? 1 / abs(bend) : 10, radius = max(6, min(25, felt)), length = radius * abs(turn)
            var d = 0.5
            while d < length, points.count < n { go(ray + turn * d / length); d += RoadLine.step }
        }
        let landed = points.count - 1
        while points.count < n { go(to + bendBeyond(c, Double(points.count - landed) + 4, path)) }
        var aside: [Int: Double] = [:]
        // How far off the lane lies is read where the way comes out. From there on both follow the same road, however it bends.
        let across = SIMD2(road.way.y, -road.way.x), out = min(points.count - 1, landed + 1), off = simd_dot(road.point - points[out], across)
        for i in max(1, landed - 6)..<max(2, min(n, landed + 30)) where i < points.count {
            let d = points[i] - points[i - 1]
            if i >= out { aside[i] = off } else if abs(remainder(to - atan2(d.x, d.y), 2 * .pi)) < 0.4 { aside[i] = simd_dot(road.point - points[i], across) }
        }
        return (points, aside, to)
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
        if let route, onRoute || isLost {
            var state = RenderState(car: placed ?? route.path.smoothed(at: along), heading: direction ?? route.path.bearing(at: along),
                               along: along, path: isLost ? nil : route.path, maneuver: maneuver, pose: pose,
                               profile: profile, lanes: lanes.layout, advice: advice, speed: speed,
                               line: settled ? drivenLine : nil, band: settled ? band.line : nil, sight: min(odometer.gone + reachShown, odometer.gone + max(0, finish - along)), light: signalNow, stop: stopAt,
                               stopFace: remainder(stopFace - odometer.facing, 2 * .pi),
                               hold: max(0, min(1, hold.value)), bar: max(0, min(1, bar.value)), red: max(0, min(1, red.value)), clear: max(0, min(1, softEnd.value)), cut: odometer.gone + cutShown.value, lead: leadShown, start: [startSide.value, startDown?.value ?? .infinity],
                               swing: maskFacing.map { max(-0.2, min(0.2, odometer.facing - $0)) } ?? 0, turnSign: scene.camera.flatMap { sign.seen(from: $0, pose: pose) },
                               laneCue: max(0, min(1, cue.value)), laneSide: cueSide, laneWidth: (road ?? lanes.layout)?.width ?? 3.5)
            if let c = change, let own = ownLane { state.laneWay = own; state.laneAside = c.to - moved }
            if let c = corner ?? corners.first, let e = exit(c) {
                state.landing = (c.at, e.lane.right + Double(corner == c ? furtherIn : 0) * LaneMap.laneWidth * (c.angle < 0 ? 1 : -1))
            }
            return state
        }
        guard let lastFix else { return nil }
        let h = direction ?? 0
        let travelled = speed * min(2, max(0, clock - fixTime)), a = h * .pi / 180
        return RenderState(car: Geo.coordinate(from: lastFix.coordinate, east: travelled * sin(a), north: travelled * cos(a)),
                           heading: h, along: 0, path: nil, maneuver: nil, pose: pose, speed: speed)
    }
}
