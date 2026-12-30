import simd

/// The arrows at a turn. They are stood up once, on the road at the far side of the junction, and from then on only the
/// camera moves.
struct SignAnchor {
    /// Where they should stand, seen from the car: metres right of, ahead of and above the road under the camera, as far as
    /// is known. `face` is the way their back points, clockwise from straight ahead, `left` the metres to the junction,
    /// `early` how far off it may be at this speed: whoever steers needs the arrows some five seconds ahead. `far` how far
    /// off it may be at most: from afar, a few metres or a degree off would put them on the road.
    struct Wish { var place: SIMD3<Double>, face: Double, side: Int, left: Double, bent = false, early = 0.0, far = 62.0
        /// How far to the side they may be put out of the way of a traffic light, the best first.
        var sides = SignAnchor.sides }
    static let sides = [0, -0.8, 0.8, -1.6, 1.6, -2.4, 2.4]

    /// The foot in the still world, and which way their right hand and their top point.
    private var foot = SIMD3<Double>.zero, across = SIMD3(1.0, 0, 0), up = SIMD3(0.0, 0, 1)
    private var side = -1, bent = false
    private var shown = Eased(0)
    private var probe = RoadProbe()
    private(set) var stands = false
    /// How high they are carried, and how free the view of each post is: 0 with a vehicle in between.
    private var high = 2.7, posts = (left: Eased(1), right: Eased(1))
    /// Where they were in the picture, metres right for every metre ahead, and how fast that changes.
    private var place = 0.0, slide = 0.0
    /// Half the width of the three, in metres, and half the distance between the posts.
    static let half = 2.3, apart = 1.06

    mutating func reset() { self = SignAnchor() }

    /// Looks at the picture before they stand, to find how high the road lies where they are to stand.
    mutating func look(_ picture: LumaFrame, _ wish: Wish?, from camera: CameraPlace, pose: CameraPose, vehicles: [SIMD2<Double>]) {
        guard !stands, let wish, simd_length(SIMD2(wish.place.x, wish.place.y)) < 92 else { return }
        let road = camera.world(.zero, on: pose)
        // What a vehicle in between shows is not the road.
        let hidden = vehicles.filter { $0.y > 2 && $0.y < wish.place.y + 6 }.map { ($0.x - 1.0) / $0.y...($0.x + 1.0) / $0.y }
        probe.look(picture, camera: camera, up: camera.world(SIMD3(0, 0, 1), on: pose) - road, road: road, spot: camera.world(wish.place, on: pose), hidden: hidden)
    }

    /// Stands them up once the junction is near enough to know where the road is. Returns whether it did. `lamps` are lit
    /// traffic lights, metres right and up for every metre ahead.
    mutating func stand(_ wish: Wish, from camera: CameraPlace, pose: CameraPose, seeing: Bool, vehicles: [SIMD2<Double>], lamps: [SIMD2<Double>]) -> Bool {
        guard !stands, wish.left > 10, wish.left < min(wish.far, max(seeing ? 34 : 46, wish.early)) else { return false }
        let l = simd_length(SIMD2(wish.place.x, wish.place.y)), spot = camera.world(wish.place, on: pose), rise = probe.rise(over: spot, sigma: 0.1 + 0.012 * l)
        up = camera.world(SIMD3(0, 0, 1), on: pose) - camera.world(.zero, on: pose)
        across = simd_normalize(simd_cross(camera.world(SIMD3(sin(wish.face), cos(wish.face), 0), on: pose) - camera.world(.zero, on: pose), up))
        foot = spot + up * rise
        // Behind another car they are carried higher, to be seen over its roof while waiting.
        high = vehicles.contains { abs($0.x) < 1.6 && $0.y > 2 && $0.y < wish.place.y - 6 } ? max(2.7, min(4.2, 3.3 - wish.place.z - rise)) : 2.7
        // A little to one side, where they do not cover a traffic light, now or from closer by. The lights hang about
        // there or somewhat beyond.
        let off = wish.sides.first { off in
            let c = camera.view(foot + across * off + up * high)
            return !lamps.contains { lamp in
                [5.0, 25].contains { beyond in
                    [0, 0.3, 0.55].contains { near in
                        let z = c.z * (1 - near), k = (c.z + beyond) / (c.z + beyond - c.z * near) * z
                        return abs(lamp.x * k - c.x) < Self.half + 0.4 && abs(lamp.y * k - c.y) < 1.3
                    }
                }
            }
        }
        aside = off ?? 0
        foot += across * aside
        side = wish.side
        bent = wish.bent
        shown = Eased(0)
        let c = camera.view(foot)
        (place, slide) = (c.x / c.z, 0)
        let clear = open(camera, vehicles)
        posts = (Eased(clear.left ? 1 : 0), Eased(clear.right ? 1 : 0))
        stands = true
        return true
    }

    /// Where they stand as seen from the car now, without what they were put to the side on purpose.
    func place(from camera: CameraPlace, pose: CameraPose) -> SIMD3<Double> { camera.road(foot - across * aside, on: pose) }

    /// Brings them back to where they belong, `to`, as seen from the car now: so slowly that nobody sees it, and not for less than
    /// what the photo may be off itself.
    mutating func settle(to: SIMD2<Double>, off: Double, from camera: CameraPlace, pose: CameraPose, dt: Double) {
        guard stands else { return }
        let ground = camera.world(SIMD3(to.x, to.y, 0), on: pose), up = up
        var d = ground + across * aside - foot
        d -= up * simd_dot(d, up)
        let l = simd_length(d), far = simd_length(foot - camera.at)
        guard l > off, l < 9, far > 6 else { return }
        // Sideways it shows most; further away or nearer, hardly at all.
        let look = simd_normalize(foot - camera.at - up * simd_dot(foot - camera.at, up)), deep = look * simd_dot(d, look), wide = d - deep
        func part(_ v: SIMD3<Double>, _ most: Double) -> SIMD3<Double> { let n = simd_length(v); return n > 1e-6 ? v / n * min(n * (1 - off / l), most) : .zero }
        foot += part(wide, Self.creep * far * dt) + part(deep, Self.creep * far * far / 6 * dt)
    }
    /// Radians a second it may move against what stands around it, and how far to the side it was put on purpose.
    private static let creep = 0.002
    private var aside = 0.0

    /// Whether each post can be seen past the vehicles in between.
    private func open(_ camera: CameraPlace, _ vehicles: [SIMD2<Double>]) -> (left: Bool, right: Bool) {
        func free(_ off: Double) -> Bool {
            let c = camera.view(foot + across * off)
            return !vehicles.contains { $0.y > 2 && $0.y < c.z - 2.5 && abs($0.x / $0.y - c.x / c.z) < 1.05 / $0.y + 0.1 / c.z }
        }
        return (free(-Self.apart), free(Self.apart))
    }

    /// Fades them in where they stand, and out before the car gets to them, turns away from them or loses sight of them.
    /// `edge` is how far the screen reaches to the left and the right, at one metre.
    mutating func ease(wanted: Bool, from camera: CameraPlace, edge: (left: Double, right: Double), vehicles: [SIMD2<Double>], dt: Double) {
        guard stands, dt > 0 else { return }
        let c = camera.view(foot), x = c.z > 1 ? c.x / c.z : 9
        slide += ((x - place) / dt - slide) * (1 - exp(-dt / 0.12))
        place = x
        // Where they will be when they have faded. Once out on the side they do not come back for a small swerve.
        // To come in, or back in, they have to stay for a while: swept past while the car swings round, they would only flash by.
        let ahead = shown.value > 0.3 ? 0.3 : 1.2
        let wide = Self.half / max(1, c.z), room = shown.value > 0.3 ? 1 : 0.95
        let inside = max(x, x + slide * ahead) + wide < edge.right * room && min(x, x + slide * ahead) - wide > -edge.left * room
        let clear = wanted && c.z > 9 && inside
        shown.move(to: clear ? 1 : 0, time: clear ? 0.45 : 0.22, dt: dt)
        let see = open(camera, vehicles)
        posts.left.move(to: see.left ? 1 : 0, time: see.left ? 0.12 : 0.2, dt: dt)
        posts.right.move(to: see.right ? 1 : 0, time: see.right ? 0.12 : 0.2, dt: dt)
        if !wanted, shown.value < 0.02 { reset() }
    }

    /// As seen now, in the terms of the pose it will be drawn with.
    func seen(from camera: CameraPlace, pose: CameraPose) -> TurnSign? {
        guard stands, shown.value > 0.02 else { return nil }
        let p = camera.road(foot, on: pose), a = camera.road(foot + across, on: pose) - p, u = camera.road(foot + up, on: pose) - p
        guard p.y > 1 else { return nil }
        // Edge on there is nothing to read.
        let turned = abs(simd_dot(simd_cross(u, a), simd_normalize(SIMD3(p.x, p.y, 0))))
        let strength = min(1, shown.value) * max(0, min(1, (turned - 0.15) / 0.25))
        return strength > 0.01 ? TurnSign(x: p.x, y: p.y, z: p.z, face: atan2(-a.y, a.x), side: side, strength: strength, bent: bent, across: a, up: u, high: high,
                                          posts: SIMD2(max(0, min(1, posts.left.value)), max(0, min(1, posts.right.value)))) : nil
    }
}

extension CameraPlace {
    private static func level(_ pose: CameraPose) -> simd_double3x3 {
        CameraPlace(at: .zero, facing: pose.yawOffset, pitch: pose.pitch, roll: pose.roll).turn
    }

    /// From metres right of, ahead of and above the road under the camera, as `pose` has it, to the still world.
    func world(_ p: SIMD3<Double>, on pose: CameraPose) -> SIMD3<Double> { world(Self.level(pose) * (p - SIMD3(0, 0, pose.height))) }
    /// And back.
    func road(_ p: SIMD3<Double>, on pose: CameraPose) -> SIMD3<Double> { view(p) * Self.level(pose) + SIMD3(0, 0, pose.height) }
}
