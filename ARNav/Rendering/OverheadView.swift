import CarPlay
import Combine
import MapKit
import UIKit

/// The view from straight above that glides in beside the road picture when a turn comes near: satellite picture, the
/// way to take, and the car, always driving up the panel.
///
/// The car is shown on the route, at the place the engine says it has reached. That leaves one number to keep smooth, so
/// GPS noise cannot shake the picture; the zoom follows from it, and so does the direction outside of turns.
@MainActor
final class OverheadView: UIView {
    /// The side of the phone's screen the panel is taking up, for whatever else is there. 0 when it is away.
    final class Place: ObservableObject {
        static let shared = Place()
        @Published fileprivate(set) var side = 0
    }

    static let setting = "overheadView"
    private static var isOn: Bool { UserDefaults.standard.object(forKey: setting) as? Bool ?? true }

    private let glass = UIView(), world = CALayer(), ribbon = CAShapeLayer(), ribbonEdge = CAShapeLayer()
    private let halo = CAShapeLayer(), casing = CAShapeLayer(), core = CAShapeLayer(), headCasing = CAShapeLayer(), head = CAShapeLayer()
    private let marker = CALayer(), credit = UILabel()
    private var layers: [OverheadPictures.Spot: CALayer] = [:]

    private var plan = TurnPreview()
    private var route: (length: Double, count: Int, start: Double)?
    private var path: RoutePath?
    private var spots: [Double: [OverheadPictures.Spot]] = [:]
    /// The U-turns on the route.
    private var rounds: [RouteCorner] = []
    /// How far right of the map's line to draw the way, before and after each turn; see `CentreLine`.
    private var lanes: [Double: Lane] = [:]
    private struct Lane { var before = 0.0, after = 0.0, wishBefore = 0.0, wishAfter = 0.0, known = false }
    private var origin = CLLocationCoordinate2D()
    private var originTurn: Double?

    /// The newest word from the engine.
    private var along = 0.0, pace = 0.0, heard = 0.0, stray = (east: 0.0, north: 0.0), lost = 0.0
    private var facing: Double?, swing = 0.0
    private var asked = 0.0

    // What is drawn, each following the newest word softly.
    private var shown = Eased(0), place = Eased(0), zoom = Eased(0), tip = Eased(0), way = Eased(0), lean = Eased(0)
    private var offEast = Eased(0), offNorth = Eased(0)
    private var placeNow = 0.0
    private var clock = 0.0
    private var sideNow = 1

    private var onCarPlay: Bool { traitCollection.userInterfaceIdiom == .carPlay }

    override init(frame: CGRect) {
        super.init(frame: frame)
        isUserInteractionEnabled = false
        isHidden = true
        layer.shadowColor = UIColor.black.cgColor
        layer.shadowOpacity = 0.45
        layer.shadowRadius = 14
        layer.shadowOffset = CGSize(width: 0, height: 4)
        glass.backgroundColor = UIColor(red: 0.10, green: 0.12, blue: 0.15, alpha: 1)
        glass.layer.cornerRadius = 22
        glass.layer.cornerCurve = .continuous
        glass.layer.masksToBounds = true
        glass.layer.borderWidth = 1
        glass.layer.borderColor = UIColor(white: 1, alpha: 0.22).cgColor
        addSubview(glass)
        world.anchorPoint = .zero
        glass.layer.addSublayer(ribbonEdge)
        glass.layer.addSublayer(ribbon)
        glass.layer.addSublayer(world)
        let blue = UIColor(red: 0.13, green: 0.52, blue: 1, alpha: 1).cgColor, navy = UIColor(red: 0.02, green: 0.16, blue: 0.48, alpha: 1).cgColor
        for (l, color, width) in [(ribbonEdge, UIColor(white: 0.42, alpha: 1).cgColor, 1.0), (ribbon, UIColor(red: 0.21, green: 0.24, blue: 0.29, alpha: 1).cgColor, 1),
                                  (halo, UIColor(red: 0.05, green: 0.38, blue: 1, alpha: 0.28).cgColor, 17), (casing, navy, 9.4), (core, blue, 7)] {
            l.fillColor = nil
            l.strokeColor = color
            l.lineWidth = width
            l.lineJoin = .round
            l.lineCap = l === halo ? .butt : .round
        }
        for (l, color, width) in [(headCasing, navy, 4.9), (head, blue, 2.5)] {
            l.fillColor = color
            l.strokeColor = color
            l.lineWidth = width
            l.lineJoin = .round
        }
        for l in [halo, casing, headCasing, core, head] { glass.layer.addSublayer(l) }
        let car = Self.carImage()
        marker.contents = car.cgImage
        marker.bounds = CGRect(origin: .zero, size: car.size)
        glass.layer.addSublayer(marker)
        credit.text = "\u{F8FF} Maps"
        credit.font = .systemFont(ofSize: 9, weight: .semibold)
        credit.textColor = UIColor(white: 1, alpha: 0.75)
        credit.layer.shadowOpacity = 0.6
        credit.layer.shadowRadius = 1.5
        credit.layer.shadowOffset = .zero
        credit.sizeToFit()
        glass.addSubview(credit)
    }

    required init?(coder: NSCoder) { fatalError() }

    override func didMoveToWindow() {
        super.didMoveToWindow()
        if window == nil { OverheadPictures.shared.want([], for: self) }
    }

    // MARK: News from the engine

    /// Once for every new picture from the camera. Nil when there is nothing to guide on.
    func take(_ state: RenderState?, route active: ActiveRoute?) {
        let now = CACurrentMediaTime()
        guard Self.isOn, let state, let active else {
            if route != nil { route = nil; plan.end() }
            fetch(now)
            return
        }
        let mark = (active.path.length, active.maneuvers.count, active.maneuvers.first?.along ?? 0)
        if route == nil || route! != mark {
            let old = route == nil || path == nil ? nil : point(path!.smoothed(at: placeNow))
            route = mark
            path = active.path
            plan.onlySide = onCarPlay ? 1 : nil
            plan.begin(TurnPreview.turns(on: active))
            rounds = active.maneuvers.compactMap { RouteCorner(active.path, at: $0.along, side: $0.kind.told) }.filter(\.around)
            spots = [:]
            lanes = [:]
            along = state.along
            pace = state.speed
            place = Eased(along)
            placeNow = along
            // The new route may lie a little elsewhere: the car glides over instead of jumping.
            if let old, shown.value > 0.02 {
                let p = point(active.path.smoothed(at: along))
                offEast = Eased(old.x - p.x)
                offNorth = Eased(p.y - old.y)
            }
        }
        guard let path else { return }
        let before = heard
        if state.path != nil {
            let dt = now - heard
            let step = state.along - along
            if step > 40 || step < -25 { along = state.along; pace = state.speed }
            else if dt < 0.5 {
                // In a corner the engine's place jumps ahead now and then. The car on the panel never drives backwards, and
                // makes up ground no faster than looks natural.
                let ahead = max(0, min(step, (state.speed * 1.5 + 1.5) * dt))
                along += ahead
                if dt > 0.001 { pace += (ahead / dt - pace) * (1 - exp(-dt / 0.25)) }
            } else { along = max(along, state.along); pace = state.speed }
        }
        heard = now
        // The arrow ends in the same lane as the band on the road.
        if let l = state.landing {
            if lanes[l.turn] == nil { lanes[l.turn] = Lane() }
            lanes[l.turn]!.wishAfter = l.right
        }
        let here = path.smoothed(at: along), o = Geo.offset(from: here, to: state.car), far = hypot(o.east, o.north)
        // Clearly away from the route the car is shown where it really is.
        let off = state.path == nil ? 1 : max(0, min(1, (far - 14) / 10))
        stray = (o.east * off, o.north * off)
        lost = off
        if let f = facing, now > before, now - before < 0.5 {
            swing += (max(-60, min(60, Geo.wrap180(state.heading - f) / (now - before))) - swing) * (1 - exp((before - now) / 0.15))
        } else { swing = 0 }
        facing = state.heading
        let road = path.bearing(at: along + 8, span: 8)
        plan.update(time: now, along: along, speed: state.speed, offBy: abs(Geo.wrap180(state.heading - road)), onRoute: state.path != nil) { turn in
            guard let s = spots[turn.at], s.allSatisfy(OverheadPictures.shared.settled) else { return false }
            return lanes[turn.at]?.known ?? false || OverheadPictures.shared.pictures[s[1]]?.drawn ?? true
        }
        fetch(now)
    }

    /// Asks for the pictures needed now or in a moment, and only those.
    private func fetch(_ now: Double) {
        guard now - asked > 0.25 else { return }
        asked = now
        var need = plan.wanted
        if let t = plan.turn, plan.isShown || shown.value > 0.01, !need.contains(t) { need.append(t) }
        for t in need where spots[t.at] == nil { spots[t.at] = ground(for: t) }
        OverheadPictures.shared.want(need.flatMap { spots[$0.at] ?? [] }, for: self)
        need.forEach(readLane)
    }

    /// Off until it is clear that Apple's terms allow software to read its satellite pictures, not only to show them.
    private static let readsPictures = false

    /// Looks once at the picture of a junction for the line between the two directions of traffic.
    private func readLane(_ t: TurnPreview.Turn) {
        guard Self.readsPictures, lanes[t.at] == nil, let path, let s = spots[t.at]?.last, let p = OverheadPictures.shared.pictures[s], !p.drawn else { return }
        lanes[t.at] = Lane()
        let length = path.length
        Task.detached(priority: .utility) { [weak self] in
            func shift(_ from: Double, _ to: Double) -> Double {
                guard to - from > 16 else { return 0 }
                return CentreLine.shift(CentreLine.find(OverheadPictures.yellow(in: p, around: s.centre, along: path, from...to)))
            }
            let before = shift(max(0, t.at - 100), t.at - 10), after = shift(t.end + 8, min(length, t.end + 95))
            await self?.gotLane(t.at, before, after, length)
        }
    }

    private func gotLane(_ turn: Double, _ before: Double, _ after: Double, _ length: Double) {
        guard path?.length == length, lanes[turn] != nil else { return }
        lanes[turn]!.wishBefore = before
        lanes[turn]!.wishAfter = after
        lanes[turn]!.known = true
    }

    /// The way as it is drawn. Maps draw a U-turn as a square end or as a line folded back on itself; a car goes round.
    private func spot(_ s: Double) -> CGPoint {
        for c in rounds {
            let a = c.entry * .pi / 180, side = c.angle < 0 ? -1.0 : 1.0
            let on = CGVector(dx: sin(a), dy: -cos(a)), over = CGVector(dx: cos(a) * side, dy: sin(a) * side)
            func pair(_ r: Double) -> (from: Double, to: Double, p: CGPoint, q: CGPoint, wide: Double) {
                let from = c.at - r + 1.5, p = lane(from)
                // The spot on the way back that is level with where the turn begins.
                let to = stride(from: c.end, to: c.end + 40, by: 1).first { let q = lane($0); return (q.x - p.x) * on.dx + (q.y - p.y) * on.dy <= 0 } ?? c.end + 20
                let q = lane(to)
                return (from, to, p, q, (q.x - p.x) * over.dx + (q.y - p.y) * over.dy)
            }
            let r = max(6.5, min(TurnCurve.widest, pair(8).wide / 2)), e = pair(r)
            guard s > e.from, s < e.to + 24 else { continue }
            let end = CGPoint(x: e.p.x + over.dx * 2 * r, y: e.p.y + over.dy * 2 * r)
            if s <= e.to {
                let t = (s - e.from) / max(1, e.to - e.from) * .pi
                return CGPoint(x: e.p.x + (on.dx * sin(t) + over.dx * (1 - cos(t))) * r, y: e.p.y + (on.dy * sin(t) + over.dy * (1 - cos(t))) * r)
            }
            // Then over to the lane, if the circle came out beside it.
            let t = (s - e.to) / 24, w = 1 - t * t * (3 - 2 * t), p = lane(s)
            return CGPoint(x: p.x + (end.x - e.q.x) * w, y: p.y + (end.y - e.q.y) * w)
        }
        return lane(s)
    }

    /// The map's line, moved over to the right side of the road.
    private func lane(_ s: Double) -> CGPoint {
        guard let path else { return .zero }
        let p = point(path.smoothed(at: s)), aside = shift(s)
        guard abs(aside) > 0.01 else { return p }
        let a = path.bearing(at: s) * .pi / 180
        return CGPoint(x: p.x + cos(a) * aside, y: p.y + sin(a) * aside)
    }

    private func shift(_ s: Double) -> Double {
        func ease(_ x: Double) -> Double { let t = max(0, min(1, x)); return t * t * (3 - 2 * t) }
        var last: (place: Double, value: Double)?
        for t in plan.turns {
            guard let l = lanes[t.at] else { continue }
            let from = t.at - 6, to = t.end + 6
            if s <= from {
                // Between two turns the one road's two readings blend into each other.
                guard let last else { return l.before }
                return last.value + (l.before - last.value) * ease((s - last.place) / max(1, from - last.place))
            }
            if s < to { return l.before + (l.after - l.before) * ease((s - from) / (to - from)) }
            last = (to, l.after)
        }
        return last?.value ?? 0
    }

    /// Two pictures per turn: the whole approach, and the junction itself in full detail.
    private func ground(for t: TurnPreview.Turn) -> [OverheadPictures.Spot] {
        guard let path else { return [] }
        // In steps, so that phone and car screen ask for the same pictures.
        let back = ((TurnPreview.early(pace) + 70) / 40).rounded(.up) * 40, front = 110.0
        let middle = path.smoothed(at: max(0, t.at - (back - front) / 2)), close = path.smoothed(at: t.at + (t.sharp ? 0 : 30))
        return [.init(latitude: middle.latitude, longitude: middle.longitude, metres: min(1000, (back + front) * 1.41), points: 700),
                .init(latitude: close.latitude, longitude: close.longitude, metres: 240, points: 800)]
    }

    // MARK: Every screen refresh

    func refresh(in area: CGRect, safe: UIEdgeInsets) {
        let now = CACurrentMediaTime(), dt = min(0.1, max(0, now - clock))
        clock = now
        let up = plan.isShown && now - heard < 1.5
        if up, shown.value < 0.02 {
            // Out of sight everything may jump to where it belongs.
            sideNow = plan.side
            place = Eased(along)
            placeNow = along
            zoom = Eased(log(plan.reach))
            tip = Eased(plan.tip)
            way = Eased(aim)
            lean = Eased(leanTarget)
            offEast = Eased(stray.east)
            offNorth = Eased(stray.north)
            layers.values.forEach { $0.removeFromSuperlayer() }
            layers = [:]
        }
        shown.move(to: up ? 1 : 0, time: up ? 0.65 : 0.5, dt: dt)
        let away = !up && shown.value < 0.004
        if !onCarPlay, Place.shared.side != (up ? sideNow : 0) { Place.shared.side = up ? sideNow : 0 }
        if isHidden != away { isHidden = away }
        guard !away, let path else {
            if !layers.isEmpty { layers.values.forEach { $0.removeFromSuperlayer() }; layers = [:] }
            return
        }
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        defer { CATransaction.commit() }

        let box = Self.box(in: area, safe: safe, side: sideNow, carPlay: onCarPlay)
        // A short way with a fade: from behind the edge it would have to rush.
        let gone = Double(sideNow) * 90
        bounds.size = box.size
        center = CGPoint(x: box.midX + gone * (1 - min(1, shown.value)), y: box.midY)
        alpha = max(0, min(1, shown.value * 1.15))
        if glass.frame.size != box.size {
            glass.frame = bounds
            layer.shadowPath = UIBezierPath(roundedRect: bounds, cornerRadius: 22).cgPath
            credit.frame.origin = CGPoint(x: 11, y: box.height - credit.bounds.height - 7)
            for l in [halo, casing, core, headCasing, head, ribbon, ribbonEdge] { l.frame = bounds }
        }

        // The place runs on between two words from the engine; the target is led by its own speed so nothing lags.
        let late = min(0.25, now - heard), settle = 0.32
        place.move(to: along + pace * late + pace * settle, time: settle, dt: dt)
        placeNow = place.value < placeNow && place.value > placeNow - 10 ? placeNow : place.value
        // Closing in follows the car; drawing back, when the next turn takes over, takes its time.
        zoom.move(to: log(plan.reach), time: log(plan.reach) > zoom.value ? 1.7 : 0.9, dt: dt)
        tip.move(to: max(plan.tip, placeNow + 16) + (plan.tipRuns ? pace * 1.1 : 0), time: 1.1, dt: dt)
        way.move(to: way.value + Geo.wrap180(aim - way.value) + swing * min(1, abs(swing) / 6) * 0.3, time: 0.3, dt: dt)
        lean.move(to: leanTarget, time: 0.9, dt: dt)
        for k in lanes.keys {
            let blend = shown.value < 0.05 ? 1 : 1 - exp(-dt / 0.5)
            lanes[k]!.before += (lanes[k]!.wishBefore - lanes[k]!.before) * blend
            lanes[k]!.after += (lanes[k]!.wishAfter - lanes[k]!.after) * blend
        }
        offEast.move(to: stray.east, time: 0.5, dt: dt)
        offNorth.move(to: stray.north, time: 0.5, dt: dt)

        if originTurn != plan.turn?.at {
            originTurn = plan.turn?.at
            origin = path.smoothed(at: plan.turn?.at ?? along)
            layers.forEach { put($1, $0) }
        }
        let size = box.size, anchor = CGPoint(x: size.width * (0.5 + lean.value), y: size.height * 0.79)
        let scale = (anchor.y - 8) / exp(zoom.value)
        var car = spot(placeNow)
        car.x += offEast.value
        car.y -= offNorth.value
        let view = CGAffineTransform(translationX: anchor.x, y: anchor.y).scaledBy(x: scale, y: scale)
            .rotated(by: -way.value * .pi / 180).translatedBy(x: -car.x, y: -car.y)
        world.setAffineTransform(view)
        showPictures()
        draw(path, view, scale)
        marker.position = anchor
        let turned = max(-14, min(14, Geo.wrap180(path.bearing(at: placeNow, span: 3) - way.value) * 0.5)) * (1 - lost)
        marker.setAffineTransform(CGAffineTransform(rotationAngle: turned * .pi / 180))
    }

    /// Which way is up. On a straight road that is the road itself, which never trembles; as soon as the car clearly
    /// points elsewhere, as in a turn, it is the car, so that the panel turns together with the picture of the road.
    private var aim: Double {
        let road = bearing(placeNow)
        guard let facing else { return road }
        let off = Geo.wrap180(facing - road), t = max(lost, min(1, max(0, (abs(off) - 3) / 6)))
        return road + off * t * t * (3 - 2 * t)
    }

    /// The direction of the route around a place, a little ahead rather than behind.
    private func bearing(_ s: Double) -> Double {
        guard let path else { return 0 }
        return Geo.bearing(path.smoothed(at: max(0, s - 5)), path.smoothed(at: min(path.length, s + 9)))
    }

    /// The car moves over a little to leave room on the side of the turn, until it has been taken.
    private var leanTarget: Double {
        guard let t = plan.turn, along < t.at else { return 0 }
        return Double(-t.side) * 0.09
    }

    /// Metres right of and below the middle of the current junction, north up.
    private func point(_ c: CLLocationCoordinate2D) -> CGPoint {
        let o = Geo.offset(from: origin, to: c)
        return CGPoint(x: o.east, y: -o.north)
    }

    private func put(_ l: CALayer, _ s: OverheadPictures.Spot) { l.position = point(s.centre) }

    private func showPictures() {
        let store = OverheadPictures.shared.pictures, needed = Set(spots.values.joined())
        // After a change of route the old ground stays until the new pictures are there.
        if needed.allSatisfy(OverheadPictures.shared.settled) {
            for (s, l) in layers where !needed.contains(s) { l.removeFromSuperlayer(); layers[s] = nil }
        }
        for (s, p) in store where needed.contains(s) {
            if let l = layers[s] {
                if (l.contents as! CGImage) !== p.image {
                    // The satellite picture came after all: it takes over from the street map without a jump.
                    let blend = CATransition()
                    blend.duration = 0.5
                    l.add(blend, forKey: "blend")
                    l.contents = p.image
                    l.bounds = CGRect(x: 0, y: 0, width: p.metres, height: p.metres)
                }
                continue
            }
            let l = CALayer()
            l.bounds = CGRect(x: 0, y: 0, width: p.metres, height: p.metres)
            l.contents = p.image
            l.minificationFilter = .trilinear
            l.zPosition = -p.metres
            put(l, s)
            world.addSublayer(l)
            layers[s] = l
            guard shown.value > 0.05 else { continue }
            let fade = CABasicAnimation(keyPath: "opacity")
            fade.fromValue = 0
            fade.duration = 0.5
            l.add(fade, forKey: "fade")
        }
    }

    private func draw(_ path: RoutePath, _ view: CGAffineTransform, _ scale: Double) {
        func at(_ s: Double) -> CGPoint { spot(s).applying(view) }
        /// Fixed places along the route, so that corners keep their shape while the car moves up to them.
        func line(_ from: Double, _ to: Double) -> CGMutablePath {
            let p = CGMutablePath(), step = scale > 1.6 ? 1.0 : 2
            p.move(to: at(from))
            var s = (from / step).rounded(.down) * step + step
            while s < to { p.addLine(to: at(s)); s += step }
            p.addLine(to: at(to))
            return p
        }
        // Thinner from high up, where it would cover the whole road.
        let size = max(0.66, min(1, 0.42 + scale * 0.26))
        core.lineWidth = 7 * size
        casing.lineWidth = 7 * size + 2.4
        halo.lineWidth = 7 * size + 8
        // The arrow never leaves the panel: while the turn is still out of view it waits at the top.
        let end = min(path.length, tip.value, placeNow + exp(zoom.value) - 5)
        // Arrow head, always as large on the screen, resting on the last piece of the line.
        let long = 13 * size, wide = 9.5 * size, neck = max(placeNow, end - long / scale), a = at(neck), b = at(end)
        let d = hypot(b.x - a.x, b.y - a.y)
        let route = line(min(neck, placeNow + 4 / scale), neck)
        halo.path = route
        casing.path = route
        core.path = route
        let arrow = CGMutablePath()
        if d > 2 {
            let u = CGPoint(x: (b.x - a.x) / d, y: (b.y - a.y) / d), t = CGPoint(x: a.x + u.x * long, y: a.y + u.y * long)
            arrow.move(to: t)
            arrow.addLine(to: CGPoint(x: a.x - u.y * wide - u.x * 2, y: a.y + u.x * wide - u.y * 2))
            arrow.addLine(to: CGPoint(x: a.x + u.y * wide - u.x * 2, y: a.y - u.x * wide - u.y * 2))
            arrow.closeSubpath()
        }
        head.path = arrow
        headCasing.path = arrow
        // The plain drawn road, under the pictures: what is left when there are none.
        let covered = !layers.isEmpty && layers.keys.contains { OverheadPictures.shared.pictures[$0] != nil && $0.metres > 240 }
        ribbon.isHidden = covered && layers.values.allSatisfy { $0.animation(forKey: "fade") == nil }
        ribbonEdge.isHidden = ribbon.isHidden
        credit.isHidden = layers.isEmpty
        if !ribbon.isHidden {
            let road = line(max(0, placeNow - 60), min(path.length, end + 120))
            ribbon.path = road
            ribbonEdge.path = road
            ribbon.lineWidth = max(9, 10.5 * scale)
            ribbonEdge.lineWidth = ribbon.lineWidth + 2.5
        }
    }

    // MARK: Looks

    /// How much of the view is left beside the panel at the height of the horizon, where signs stand: the lowest and the highest x. It
    /// comes in for every turn, on the outside of it, so that is asked for ahead of time. Upright it sits below them.
    static func free(in area: CGRect, view: CGRect, safe: UIEdgeInsets, turn: Int, carPlay: Bool) -> ClosedRange<CGFloat> {
        guard isOn, turn != 0 else { return view.minX...view.maxX }
        let box = box(in: area, safe: safe, side: carPlay ? 1 : -turn, carPlay: carPlay)
        guard box.minY < view.midY else { return view.minX...view.maxX }
        return box.midX < view.midX ? min(box.maxX, view.midX)...view.maxX : view.minX...max(box.minX, view.midX)
    }

    /// Where the panel sits. Upright the phone leaves little beside the line, so there it is slim. On the right it stays above the buttons; on the left it stands under the banner, where the
    /// arrival time steps aside for it. On a CarPlay screen the system's own panels are on the left.
    static func box(in area: CGRect, safe: UIEdgeInsets, side: Int, carPlay: Bool) -> CGRect {
        if carPlay {
            let high = min(205, area.height * 0.66, area.width * 0.34)
            return CGRect(x: area.maxX - high * 0.86 - 10, y: area.minY + 10, width: high * 0.86, height: high)
        }
        let tall = area.height > area.width
        let high = tall ? 190 : min(230, area.height * 0.52), wide = tall ? 122 : high * 0.86
        let x = side > 0 ? area.maxX - safe.right - 16 - wide : area.minX + safe.left + 16
        let bottom = area.maxY - safe.bottom - (tall ? 82 : side > 0 ? 71 : 0)
        return CGRect(x: x, y: bottom - high, width: wide, height: high)
    }

    /// A small white car seen from above.
    private static func carImage() -> UIImage {
        let size = CGSize(width: 26, height: 38)
        return UIGraphicsImageRenderer(size: size).image { c in
            let g = c.cgContext, body = UIBezierPath(roundedRect: CGRect(x: 6, y: 6, width: 14, height: 26), cornerRadius: 5.5)
            g.saveGState()
            g.setShadow(offset: CGSize(width: 0, height: 1), blur: 5, color: UIColor(white: 0, alpha: 0.75).cgColor)
            UIColor(white: 0.97, alpha: 1).setFill()
            body.fill()
            g.restoreGState()
            UIColor(red: 0.13, green: 0.17, blue: 0.23, alpha: 1).setFill()
            let front = UIBezierPath()
            front.move(to: CGPoint(x: 8, y: 13)); front.addQuadCurve(to: CGPoint(x: 18, y: 13), controlPoint: CGPoint(x: 13, y: 10.5))
            front.addLine(to: CGPoint(x: 17, y: 17)); front.addLine(to: CGPoint(x: 9, y: 17)); front.close()
            front.fill()
            let rear = UIBezierPath()
            rear.move(to: CGPoint(x: 9, y: 26)); rear.addLine(to: CGPoint(x: 17, y: 26))
            rear.addLine(to: CGPoint(x: 17.6, y: 28.6)); rear.addQuadCurve(to: CGPoint(x: 8.4, y: 28.6), controlPoint: CGPoint(x: 13, y: 30)); rear.close()
            rear.fill()
        }
    }
}
