import Combine
import CoreLocation
import MapKit
import QuartzCore


struct Destination: Codable, Equatable, Identifiable {
    var name: String
    var detail: String
    var latitude: Double
    var longitude: Double
    var id: String { "\(name)|\(latitude)|\(longitude)" }
    var coordinate: CLLocationCoordinate2D { .init(latitude: latitude, longitude: longitude) }
    var mapItem: MKMapItem {
        let item = MKMapItem(placemark: MKPlacemark(coordinate: coordinate))
        item.name = name
        return item
    }

    init(_ item: MKMapItem) {
        name = item.name ?? "Destination"
        detail = item.placemark.title ?? ""
        latitude = item.placemark.coordinate.latitude
        longitude = item.placemark.coordinate.longitude
    }
}

@MainActor
final class NavigationEngine: NSObject, ObservableObject, CLLocationManagerDelegate {
    static let shared = NavigationEngine()

    enum Phase: Equatable { case idle, routing, navigating, arrived }

    @Published private(set) var phase = Phase.idle
    @Published private(set) var route: ActiveRoute?
    @Published private(set) var destination: Destination?
    @Published private(set) var maneuver: Maneuver?
    @Published private(set) var distanceToManeuver = 0.0
    @Published private(set) var remainingDistance = 0.0
    @Published private(set) var remainingTime = 0.0
    /// Stays put until it is clearly off, or the minute would flip back and forth.
    @Published private(set) var arrival = Date.distantPast
    @Published private(set) var isDemo = false
    /// The drawn road has a fixed camera, so there is nothing to align.
    @Published private(set) var canAlign = true
    @Published private(set) var message: String?
    @Published private(set) var recents: [Destination] = []
    @Published var muted = false { didSet { voice.muted = muted } }
    @Published var calibration = Calibration.load("calibration") { didSet { calibration.save("calibration") } }
    /// Test clips come from a different camera, so they get their own alignment.
    @Published var videoCalibration = Calibration.load("videoCalibration") { didSet { videoCalibration.save("videoCalibration") } }

    private(set) var location: CLLocation?
    /// Set while a recorded drive is standing in for the camera, GPS and motion sensors.
    private(set) var replay: Recording?
    @Published private(set) var advice: LaneAdvice?
    @Published private(set) var light = Light.none
    private var feed: RecordingFeed?
    private var tracker = GuidanceTracker()
    private var readings = 0
    private var views = 0
    private let locationManager = CLLocationManager()
    private let motion = MotionService()
    private let voice = VoiceGuide()
    private var timer: Timer?

    private var along = 0.0
    private var speed = 0.0
    private var lastAdvance = 0.0
    private var requestID = 0
    private var lastReroute = 0.0
    /// Answers in a row that only wanted to turn the car round.
    private var turnedDown = 0
    private var spoken: Set<String> = []

    override init() {
        super.init()
        if let data = UserDefaults.standard.data(forKey: "recents"),
           let saved = try? JSONDecoder().decode([Destination].self, from: data) { recents = saved }
        locationManager.delegate = self
        locationManager.desiredAccuracy = kCLLocationAccuracyBestForNavigation
        locationManager.activityType = .automotiveNavigation
        locationManager.pausesLocationUpdatesAutomatically = false
        motion.onYaw = { [weak self] rate, dt in
            MainActor.assumeIsolated {
                guard let self, self.replay == nil else { return }
                self.turns.append((CACurrentMediaTime(), rate, dt, self.motion.attitude.pitch, self.motion.attitude.roll))
            }
        }
        CameraService.shared.onFrame = { [weak self] frame in self?.look(at: frame) }
        CameraService.shared.onRecordingEnd = { [weak self] in
            guard let self, self.replay != nil else { return }
            self.stop()
            self.message = "End of the recorded drive"
        }
        motion.onRotation = { CameraService.shared.setRotation($0) }
    }

    func activate() {
        locationManager.requestWhenInUseAuthorization()
        locationManager.startUpdatingLocation()
        motion.start()
        CameraService.shared.start()
        RoadWatcher.shared.prepare()
        DrivingWatcher.shared.prepare()
    }

    // MARK: Search and routing

    func search(_ query: String) async -> [Destination] {
        guard query.trimmingCharacters(in: .whitespaces).count > 1 else { return [] }
        let request = MKLocalSearch.Request()
        request.naturalLanguageQuery = query
        if let c = location?.coordinate {
            request.region = MKCoordinateRegion(center: c, latitudinalMeters: 30_000, longitudinalMeters: 30_000)
        }
        let response = try? await MKLocalSearch(request: request).start()
        return (response?.mapItems ?? []).prefix(12).map(Destination.init)
    }

    func navigate(to target: Destination) {
        guard let from = location?.coordinate else { message = "Waiting for GPS"; return }
        CameraService.shared.stopVideo()
        endReplay()
        canAlign = true
        recents = ([target] + recents.filter { $0.id != target.id }).prefix(10).map { $0 }
        UserDefaults.standard.set(try? JSONEncoder().encode(recents), forKey: "recents")
        isDemo = false
        load(from: from, to: target)
    }

    /// Drives a sample route for testing at a desk, over a drawn road or the saved test video.
    func startDemo(video: Bool = false) {
        let item = MKMapItem(placemark: MKPlacemark(coordinate: .init(latitude: 37.3230, longitude: -122.0322)))
        item.name = "Demo destination"
        isDemo = true
        endReplay()
        canAlign = video
        if video { CameraService.shared.startVideo() } else { CameraService.shared.stopVideo() }
        load(from: .init(latitude: 37.3349, longitude: -122.0090), to: Destination(item))
    }

    /// Plays a recorded drive through the same code as live driving.
    func startReplay(_ recording: Recording) {
        guard let video = recording.videoURL else { message = "That drive's video is missing"; return }
        stop()
        let item = MKMapItem(placemark: MKPlacemark(coordinate: recording.end))
        item.name = recording.title
        isDemo = true
        canAlign = false
        replay = recording
        DrivingWatcher.shared.play(recording.name)
        feed = RecordingFeed(recording)
        tracker = GuidanceTracker()
        if let own = recording.ownRoute {
            requestID += 1
            destination = Destination(item)
            begin(own)
            startOnceRead(video)
        } else {
            load(from: recording.start, to: Destination(item)) { [weak self] in self?.startOnceRead(video) }
        }
    }

    /// Before a real trip there is time to read the road while the route is chosen. A recorded drive waits for it a moment.
    private func startOnceRead(_ video: URL) {
        guard JunctionData.isOn, tracker.book == nil else { CameraService.shared.startVideo(recording: video); return }
        message = "Reading the road…"
        let id = requestID
        let start = { [weak self] in
            guard let self, self.requestID == id, self.start != nil else { return }
            self.start = nil
            self.message = nil
            CameraService.shared.startVideo(recording: video)
        }
        self.start = start
        Task { try? await Task.sleep(for: .seconds(12)); start() }
    }
    private var start: (() -> Void)?
    private func roadRead() { start?() }

    func stop() {
        start = nil
        requestID += 1
        timer?.invalidate()
        timer = nil
        CameraService.shared.stopVideo()
        phase = .idle
        canAlign = true
        endReplay()
        tracker.end()
        JunctionData.shared.stop()
        advice = nil
        light = .none
        route = nil
        maneuver = nil
        destination = nil
        isDemo = false
        message = nil
        locationManager.allowsBackgroundLocationUpdates = false
    }

    private func endReplay() {
        guard replay != nil else { return }
        replay = nil
        DrivingWatcher.shared.play(nil)
        feed = nil
        tracker = GuidanceTracker()
        RoadWatcher.shared.reset()
        DrivingWatcher.shared.reset()
    }

    private func load(from: CLLocationCoordinate2D, to target: Destination, rerouting: Bool = false,
                      ready: @escaping () -> Void = {}) {
        requestID += 1
        let id = requestID
        destination = target
        message = rerouting ? "Rerouting…" : "Finding route…"
        if !rerouting { phase = .routing; route = nil; maneuver = nil }
        let request = MKDirections.Request()
        request.source = MKMapItem(placemark: MKPlacemark(coordinate: from))
        request.destination = target.mapItem
        request.transportType = .automobile
        request.departureDate = Date()
        let car = tracker.position ?? from, heading = tracker.travelling
        if rerouting, let heading {
            request.source = MKMapItem(placemark: MKPlacemark(coordinate: Reroute.start(from: car, heading: heading, speed: speed)))
            request.requestsAlternateRoutes = true
        }
        Task {
            do {
                let response = try await MKDirections(request: request).calculate()
                guard id == requestID else { return }
                let found = response.routes.compactMap { ActiveRoute($0, from: rerouting ? car : nil) }
                guard let first = found.first else { throw MKError(.directionsNotFound) }
                if rerouting, let heading {
                    // All of them want to turn round on the spot. Driving on, there is soon a better way, and until then the line
                    // follows the road. Only who has stopped, or finds nothing else for a long time, is sent back.
                    guard let onward = Reroute.best(found, heading: heading) ?? (turnedDown >= (speed < 3 ? 2 : 8) ? first : nil) else { turnedDown += 1; return }
                    turnedDown = 0
                    begin(onward)
                } else { begin(first) }
                ready()
            } catch {
                guard id == requestID else { return }
                message = "No route: \(error.localizedDescription)"
                if !rerouting { phase = .idle; destination = nil; isDemo = false; canAlign = true; endReplay(); CameraService.shared.stopVideo() }
            }
        }
    }

    private func begin(_ active: ActiveRoute) {
        route = active
        spoken = []
        message = nil
        arrival = .distantPast
        along = 0
        speed = 0
        lastAdvance = CACurrentMediaTime()
        if !simulated {
            tracker.begin(active, at: now)
            // Loading for an older route stops when a new one begins.
            JunctionData.shared.load(tracker.turns, on: active.path) { [weak self] picture in
                guard let self else { return }
                // Those of turns long past are let go.
                self.tracker.pictures = self.tracker.pictures.filter { $0.corner.at > self.along - 300 } + [picture]
            } lanes: { [weak self] map in
                self?.tracker.plan(with: map)
            }
            JunctionData.shared.read(active.path) { [weak self] part in
                guard let self else { return }
                var book = self.tracker.book ?? RoadBook()
                book.add(part)
                self.tracker.book = book
                self.roadRead()
            }
        }
        phase = .navigating
        locationManager.allowsBackgroundLocationUpdates = !isDemo
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: 0.2, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.updateGuidance() }
        }
        updateGuidance()
    }

    // MARK: Position

    /// The drawn-road and own-video demos move at a made-up speed; everything else is tracked from sensors.
    private var simulated: Bool { isDemo && replay == nil }

    /// A view tells how much of the picture it shows, to the left and the right of its middle, at one metre. The car's own screen
    /// decides, where there is one: that is where the driver looks.
    func shows(left: Double, right: Double, inCar: Bool) {
        let now = CACurrentMediaTime()
        if inCar { shownInCar = now } else if now - shownInCar < 1 { return }
        tracker.window = (left, right)
    }
    private var shownInCar = -Double.infinity
    var turnAhead: Int { tracker.turnAhead }
    /// The moment the picture on screen was taken. The camera hands over frames a little late, so this lags the
    /// clock, and sensor readings wait until the picture has caught up with them.
    private var now: Double {
        let camera = CameraService.shared
        if replay != nil { return camera.videoTime }
        return camera.isLive && !camera.isPlayingVideo ? camera.frameTime : CACurrentMediaTime()
    }
    private var turns: [(time: Double, rate: Double, dt: Double, pitch: Double, roll: Double)] = []

    /// Hands the tracker every motion reading up to the moment of the current picture.
    private func feedMotion() {
        let due = now
        while let m = turns.first, m.time <= due {
            tracker.add(yawRate: m.rate, dt: m.dt)
            tracker.add(pitch: m.pitch, roll: m.roll, at: m.time)
            turns.removeFirst()
        }
        if turns.count > 200 { turns.removeFirst(turns.count - 200) }
    }
    private var cameraHeight: Double { replay?.cameraHeight ?? calibration.height }

    private var pose: CameraPose {
        if simulated {
            let v = videoCalibration
            return CameraService.shared.isPlayingVideo
                ? CameraPose(height: v.height, pitch: v.pitchTrim * .pi / 180, yawOffset: v.yawOffset * .pi / 180)
                : CameraPose(height: 1.4, pitch: -0.05)
        }
        guard replay == nil else { return tracker.pose(height: cameraHeight) }
        return tracker.pose(height: cameraHeight, pitchTrim: calibration.pitchTrim * .pi / 180, yawOffset: calibration.yawOffset * .pi / 180)
    }

    /// Brings the position up to the present. Safe to call from several views.
    private func advance() {
        let clock = CACurrentMediaTime(), dt = min(0.5, max(0, clock - lastAdvance))
        lastAdvance = clock
        guard simulated else {
            if replay == nil { feedMotion() }
            if feed?.advance(to: now, into: &tracker) == true, let c = tracker.lastFix?.coordinate { reroute(from: c) }
            tracker.advance(to: now)
            along = tracker.along
            speed = tracker.speed
            return
        }
        guard phase == .navigating, let path = route?.path else { return }
        let bend = abs(Geo.wrap180(path.bearing(at: along + 25) - path.bearing(at: along)))
        let target = bend > 25 ? 6.0 : 15.0
        speed += max(-4 * dt, min(2.5 * dt, target - speed))
        along = min(path.length, along + speed * dt)
    }


    func renderState() -> RenderState? {
        advance()
        guard simulated else { return tracker.state(pose: pose) }
        guard phase == .navigating, let route else { return nil }
        return RenderState(car: route.path.smoothed(at: along), heading: route.path.bearing(at: along), along: along,
                           path: route.path, maneuver: maneuver, pose: pose, speed: speed,
                           line: demoLine(route.path))
    }

    private func demoLine(_ path: RoutePath) -> RoadLine {
        let car = path.smoothed(at: along), a = path.bearing(at: along) * .pi / 180
        let reach = stride(from: along, to: min(path.length, along + Double(RoadLine.count)), by: RoadLine.step).map { $0 }
        return RoadLine(points: reach.map { s in
            let o = Geo.offset(from: car, to: path.smoothed(at: s))
            return [o.east * cos(a) - o.north * sin(a), o.east * sin(a) + o.north * cos(a)]
        }, along: reach)
    }

    /// Each camera frame: read the road when the vision model is free.
    private func look(at frame: CVPixelBuffer) {
        guard phase == .navigating else { return }
        advance()
        let camera = CameraService.shared
        let fov = replay?.fieldOfView ?? (camera.isPlayingVideo ? videoCalibration.fieldOfView : camera.fieldOfView)
        guard fov > 0 else { return }
        let size = CGSize(width: CVPixelBufferGetWidth(frame), height: CVPixelBufferGetHeight(frame))
        let focal = GroundProjector.focal(fieldOfView: fov, buffer: size, view: size)
        if !simulated {
            DrivingWatcher.shared.watch(frame, mounting: tracker.mounting, focal: focal, speed: tracker.speed, hint: tracker.hint, time: now) { [weak self] view, mounting in
                guard let self, self.phase == .navigating, !self.simulated else { return }
                self.tracker.add(view, mounting: mounting)
                self.views += 1
                if self.views % 200 == 0 { NSLog("ARNav driving model: %d looks, last took %.0f ms", self.views, DrivingWatcher.shared.cost) }
            }
        }
        // Every frame, before it is drawn: this keeps the turn arrows where they stand.
        if !simulated { tracker.look(frame, focal: focal, pose: pose) }
        // Look along the whole route, to find where the road goes out of view.
        let path = simulated ? [] : tracker.state(pose: pose)?.points(wholeRoute: true) ?? []
        RoadWatcher.shared.watch(frame, pose: pose, focal: focal, facing: tracker.facing, straight: !simulated && tracker.isStraight,
                                 reach: tracker.pitchReach, path: path, corner: simulated ? [] : tracker.cornerChoices(),
                                 paint: !tracker.pictures.isEmpty, time: now) { [weak self] reading in
            guard let self, self.phase == .navigating, !self.simulated else { return }
            // A hand-set trim is part of the pose that was measured, so take it back out.
            var reading = reading
            let trim = self.replay == nil ? self.calibration.pitchTrim * .pi / 180 : 0
            reading.pitch = reading.pitch.map { $0 - trim }
            reading.carPitch = reading.carPitch.map { $0 - trim }
            reading.horizonPitch = reading.horizonPitch.map { $0 - trim }
            self.tracker.add(reading)
            if let paint = self.tracker.paintToLay() {
                JunctionData.shared.lay(paint) { [weak self] place in self?.tracker.add(place) }
            }
            self.readings += 1
            if self.readings % 50 == 0 { NSLog("ARNav vision: %d frames read, last took %.0f ms", self.readings, RoadWatcher.shared.cost) }
            if self.light != self.tracker.signalNow { self.light = self.tracker.signalNow }
            if self.advice != self.tracker.advice { self.advice = self.tracker.advice; self.announceLane() }
        }
    }

    private func announceLane() {
        guard let advice, advice.lanes != 0 else { return }
        speak(advice.text, key: "lane\(maneuver?.id ?? -1)\(advice.text)")
    }

    private func reroute(from c: CLLocationCoordinate2D) {
        guard let destination, CACurrentMediaTime() - lastReroute > 5 else { return }
        lastReroute = CACurrentMediaTime()
        load(from: c, to: destination, rerouting: true)
    }

    nonisolated func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        guard let fix = locations.last else { return }
        MainActor.assumeIsolated { accept(fix) }
    }

    nonisolated func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        NSLog("ARNav location error: %@", error.localizedDescription)
    }

    private func accept(_ fix: CLLocation) {
        guard fix.horizontalAccuracy >= 0, fix.horizontalAccuracy < 65 else { return }
        location = fix
        guard !isDemo else { return }
        let age = max(0, min(2, -fix.timestamp.timeIntervalSinceNow))
        if tracker.add(fix, age: age, at: CACurrentMediaTime()), phase == .navigating { reroute(from: fix.coordinate) }
    }

    // MARK: Guidance

    private func updateGuidance() {
        advance()
        guard phase == .navigating, let route else { return }
        if !simulated, tracker.isLost {
            // Nothing of the old route is true any more, and an old arrow must not stay up.
            if maneuver != nil { maneuver = nil }
            if message == nil { message = "Rerouting…" }
            return
        }
        if !simulated { JunctionData.shared.follow(along) }
        remainingDistance = max(0, route.path.length - along)
        remainingTime = route.expectedTime * remainingDistance / max(1, route.path.length)
        let due = Date().addingTimeInterval(remainingTime)
        if abs(due.timeIntervalSince(arrival)) > 45 { arrival = due }
        let next = route.nextManeuver(after: along)
        if next != maneuver { maneuver = next }
        distanceToManeuver = max(0, (next?.along ?? route.path.length) - along)

        if remainingDistance < 20 {
            voice.say("You have arrived")
            stop()
            phase = .arrived
            return
        }
        guard simulated || tracker.onRoute, let next else { return }
        let far = max(300, speed * 25), near = max(50, speed * 5)
        if distanceToManeuver < near {
            speak(next.instruction, key: "\(next.id)near")
        } else if distanceToManeuver < far {
            speak("In \(Format.spoken(distanceToManeuver)), \(next.instruction)", key: "\(next.id)far")
        }
    }

    private func speak(_ text: String, key: String) {
        if spoken.insert(key).inserted { voice.say(text) }
    }
}

/// Mount-specific values, tuned once from the iPhone.
struct Calibration: Codable, Equatable {
    var height = 1.3
    var pitchTrim = 0.0
    var yawOffset = 0.0
    /// Horizontal degrees; only used for test videos, since the live camera reports its own.
    var fieldOfView = 70.0

    static func load(_ key: String) -> Calibration {
        UserDefaults.standard.data(forKey: key)
            .flatMap { try? JSONDecoder().decode(Calibration.self, from: $0) } ?? .init()
    }

    func save(_ key: String) { UserDefaults.standard.set(try? JSONEncoder().encode(self), forKey: key) }
}

enum Format {
    private static let short: MKDistanceFormatter = { let f = MKDistanceFormatter(); f.unitStyle = .abbreviated; return f }()
    private static let long: MKDistanceFormatter = { let f = MKDistanceFormatter(); f.unitStyle = .full; return f }()
    static func distance(_ m: Double) -> String { short.string(fromDistance: m) }
    static func spoken(_ m: Double) -> String { long.string(fromDistance: m) }

    static func measurement(_ m: Double) -> Measurement<UnitLength> {
        let metres = Measurement(value: m, unit: UnitLength.meters)
        if Locale.current.measurementSystem == .metric { return m < 1000 ? metres : metres.converted(to: .kilometers) }
        return m < 160 ? metres.converted(to: .feet) : metres.converted(to: .miles)
    }
}
