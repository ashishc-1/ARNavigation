import CoreLocation

/// A recorded drive that stands in for the phone's sensors: raw GPS fixes and motion, plus camera video.
/// It holds no route, no lane data and nothing about where the car goes next; the app has to work that out
/// frame by frame, exactly as it does live.
struct Recording: Decodable {
    let title: String
    let fieldOfView, cameraHeight, duration: Double
    /// Where the trip was started from and is heading to, as [latitude, longitude].
    let origin: [Double]?
    let destination: [Double]
    /// [time, latitude, longitude, speed, course]
    let gps: [[Double]]
    /// [time, turn rate, pitch, roll]
    let motion: [[Double]]
    /// The way as the map would give it, for a drive Apple would not route the same way. Otherwise it is asked for.
    let route: [Leg]?
    struct Leg: Decodable { let points: [[Double]], instruction: String }
    private(set) var name = ""

    private enum CodingKeys: CodingKey { case title, fieldOfView, cameraHeight, duration, origin, destination, gps, motion, route }

    /// Drives from comma2k19, MIT licence (see comma2k19-LICENSE.txt).
    static let bundled: [Recording] = ["drive-u-turn", "drive-lane-change", "drive-left-turns", "drive-right-turn"].compactMap { name in
        guard let url = Bundle.main.url(forResource: name, withExtension: "json"), let data = try? Data(contentsOf: url),
              var r = try? JSONDecoder().decode(Recording.self, from: data),
              r.gps.allSatisfy({ $0.count == 5 }), r.motion.allSatisfy({ $0.count == 4 }), !r.gps.isEmpty, r.destination.count == 2 else { return nil }
        r.name = name
        return r
    }

    var videoURL: URL? { Bundle.main.url(forResource: name, withExtension: "mov") }
    var start: CLLocationCoordinate2D {
        origin.map { .init(latitude: $0[0], longitude: $0[1]) } ?? .init(latitude: gps[0][1], longitude: gps[0][2])
    }
    var ownRoute: ActiveRoute? {
        guard let route else { return nil }
        return ActiveRoute(steps: route.map { ($0.points.map { .init(latitude: $0[0], longitude: $0[1]) }, $0.instruction) }, expectedTime: duration, cornerRadius: 9)
    }
    var end: CLLocationCoordinate2D { .init(latitude: destination[0], longitude: destination[1]) }
}

/// Hands out a recording's readings only once their moment has come.
struct RecordingFeed {
    let recording: Recording
    private var nextFix = 0
    private var nextMotion = 0
    private var lastMotion: Double?

    init(_ recording: Recording) { self.recording = recording }

    /// Returns true when a fix shows the car has left the route.
    mutating func advance(to time: Double, into tracker: inout GuidanceTracker) -> Bool {
        while nextMotion < recording.motion.count, recording.motion[nextMotion][0] <= time {
            let m = recording.motion[nextMotion]
            tracker.add(yawRate: m[1], dt: min(0.1, max(0, m[0] - (lastMotion ?? m[0]))))
            tracker.add(pitch: m[2], roll: m[3], at: m[0])
            lastMotion = m[0]
            nextMotion += 1
        }
        var strayed = false
        while nextFix < recording.gps.count, recording.gps[nextFix][0] <= time {
            let g = recording.gps[nextFix]
            let fix = CLLocation(coordinate: .init(latitude: g[1], longitude: g[2]), altitude: 0, horizontalAccuracy: 5,
                                 verticalAccuracy: -1, course: g[4], speed: g[3], timestamp: Date())
            if tracker.add(fix, age: 0, at: g[0]) { strayed = true }
            nextFix += 1
        }
        return strayed
    }
}
