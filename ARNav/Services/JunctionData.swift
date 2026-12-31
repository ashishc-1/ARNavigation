import CoreGraphics
import CoreLocation
import CryptoKit
import ImageIO
import UIKit

/// Learns about the junctions of a route before the car gets there: a small picture from above of every turn, and the
/// lanes of the roads around it. Also lays the paint the camera sees on those pictures.
/// Whoever serves them learns which junctions the car is heading for, so it can be switched off.
@MainActor
final class JunctionData {
    static let shared = JunctionData()
    nonisolated static let setting = "junctionData"
    static var isOn: Bool { UserDefaults.standard.object(forKey: setting) as? Bool ?? true }

    /// The US government's aerial pictures (USDA and USGS, The National Map). They are in the public domain, so an app
    /// may analyse them. Apple's satellite pictures may only be shown, not read.
    private static let pictures = ["USGSNAIPImagery", "USGSNAIPPlus"].map { "https://imagery.nationalmap.gov/arcgis/rest/services/\($0)/ImageServer/exportImage" }
    /// Seconds to wait before asking again. The servers are often too busy to answer the first time.
    nonisolated private static let pauses = [0.0, 4, 15, 45, 120]
    /// OpenStreetMap, © OpenStreetMap contributors, under the Open Database Licence. These public servers are for light use.
    private static let maps = ["https://overpass-api.de/api/interpreter", "https://overpass.kumi.systems/api/interpreter"]
    /// Wide enough to find the car on it well before the turn.
    nonisolated private static let half = 150.0, pixels = 1000
    private let queue = DispatchQueue(label: "arnav.pictures", qos: .userInitiated)
    /// The service can take half a minute for one picture.
    private let session: URLSession = {
        let c = URLSessionConfiguration.ephemeral
        c.timeoutIntervalForRequest = 60
        c.httpMaximumConnectionsPerHost = 4
        return URLSession(configuration: c)
    }()
    private var tasks: [Task<Void, Never>] = []

    /// Loads everything about these corners of a route, the nearest first. What does not come changes nothing: the way is
    /// then planned with the route and the camera alone, as before.
    func load(_ corners: [RouteCorner], on path: RoutePath, picture: @escaping @MainActor (RoadPicture) -> Void, lanes: @escaping @MainActor (LaneMap) -> Void) {
        stop()
        guard Self.isOn, !corners.isEmpty else { return }
        let session = session
        waiting = corners.map { corner in (corner.at, {
            guard let query = Self.query(corner.exitPoint) else { return nil }
            return Task {
                let asks = Self.pictures.map { URLRequest(url: URL(string: $0 + "?" + query)!) }
                guard let data = await Self.kept(asks, name: query, on: session, for: 365, check: { Self.image($0) != nil }) else { return }
                let made = await Task.detached(priority: .utility) { Self.image(data).flatMap { RoadPicture($0, half: Self.half, corner: corner) } }.value
                if let made, !Task.isCancelled { picture(made) }
            }
        }) }
        tasks.append(Task {
            var all: LaneMap?
            for i in stride(from: 0, to: corners.count, by: 8) {
                let question = Self.question(corners[i..<min(i + 8, corners.count)], path)
                guard let data = await Self.kept(Self.asks(question), name: question, on: session, for: 30, check: { LaneMap(json: $0) != nil }),
                      let more = await Task.detached(priority: .utility, operation: { LaneMap(json: data) }).value, !Task.isCancelled else { continue }
                let map = all.map { $0.joined(more) } ?? more
                all = map
                lanes(map)
            }
        })
    }

    // MARK: The road in between

    /// Metres of road read at a time, and how far ahead of the car.
    nonisolated private static let stretch = 480, reach = 2500.0
    /// Pictures of turns take some memory, so each is made only when its turn is not far any more.
    private var waiting: [(at: Double, start: () -> Task<Void, Never>?)] = []
    nonisolated private static let near = 1500.0
    private var road: (path: RoutePath, next: Int, done: @MainActor (LaneBook) -> Void)?

    /// Reads the lanes along the whole route from photos, stretch by stretch as the car comes near. `done` gets each of them.
    func read(_ path: RoutePath, done: @escaping @MainActor (LaneBook) -> Void) {
        road = Self.isOn ? (path, 0, done) : nil
        follow(0)
    }

    /// Loads what has come into reach.
    func follow(_ along: Double) {
        while let w = waiting.first, w.at < along + Self.near { waiting.removeFirst(); if let t = w.start() { tasks.append(t) } }
        while let r = road, Double(r.next) < min(r.path.length - 20, along + Self.reach) {
            road?.next += Self.stretch
            tasks.append(Task { await read(r.path, from: r.next, done: r.done) })
        }
    }

    private func read(_ path: RoutePath, from a: Int, done: @MainActor (LaneBook) -> Void) async {
        let b = min(a + Self.stretch, Int(path.length)), first = max(0, a - 60), last = min(Int(path.length), b + 60), session = session
        let wanted = Self.covering(path, from: first, to: last)
        let question = Self.question(stride(from: Double(first), through: Double(last), by: 60).map { path.coordinate(at: $0) }), asks = Self.asks(question)
        async let answer = Self.kept(asks, name: question, on: session, for: 30, check: { LaneMap(json: $0) != nil })
        var photos = AerialPhotos()
        await withTaskGroup(of: AerialPhotos.Tile?.self) { group in
            for m in wanted {
                guard let query = Self.query(m, half: 150, pixels: 1000) else { continue }
                let asks = Self.pictures.map { URLRequest(url: URL(string: $0 + "?" + query)!) }
                group.addTask {
                    guard let data = await Self.kept(asks, name: query, on: session, for: 365, check: { Self.image($0) != nil }), let image = Self.image(data) else { return nil }
                    return AerialPhotos.Tile(image, middle: m, half: 150)
                }
            }
            for await tile in group { if let tile { photos.tiles.append(tile) } }
        }
        let all = photos
        func book(_ map: LaneMap?) async -> LaneBook? {
            await Task.detached(priority: .utility) { LaneBook(path, from: first, to: last, photos: all, map: map)?.only(a, b) }.value
        }
        // The photos alone already tell most of it. What the map adds may come a good while later.
        if let plain = await book(nil), !Task.isCancelled { done(plain) }
        if let map = await answer.flatMap({ LaneMap(json: $0) }), !Task.isCancelled, let better = await book(map), !Task.isCancelled { done(better) }
    }

    func stop() { tasks.forEach { $0.cancel() }; tasks = []; road = nil; waiting = [] }

    /// Deletes everything kept on the phone.
    static func forget() { try? FileManager.default.removeItem(at: folder) }

    func lay(_ paint: (place: PicturePlace, spots: [PicturePlace.Spot]), done: @escaping @MainActor (PicturePlace) -> Void) {
        queue.async {
            var place = paint.place
            place.add(paint.spots)
            let found = place
            DispatchQueue.main.async { done(found) }
        }
    }

    // MARK: What is asked for

    /// Middles of squares 300 metres wide that show every metre of a stretch well away from their edges. They lie on one fixed grid,
    /// so another route over the same road, as after a missed turn, finds their pictures on the phone.
    static func covering(_ path: RoutePath, from first: Int, to last: Int) -> [CLLocationCoordinate2D] {
        var middles: [CLLocationCoordinate2D] = []
        for s in stride(from: Double(first), through: Double(last), by: 5) {
            let c = path.coordinate(at: s)
            guard !middles.contains(where: { let o = Geo.offset(from: $0, to: c); return max(abs(o.east), abs(o.north)) < 118 }) else { continue }
            middles.append(onGrid(c))
        }
        return middles
    }

    /// The nearest place on a grid of 220 metres.
    static func onGrid(_ c: CLLocationCoordinate2D) -> CLLocationCoordinate2D {
        let high = 220.0 / 111_195, latitude = (c.latitude / high).rounded() * high, wide = high / cos(latitude * .pi / 180)
        return .init(latitude: latitude, longitude: (c.longitude / wide).rounded() * wide)
    }

    private static func asks(_ question: String) -> [URLRequest] {
        maps.map { host in
            var ask = URLRequest(url: URL(string: host)!)
            ask.httpMethod = "POST"
            ask.setValue("application/x-www-form-urlencoded", forHTTPHeaderField: "Content-Type")
            ask.httpBody = Data(("data=" + (question.addingPercentEncoding(withAllowedCharacters: .alphanumerics) ?? "")).utf8)
            return ask
        }
    }

    /// Only the box, the size and the format. Nil outside the mainland US, which these pictures cover.
    private static func query(_ c: CLLocationCoordinate2D, half: Double = JunctionData.half, pixels: Int = JunctionData.pixels) -> String? {
        guard (24.5...49.5).contains(c.latitude), (-125 ... -66.5).contains(c.longitude) else { return nil }
        let r = 6_378_137.0, x = r * c.longitude * .pi / 180, y = r * log(tan(.pi / 4 + c.latitude * .pi / 360)), h = half / cos(c.latitude * .pi / 180)
        return ["bbox": String(format: "%.2f,%.2f,%.2f,%.2f", x - h, y - h, x + h, y + h), "bboxSR": "3857", "imageSR": "3857",
                           "size": "\(pixels),\(pixels)", "format": "jpg", "bandIds": "0,1,2", "compressionQuality": "90",
                           "interpolation": "RSP_BilinearInterpolation", "f": "image"].map { "\($0.key)=\($0.value)" }.sorted().joined(separator: "&")
    }

    /// The roads with their tags at places along the way.
    static func question(_ places: [CLLocationCoordinate2D]) -> String {
        "[out:json][timeout:25];(" + places.map { String(format: "way(around:20,%.5f,%.5f)", $0.latitude, $0.longitude) + roads + ";" }.joined() + ");out tags geom;"
    }
    private static let roads = "[highway~\"^(motorway|trunk|primary|secondary|tertiary|unclassified|residential|service|living_street)(_link)?$\"]"

    /// Roads with their tags around the corners, and around the road leading up to each.
    static func question(_ corners: ArraySlice<RouteCorner>, _ path: RoutePath) -> String {
        func around(_ r: Int, _ c: CLLocationCoordinate2D) -> String { String(format: "way(around:%d,%.5f,%.5f)", r, c.latitude, c.longitude) + roads + ";" }
        return "[out:json][timeout:25];(" + corners.map { c in
            around(60, c.exitPoint) + stride(from: 60.0, through: 360, by: 60).filter { c.start - $0 > 0 }.map { around(20, path.coordinate(at: c.start - $0)) }.joined()
        }.joined() + ");out tags geom;"
    }

    // MARK: Kept on the phone, so a road driven before needs no network

    nonisolated private static var folder: URL { FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask)[0].appendingPathComponent("junctions") }

    /// What was asked for as `name`, from the phone if it is there and not older than `days`, or else from the first of
    /// several servers that gives a proper answer.
    nonisolated private static func kept(_ asks: [URLRequest], name: String, on session: URLSession, for days: Double, check: @escaping @Sendable (Data) -> Bool) async -> Data? {
        let file = folder.appendingPathComponent(SHA256.hash(data: Data(name.utf8)).prefix(16).map { String(format: "%02x", $0) }.joined())
        if let made = (try? file.resourceValues(forKeys: [.contentModificationDateKey]))?.contentModificationDate, Date().timeIntervalSince(made) < days * 86400,
           let data = try? Data(contentsOf: file), check(data) { return data }
        for pause in pauses {
            try? await Task.sleep(for: .seconds(pause))
            for ask in asks {
                guard !Task.isCancelled else { return nil }
                guard let (data, answer) = try? await session.data(for: ask), (answer as? HTTPURLResponse)?.statusCode == 200, check(data) else { continue }
                try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
                try? data.write(to: file, options: .atomic)
                return data
            }
        }
        return nil
    }

    nonisolated private static func image(_ data: Data) -> CGImage? {
        guard let source = CGImageSourceCreateWithData(data as CFData, nil), let image = CGImageSourceCreateImageAtIndex(source, 0, nil), image.width > 200 else { return nil }
        return image
    }
}
