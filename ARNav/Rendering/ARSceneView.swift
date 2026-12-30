import AVFoundation
import CarPlay
import MetalKit
import UIKit

/// Live road image (or the demo road) with route guidance drawn onto it.
final class ARSceneView: UIView, MTKViewDelegate {
    private let backdrop = DrawnRoadView()
    private let road = MTKView(frame: .zero, device: RoadWatcher.device)
    private static let renderer = RoadWatcher.device.flatMap(RoadRenderer.init)
    private let notice = UILabel()
    private let overhead = OverheadView()
    private var link: CADisplayLink?

    /// Called every frame: true while there is a live picture to draw on.
    var onAvailability: ((Bool) -> Void)?

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = .black
        backdrop.contentMode = .redraw
        addSubview(backdrop)
        road.isOpaque = false
        road.backgroundColor = .clear
        road.clearColor = MTLClearColorMake(0, 0, 0, 0)
        road.colorPixelFormat = .bgra8Unorm
        road.depthStencilPixelFormat = .depth32Float
        road.sampleCount = RoadRenderer.samples
        road.isPaused = true
        road.enableSetNeedsDisplay = false
        road.isUserInteractionEnabled = false
        road.delegate = self
        addSubview(road)
        notice.textColor = .white
        notice.font = .systemFont(ofSize: 15, weight: .medium)
        notice.textAlignment = .center
        notice.numberOfLines = 0
        addSubview(notice)
        addSubview(overhead)
    }

    required init?(coder: NSCoder) { fatalError() }

    override func layoutSubviews() {
        super.layoutSubviews()
        backdrop.frame = bounds
        road.frame = bounds
        notice.frame = bounds.insetBy(dx: 40, dy: 20)
    }

    override func didMoveToWindow() {
        super.didMoveToWindow()
        link?.invalidate()
        link = nil
        guard window != nil else { return }
        let l = CADisplayLink(target: WeakTarget(self), selector: #selector(WeakTarget.tick))
        l.preferredFrameRateRange = .init(minimum: 30, maximum: 60, preferred: 60)
        l.add(to: .main, forMode: .common)
        link = l
    }

    fileprivate func tick() {
        let engine = NavigationEngine.shared, camera = CameraService.shared
        let drawnRoad = engine.isDemo && !camera.isPlayingVideo
        let live = drawnRoad || camera.isLive
        onAvailability?(live)
        notice.isHidden = live
        notice.text = camera.problem ?? "Starting camera…"
        backdrop.isHidden = !drawnRoad
        road.isHidden = !live
        if engine.route == nil { overhead.take(nil, route: nil) }
        overhead.refresh(in: overheadArea, safe: window?.safeAreaInsets ?? .zero)
        guard live, !isHidden, bounds.width > 0 else { return }
        // One drawing per camera frame, picture and line together. Drawing the line on its own clock made it
        // swim against the road.
        let clock = CACurrentMediaTime()
        guard drawnRoad ? clock - drawnAt > 0.03 : camera.frameNumber != drawnFrame || clock - drawnAt > 0.25 else { return }
        drawnFrame = camera.frameNumber
        drawnAt = clock
        picture = drawnRoad ? nil : camera.frame
        let state = engine.renderState()
        overhead.take(state, route: engine.route)
        scene = state.flatMap { state in
            let fov = engine.replay?.fieldOfView
                ?? (camera.isPlayingVideo ? engine.videoCalibration.fieldOfView : camera.fieldOfView)
            let focal = drawnRoad
                ? Double(bounds.width) / 2 / tan(32 * .pi / 180)
                : GroundProjector.focal(fieldOfView: fov, buffer: camera.bufferSize, view: bounds.size)
            let inCar = traitCollection.userInterfaceIdiom == .carPlay
            let free = OverheadView.free(in: overheadArea, view: bounds, safe: window?.safeAreaInsets ?? .zero, turn: engine.turnAhead, carPlay: inCar)
            engine.shows(left: Double(bounds.midX - free.lowerBound) / focal, right: Double(free.upperBound - bounds.midX) / focal, inCar: inCar)
            return RoadScene(state: state, projector: GroundProjector(viewSize: bounds.size, focal: focal, pose: state.pose))
        }
        backdrop.scene = drawnRoad ? scene : nil
        cars = drawnRoad ? nil : RoadWatcher.shared.freshCars
        road.draw()
    }

    /// The part of the view that belongs to the panel with the view from above.
    private var overheadArea: CGRect {
        guard traitCollection.userInterfaceIdiom == .carPlay else { return bounds }
        return ((window as? CPWindow)?.mapButtonSafeAreaLayoutGuide ?? safeAreaLayoutGuide).layoutFrame
    }

    private var scene: RoadScene?
    private var cars: MTLTexture?
    private var picture: CVPixelBuffer?
    private var drawnFrame = -1, drawnAt = 0.0

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        guard let pass = view.currentRenderPassDescriptor, let drawable = view.currentDrawable else { return }
        let buffer = CameraService.shared.bufferSize
        // Share of the camera image left visible after filling the view.
        let scale = buffer.width > 0 ? max(bounds.width / buffer.width, bounds.height / buffer.height) : 1
        let cover = buffer.width > 0 ? CGSize(width: bounds.width / scale / buffer.width, height: bounds.height / scale / buffer.height)
            : CGSize(width: 1, height: 1)
        Self.renderer?.draw(scene, frame: picture, cars: cars, cover: cover, time: CACurrentMediaTime(), pass: pass) { $0.present(drawable) }
    }
}

private final class WeakTarget: NSObject {
    weak var view: ARSceneView?
    init(_ v: ARSceneView) { view = v }
    @objc func tick(_ link: CADisplayLink) {
        guard let view else { link.invalidate(); return }
        MainActor.assumeIsolated { view.tick() }
    }
}

/// Plain road for the demo that runs without any video.
final class DrawnRoadView: UIView {
    var scene: RoadScene? { didSet { if scene != nil { setNeedsDisplay() } } }

    private func strip(_ points: [LinePoint], _ from: Double, _ to: Double, _ p: GroundProjector) -> UIBezierPath? {
        var left: [CGPoint] = [], right: [CGPoint] = []
        for s in points {
            guard let l = p.project(right: s.x + s.nx * from, forward: s.y + s.ny * from),
                  let r = p.project(right: s.x + s.nx * to, forward: s.y + s.ny * to) else {
                if left.isEmpty { continue } else { break }
            }
            left.append(l); right.append(r)
        }
        guard left.count > 1 else { return nil }
        let shape = UIBezierPath()
        shape.move(to: left[0])
        (left.dropFirst() + right.reversed()).forEach { shape.addLine(to: $0) }
        shape.close()
        return shape
    }

    override func draw(_ rect: CGRect) {
        guard let scene, let ctx = UIGraphicsGetCurrentContext() else { return }
        let p = scene.projector, horizon = Double(bounds.midY) + p.focal * tan(p.pose.pitch)
        UIColor(red: 0.07, green: 0.09, blue: 0.13, alpha: 1).setFill()
        ctx.fill(CGRect(x: 0, y: 0, width: bounds.width, height: horizon))
        UIColor(red: 0.11, green: 0.13, blue: 0.16, alpha: 1).setFill()
        ctx.fill(CGRect(x: 0, y: horizon, width: bounds.width, height: bounds.height - horizon))
        UIColor(white: 0.20, alpha: 1).setFill()
        strip(scene.path, -5.4, 1.8, p)?.fill()
        UIColor(white: 0.75, alpha: 1).setFill()
        strip(scene.path, 1.6, 1.75, p)?.fill()
        strip(scene.path, -5.35, -5.2, p)?.fill()
        var dash: [LinePoint] = []
        for s in scene.path {
            if s.s.truncatingRemainder(dividingBy: 12) < 5 { dash.append(s); continue }
            strip(dash, -1.87, -1.73, p)?.fill()
            dash = []
        }
        strip(dash, -1.87, -1.73, p)?.fill()
    }
}
