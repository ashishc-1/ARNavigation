import Combine
import MapKit
import UIKit

/// Conventional 3D map that follows the car; shown whenever the AR picture is unavailable.
final class RouteMapView: UIView, MKMapViewDelegate {
    private let map = MKMapView()
    private let car = MKPointAnnotation()
    private var routeSink: AnyCancellable?
    private var timer: Timer?

    override init(frame: CGRect) {
        super.init(frame: frame)
        map.delegate = self
        map.autoresizingMask = [.flexibleWidth, .flexibleHeight]
        map.frame = bounds
        map.isUserInteractionEnabled = false
        addSubview(map)
        routeSink = NavigationEngine.shared.$route.receive(on: DispatchQueue.main).sink { [weak self] route in
            guard let self else { return }
            map.removeOverlays(map.overlays)
            if let coords = route?.path.coordinates { map.addOverlay(MKPolyline(coordinates: coords, count: coords.count)) }
        }
    }

    required init?(coder: NSCoder) { fatalError() }

    override func didMoveToWindow() {
        super.didMoveToWindow()
        timer?.invalidate()
        guard window != nil else { return }
        timer = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.follow() }
        }
    }

    private func follow() {
        guard !isHidden, let state = NavigationEngine.shared.renderState() else { return }
        if map.annotations.isEmpty { map.addAnnotation(car) }
        car.coordinate = state.car
        map.camera = MKMapCamera(lookingAtCenter: state.car, fromDistance: 550, pitch: 55, heading: state.heading)
    }

    func mapView(_ mapView: MKMapView, rendererFor overlay: MKOverlay) -> MKOverlayRenderer {
        let r = MKPolylineRenderer(overlay: overlay)
        r.strokeColor = .systemBlue
        r.lineWidth = 9
        return r
    }

    func mapView(_ mapView: MKMapView, viewFor annotation: MKAnnotation) -> MKAnnotationView? {
        let v = MKAnnotationView(annotation: annotation, reuseIdentifier: "car")
        v.image = UIImage(systemName: "location.north.circle.fill",
                          withConfiguration: UIImage.SymbolConfiguration(pointSize: 34, weight: .bold))?
            .withTintColor(.systemBlue, renderingMode: .alwaysOriginal)
        return v
    }
}

/// AR when there is a live picture and the user wants it, otherwise the map.
final class GuidanceView: UIView {
    let scene = ARSceneView()
    private let map = RouteMapView()
    var prefersMap = false

    override init(frame: CGRect) {
        super.init(frame: frame)
        for v in [map, scene] as [UIView] {
            v.frame = bounds
            v.autoresizingMask = [.flexibleWidth, .flexibleHeight]
            addSubview(v)
        }
        scene.onAvailability = { [weak self] live in
            guard let self else { return }
            let showAR = live && !prefersMap
            scene.isHidden = !showAR
            map.isHidden = showAR
        }
    }

    required init?(coder: NSCoder) { fatalError() }
}
