import CarPlay
import Combine

@MainActor
final class CarPlaySceneDelegate: UIResponder, CPTemplateApplicationSceneDelegate, CPMapTemplateDelegate, CPSearchTemplateDelegate {
    private let engine = NavigationEngine.shared
    private var interface: CPInterfaceController?
    private var mapTemplate: CPMapTemplate?
    private var session: CPNavigationSession?
    private var trip: CPTrip?
    private var current: CPManeuver?
    private var sinks: Set<AnyCancellable> = []
    private var searchTask: Task<Void, Never>?
    private let guidance = GuidanceView()

    func templateApplicationScene(_ scene: CPTemplateApplicationScene,
                                  didConnect interfaceController: CPInterfaceController, to window: CPWindow) {
        interface = interfaceController
        let controller = UIViewController()
        controller.view = guidance
        window.rootViewController = controller

        let template = CPMapTemplate()
        template.mapDelegate = self
        template.automaticallyHidesNavigationBar = true
        mapTemplate = template
        interfaceController.setRootTemplate(template, animated: false, completion: nil)
        updateButtons()
        engine.activate()

        engine.$phase.removeDuplicates().receive(on: DispatchQueue.main)
            .sink { [weak self] in self?.phaseChanged($0) }.store(in: &sinks)
        engine.$maneuver.receive(on: DispatchQueue.main)
            .sink { [weak self] in self?.show($0) }.store(in: &sinks)
        engine.$remainingDistance.throttle(for: 1, scheduler: DispatchQueue.main, latest: true)
            .sink { [weak self] _ in self?.updateEstimates() }.store(in: &sinks)
    }

    func templateApplicationScene(_ scene: CPTemplateApplicationScene,
                                  didDisconnect interfaceController: CPInterfaceController, from window: CPWindow) {
        sinks = []
        session = nil
        trip = nil
        current = nil
        mapTemplate = nil
        interface = nil
        window.rootViewController = nil
    }

    // MARK: Buttons

    private func updateButtons() {
        guard let mapTemplate else { return }
        let active = engine.phase == .navigating || engine.phase == .routing
        if active {
            mapTemplate.leadingNavigationBarButtons = [CPBarButton(title: "End") { [weak self] _ in self?.engine.stop() }]
            mapTemplate.trailingNavigationBarButtons = []
        } else {
            mapTemplate.leadingNavigationBarButtons = [CPBarButton(title: "Places") { [weak self] _ in self?.showPlaces() }]
            mapTemplate.trailingNavigationBarButtons = [CPBarButton(title: "Search") { [weak self] _ in self?.showSearch() }]
        }
        mapTemplate.mapButtons = [
            button(guidance.prefersMap ? "camera.viewfinder" : "map") { [weak self] in self?.guidance.prefersMap.toggle() },
            button(engine.muted ? "speaker.slash.fill" : "speaker.wave.2.fill") { [weak self] in self?.engine.muted.toggle() },
        ]
    }

    private func button(_ symbol: String, action: @escaping () -> Void) -> CPMapButton {
        let b = CPMapButton { [weak self] _ in action(); self?.updateButtons() }
        b.image = UIImage(systemName: symbol)
        return b
    }

    // MARK: Destinations

    private func item(_ d: Destination) -> CPListItem {
        let item = CPListItem(text: d.name, detailText: d.detail)
        item.handler = { [weak self] _, done in self?.go(to: d); done() }
        return item
    }

    private func go(to destination: Destination) {
        interface?.popToRootTemplate(animated: true, completion: nil)
        engine.navigate(to: destination)
    }

    private func showPlaces() {
        func demo(_ title: String, _ detail: String, start: @escaping () -> Void) -> CPListItem {
            let i = CPListItem(text: title, detailText: detail)
            i.handler = { [weak self] _, done in
                self?.interface?.popToRootTemplate(animated: true, completion: nil)
                start()
                done()
            }
            return i
        }
        var tests = [demo("Demo drive", "Sample route on a drawn road") { [engine] in engine.startDemo() }]
        tests = Recording.bundled.map { r in
            demo(r.title, "Real road video with its own GPS") { [engine] in engine.startReplay(r) }
        } + tests
        if CameraService.hasTestVideo { tests.append(demo("Demo drive with video", "Sample route over your test clip") { [engine] in engine.startDemo(video: true) }) }
        let nearby = ["Gas", "EV charging", "Parking", "Coffee", "Food"].map { name in
            let i = CPListItem(text: name, detailText: nil)
            i.accessoryType = .disclosureIndicator
            i.handler = { [weak self] _, done in
                Task { @MainActor in
                    guard let self else { done(); return }
                    let results = await self.engine.search(name)
                    let list = CPListTemplate(title: name, sections: [CPListSection(items: results.map(self.item))])
                    list.emptyViewTitleVariants = ["Nothing found"]
                    self.interface?.pushTemplate(list, animated: true, completion: nil)
                    done()
                }
            }
            return i
        }
        let list = CPListTemplate(title: "Places", sections: [
            CPListSection(items: engine.recents.map(item), header: "Recent", sectionIndexTitle: nil),
            CPListSection(items: nearby, header: "Nearby", sectionIndexTitle: nil),
            CPListSection(items: tests, header: "Test", sectionIndexTitle: nil),
        ])
        interface?.pushTemplate(list, animated: true, completion: nil)
    }

    private func showSearch() {
        let search = CPSearchTemplate()
        search.delegate = self
        interface?.pushTemplate(search, animated: true, completion: nil)
    }

    func searchTemplate(_ template: CPSearchTemplate, updatedSearchText text: String,
                        completionHandler: @escaping ([CPListItem]) -> Void) {
        searchTask?.cancel()
        searchTask = Task {
            try? await Task.sleep(for: .milliseconds(300))
            guard !Task.isCancelled else { completionHandler([]); return }
            let found = await engine.search(text)
            completionHandler(found.map { d in
                let i = CPListItem(text: d.name, detailText: d.detail)
                i.userInfo = d
                return i
            })
        }
    }

    func searchTemplate(_ template: CPSearchTemplate, selectedResult item: CPListItem, completionHandler: @escaping () -> Void) {
        if let d = item.userInfo as? Destination { go(to: d) }
        completionHandler()
    }

    // MARK: Guidance panel

    private func phaseChanged(_ phase: NavigationEngine.Phase) {
        updateButtons()
        switch phase {
        case .navigating:
            guard session == nil, let mapTemplate, let destination = engine.destination else { return }
            let choice = CPRouteChoice(summaryVariants: [destination.name], additionalInformationVariants: [],
                                       selectionSummaryVariants: [])
            let trip = CPTrip(origin: .forCurrentLocation(), destination: destination.mapItem, routeChoices: [choice])
            self.trip = trip
            session = mapTemplate.startNavigationSession(for: trip)
            show(engine.maneuver)
        case .arrived:
            session?.finishTrip()
            clearSession()
        case .idle:
            session?.cancelTrip()
            clearSession()
        case .routing:
            session?.cancelTrip()
            clearSession()
        }
    }

    private func clearSession() {
        session = nil
        trip = nil
        current = nil
    }

    private func show(_ maneuver: Maneuver?) {
        guard let session else { return }
        guard let maneuver else { session.upcomingManeuvers = []; current = nil; return }
        let m = CPManeuver()
        m.instructionVariants = [maneuver.instruction, maneuver.signText]
        let sign = UIImage(systemName: maneuver.sign.name, withConfiguration: UIImage.SymbolConfiguration(pointSize: 40, weight: .bold))?
            .withTintColor(.white, renderingMode: .alwaysOriginal)
        m.symbolImage = maneuver.sign.mirrored ? sign.map { image in
            UIGraphicsImageRenderer(size: image.size).image { c in
                c.cgContext.translateBy(x: image.size.width, y: 0)
                c.cgContext.scaleBy(x: -1, y: 1)
                image.draw(at: .zero)
            }
        } : sign
        current = m
        session.upcomingManeuvers = [m]
        updateEstimates()
    }

    private func updateEstimates() {
        guard let session, let trip, let mapTemplate, engine.phase == .navigating else { return }
        let share = engine.remainingDistance > 0 ? engine.distanceToManeuver / engine.remainingDistance : 0
        if let current {
            session.updateEstimates(CPTravelEstimates(distanceRemaining: Format.measurement(engine.distanceToManeuver),
                                                      timeRemaining: engine.remainingTime * share), for: current)
        }
        mapTemplate.updateEstimates(CPTravelEstimates(distanceRemaining: Format.measurement(engine.remainingDistance),
                                                      timeRemaining: engine.remainingTime), for: trip)
    }

    func mapTemplateDidCancelNavigation(_ mapTemplate: CPMapTemplate) { engine.stop() }
}
