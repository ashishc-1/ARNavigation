import PhotosUI
import SwiftUI

@main
struct ARNavApp: App {
    var body: some Scene {
        WindowGroup {
            ContentView()
                .onAppear {
                    UIApplication.shared.isIdleTimerDisabled = true
                    NavigationEngine.shared.activate()
                }
        }
    }
}

struct SceneRepresentable: UIViewRepresentable {
    func makeUIView(context: Context) -> ARSceneView { ARSceneView() }
    func updateUIView(_ view: ARSceneView, context: Context) {}
}

struct ContentView: View {
    @ObservedObject private var engine = NavigationEngine.shared
    @State private var query = ""
    @State private var results: [Destination] = []
    @State private var calibrating = false
    @State private var pickingVideo = false
    @State private var pickedVideo: PhotosPickerItem?
    @State private var importing = false
    @State private var importError: String?
    @ObservedObject private var driving = DrivingWatcher.shared
    @AppStorage("showSpeed") private var showSpeed = false
    @AppStorage(OverheadView.setting) private var showOverhead = true
    @AppStorage(JunctionData.setting) private var junctionData = true
    @ObservedObject private var overhead = OverheadView.Place.shared
    @Environment(\.verticalSizeClass) private var height

    private var busy: Bool { engine.phase == .navigating || engine.phase == .routing }

    var body: some View {
        ZStack {
            SceneRepresentable().ignoresSafeArea()
            VStack(spacing: 10) {
                if busy { banner } else { searchPanel }
                Spacer()
                if calibrating && engine.canAlign { CalibrationPanel(calibration: engine.isDemo ? $engine.videoCalibration : $engine.calibration,
                                     showsFieldOfView: engine.isDemo) }
                if showSpeed && busy {
                    Text(driving.speed.text)
                        .font(.caption.monospacedDigit())
                        .padding(.horizontal, 12).padding(.vertical, 6)
                        .background(.black.opacity(0.6), in: Capsule())
                }
                controls
            }
            .padding()
            .frame(maxWidth: busy ? .infinity : 620)
        }
        .preferredColorScheme(.dark)
        .photosPicker(isPresented: $pickingVideo, selection: $pickedVideo, matching: .videos)
        .onChange(of: junctionData) { _, on in if !on { JunctionData.forget() } }
        .onChange(of: pickedVideo) { _, item in
            guard let item else { return }
            importing = true
            importError = nil
            Task {
                do {
                    guard try await item.loadTransferable(type: TestVideo.self) != nil else { throw CocoaError(.fileReadUnknown) }
                    engine.startDemo(video: true)
                } catch {
                    importError = "Couldn't load that video: \(error.localizedDescription)"
                }
                importing = false
                pickedVideo = nil
            }
        }
        .task(id: query) {
            try? await Task.sleep(for: .milliseconds(300))
            guard !Task.isCancelled else { return }
            let found = await engine.search(query)
            if !Task.isCancelled { results = found }
        }
    }

    private var searchPanel: some View {
        VStack(alignment: .leading, spacing: 0) {
            HStack {
                Image(systemName: "magnifyingglass").foregroundStyle(.secondary)
                TextField("Where to?", text: $query).autocorrectionDisabled().submitLabel(.search)
                if !query.isEmpty {
                    Button("Clear", systemImage: "xmark.circle.fill") { query = "" }.labelStyle(.iconOnly)
                }
            }
            .padding(12)
            let shown = query.isEmpty ? Array(engine.recents.prefix(3)) : results
            if !shown.isEmpty {
                Divider()
                ScrollView {
                    VStack(alignment: .leading, spacing: 0) {
                        ForEach(shown) { d in
                            Button {
                                query = ""
                                engine.navigate(to: d)
                            } label: {
                                VStack(alignment: .leading) {
                                    Text(d.name).font(.headline)
                                    Text(d.detail).font(.caption).foregroundStyle(.secondary).lineLimit(1)
                                }
                                .frame(maxWidth: .infinity, alignment: .leading)
                                .padding(12)
                                .contentShape(Rectangle())
                            }
                            .buttonStyle(.plain)
                        }
                    }
                }
                .frame(maxHeight: 260)
                .fixedSize(horizontal: false, vertical: true)
            }
            if let message = importing ? "Loading video…" : importError ?? engine.message ?? (engine.phase == .arrived ? "You have arrived" : nil) {
                Text(message).font(.footnote).padding(12)
            }
        }
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
    }

    private var banner: some View {
        HStack(alignment: .top) {
            HStack(spacing: 14) {
                if let m = engine.maneuver {
                    Image(systemName: m.sign.name).font(.system(size: 30, weight: .bold)).scaleEffect(x: m.sign.mirrored ? -1 : 1)
                    VStack(alignment: .leading, spacing: 2) {
                        // In the turn itself metres mean nothing any more.
                        Text(engine.distanceToManeuver < 8 && m.kind != .arrive ? "Now" : Format.distance(engine.distanceToManeuver)).font(.title2.bold()).monospacedDigit()
                        Text(engine.message ?? m.signText).font(.subheadline).foregroundStyle(.white.opacity(0.8)).lineLimit(2)
                        if let (color, words) = lightLabel {
                            HStack(spacing: 6) { Circle().fill(color).frame(width: 10, height: 10); Text(words) }.font(.subheadline.bold())
                        }
                        if let advice = engine.advice { Label(advice.text, systemImage: laneIcon(advice)).font(.subheadline.bold()).foregroundStyle(.mint) }
                    }
                } else {
                    ProgressView()
                    Text(engine.message ?? "Finding route…")
                }
            }
            .padding(14)
            .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 18))
            Spacer(minLength: 0)
            // Up here they are clear of the road, where in a turn the way runs out to the side.
            HStack {
                Button(engine.muted ? "Unmute" : "Mute",
                       systemImage: engine.muted ? "speaker.slash.fill" : "speaker.wave.2.fill") { engine.muted.toggle() }
                    .labelStyle(.iconOnly)
                    .background(.black.opacity(0.55), in: Capsule())
                Button("End", role: .destructive) { engine.stop() }.tint(.red).background(.black.opacity(0.55), in: Capsule())
            }
            .buttonStyle(.bordered)
        }
    }

    private var lightLabel: (Color, String)? {
        switch engine.light {
        case .red: (.red, "Stop at the light")
        case .yellow: (.yellow, "Light is changing")
        case .green, .none: nil
        }
    }

    private func laneIcon(_ a: LaneAdvice) -> String {
        a.lanes == 0 ? "checkmark" : a.side < 0 ? "arrow.up.left" : "arrow.up.right"
    }

    private var controls: some View {
        HStack {
            if busy {
                VStack(alignment: .leading) {
                    Text(Date().addingTimeInterval(engine.remainingTime), style: .time).font(.headline)
                    Text(Format.distance(engine.remainingDistance)).font(.caption)
                }
                .padding(.horizontal, 14).padding(.vertical, 8)
                .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 14))
                // On its side the phone has no room for both this and the view from above on the left.
                .opacity(overhead.side < 0 && height == .compact ? 0 : 1)
                .animation(.easeOut(duration: overhead.side < 0 ? 0.12 : 0.4), value: overhead.side)
                Spacer()
            } else {
                Menu("Demo", systemImage: "play.fill") {
                    ForEach(Recording.bundled, id: \.title) { r in Button(r.title) { engine.startReplay(r) } }
                    // Before the rest: held sideways the menu shows only its first six entries without scrolling.
                    Toggle("View from above at turns", isOn: $showOverhead)
                    Button("Drawn road") { engine.startDemo() }
                    if CameraService.hasTestVideo { Button("Test video") { engine.startDemo(video: true) } }
                    Button("Choose video…") { pickingVideo = true }
                    Section("Asks USGS and OpenStreetMap about the junctions on your route") {
                        Toggle("Photos and lanes of junctions", isOn: $junctionData)
                        Link("Lanes © OpenStreetMap contributors", destination: URL(string: "https://www.openstreetmap.org/copyright")!)
                    }
                    Toggle("Show model speed", isOn: $showSpeed)
                }
                Spacer()
            }
            if engine.canAlign { Button("Align", systemImage: "slider.horizontal.3") { calibrating.toggle() } }
        }
        .buttonStyle(.bordered)
        .padding(busy ? 0 : 12)
        .background(busy ? AnyShapeStyle(.clear) : AnyShapeStyle(.ultraThinMaterial), in: RoundedRectangle(cornerRadius: 14))
    }
}

/// Copies the picked clip to where CameraService plays it from.
struct TestVideo: Transferable {
    static var transferRepresentation: some TransferRepresentation {
        FileRepresentation(importedContentType: .movie) { received in
            let target = CameraService.testVideoURL
            try? FileManager.default.removeItem(at: target)
            try FileManager.default.copyItem(at: received.file, to: target)
            return TestVideo()
        }
    }
}

struct CalibrationPanel: View {
    @Binding var calibration: Calibration
    var showsFieldOfView = false

    var body: some View {
        VStack(alignment: .leading) {
            row("Camera height", value: $calibration.height, in: 0.8...2.2, unit: "m")
            row("Horizon", value: $calibration.pitchTrim, in: -6...6, unit: "°")
            row("Left / right", value: $calibration.yawOffset, in: -15...15, unit: "°")
            if showsFieldOfView { row("Lens width", value: $calibration.fieldOfView, in: 40...130, unit: "°") }
            Button("Reset") { calibration = Calibration() }.font(.footnote)
        }
        .padding(14)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
    }

    private func row(_ name: String, value: Binding<Double>, in range: ClosedRange<Double>, unit: String) -> some View {
        HStack {
            Text(name).font(.footnote).frame(width: 100, alignment: .leading)
            Slider(value: value, in: range).accessibilityLabel(name)
            Text(String(format: "%.1f%@", value.wrappedValue, unit)).font(.footnote.monospacedDigit()).frame(width: 52)
        }
    }
}
