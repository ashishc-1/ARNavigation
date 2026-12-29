import AVFoundation
import UIKit

/// Back camera, fanned out to every visible AR view (iPhone and CarPlay).
final class CameraService: NSObject, ObservableObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    static let shared = CameraService()

    @Published private(set) var problem: String?
    private(set) var bufferSize = CGSize.zero
    private(set) var fieldOfView = 0.0
    private var lastFrame: CFTimeInterval = 0
    /// Main thread: every frame that is shown.
    var onFrame: ((CVPixelBuffer) -> Void)?
    /// Main thread: a recorded drive has played to its end.
    var onRecordingEnd: (() -> Void)?

    private let session = AVCaptureSession()
    private let output = AVCaptureVideoDataOutput()
    private let queue = DispatchQueue(label: "arnav.camera")
    /// The newest frame, the moment it was taken, and a running number. Views draw it together with the line.
    private(set) var frame: CVPixelBuffer?
    private(set) var frameTime = 0.0
    private(set) var frameNumber = 0
    private var configured = false
    private var rotationAngle = 0.0

    // MARK: Test video

    /// A driving clip that can stand in for the camera.
    static let testVideoURL = URL.documentsDirectory.appending(path: "test-drive.mov")
    static var hasTestVideo: Bool { FileManager.default.fileExists(atPath: testVideoURL.path) }
    private(set) var isPlayingVideo = false
    private var player: AVPlayer?
    private var videoOutput: AVPlayerItemVideoOutput?
    private var videoLink: CADisplayLink?
    private var loopObserver: NSObjectProtocol?

    /// Time within the clip of the frame on screen.
    private(set) var videoTime = 0.0

    /// Plays the test clip on a loop, or a recorded drive once with its original frame times.
    func startVideo(recording: URL? = nil) {
        stopVideo()
        guard recording != nil || Self.hasTestVideo else { return }
        isPlayingVideo = true
        Task { @MainActor in
            let asset = AVURLAsset(url: recording ?? Self.testVideoURL)
            // The composition applies the clip's rotation, so frames arrive upright.
            let composition = recording != nil ? nil : try? await AVMutableVideoComposition.videoComposition(withPropertiesOf: asset)
            guard isPlayingVideo, player == nil else { return }
            let item = AVPlayerItem(asset: asset)
            item.videoComposition = composition
            let output = AVPlayerItemVideoOutput(pixelBufferAttributes: [
                kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
                kCVPixelBufferIOSurfacePropertiesKey as String: [String: Any](),
            ])
            item.add(output)
            let player = AVPlayer(playerItem: item)
            player.isMuted = true
            self.player = player
            videoOutput = output
            loopObserver = NotificationCenter.default.addObserver(
                forName: AVPlayerItem.didPlayToEndTimeNotification, object: item, queue: .main) { [weak self, weak player] _ in
                guard recording == nil else { self?.onRecordingEnd?(); return }
                player?.seek(to: .zero)
                player?.play()
            }
            let link = CADisplayLink(target: self, selector: #selector(pullVideoFrame))
            link.add(to: .main, forMode: .common)
            videoLink = link
            player.play()
        }
    }

    func stopVideo() {
        isPlayingVideo = false
        videoTime = 0
        videoLink?.invalidate()
        videoLink = nil
        player?.pause()
        player = nil
        videoOutput = nil
        frame = nil
        loopObserver.map(NotificationCenter.default.removeObserver)
        loopObserver = nil
    }

    @objc private func pullVideoFrame() {
        guard let videoOutput else { return }
        let time = videoOutput.itemTime(forHostTime: CACurrentMediaTime())
        var shown = CMTime.invalid
        guard videoOutput.hasNewPixelBuffer(forItemTime: time),
              let image = videoOutput.copyPixelBuffer(forItemTime: time, itemTimeForDisplay: &shown)
        else { return }
        if shown.isNumeric { videoTime = shown.seconds }
        present(image, taken: CACurrentMediaTime())
    }

    /// False as soon as frames stop, so a frozen road image is never shown as live.
    var isLive: Bool { CACurrentMediaTime() - lastFrame < 0.5 }

    func start() {
        AVCaptureDevice.requestAccess(for: .video) { granted in
            guard granted else {
                DispatchQueue.main.async { self.problem = "Camera access is off. Enable it in Settings." }
                return
            }
            self.queue.async {
                self.configureIfNeeded()
                if self.configured, !self.session.isRunning { self.session.startRunning() }
            }
        }
    }

    func setRotation(_ angle: Double) {
        queue.async {
            self.rotationAngle = angle
            self.applyRotation()
        }
    }

    private func applyRotation() {
        guard let c = output.connection(with: .video), c.isVideoRotationAngleSupported(rotationAngle) else { return }
        c.videoRotationAngle = rotationAngle
    }

    private func configureIfNeeded() {
        guard !configured else { return }
        guard let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
              let input = try? AVCaptureDeviceInput(device: device) else {
            DispatchQueue.main.async { self.problem = "No camera available" }
            return
        }
        session.beginConfiguration()
        session.sessionPreset = .hd1920x1080
        if session.canAddInput(input) { session.addInput(input) }
        output.alwaysDiscardsLateVideoFrames = true
        output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange]
        output.setSampleBufferDelegate(self, queue: queue)
        if session.canAddOutput(output) { session.addOutput(output) }
        // Available to apps declaring the voip background mode (iOS 18+): keeps the camera
        // running while the app shares the foreground, as it does with a CarPlay scene.
        if session.isMultitaskingCameraAccessSupported { session.isMultitaskingCameraAccessEnabled = true }
        session.commitConfiguration()
        applyRotation()
        let fov = Double(device.activeFormat.videoFieldOfView)
        DispatchQueue.main.async { self.fieldOfView = fov }
        configured = true

        let center = NotificationCenter.default
        center.addObserver(forName: AVCaptureSession.wasInterruptedNotification, object: session, queue: .main) { [weak self] n in
            let code = n.userInfo?[AVCaptureSessionInterruptionReasonKey] as? Int
            NSLog("ARNav camera interrupted, reason %d", code ?? -1)
            self?.problem = switch code.flatMap(AVCaptureSession.InterruptionReason.init(rawValue:)) {
            case .videoDeviceNotAvailableInBackground: "Open ARNav on your iPhone to resume the camera"
            case .videoDeviceInUseByAnotherClient: "Another app is using the camera"
            case .videoDeviceNotAvailableDueToSystemPressure: "iPhone is too hot for the camera"
            default: "Camera paused (reason \(code ?? -1))"
            }
        }
        center.addObserver(forName: AVCaptureSession.interruptionEndedNotification, object: session, queue: .main) { [weak self] _ in
            self?.problem = nil
        }
        center.addObserver(forName: AVCaptureSession.runtimeErrorNotification, object: session, queue: .main) { [weak self] n in
            NSLog("ARNav camera error: %@", String(describing: n.userInfo?[AVCaptureSessionErrorKey]))
            self?.queue.async { self?.session.startRunning() }
        }
    }

    func captureOutput(_ output: AVCaptureOutput, didOutput buffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        guard let image = CMSampleBufferGetImageBuffer(buffer) else { return }
        // Stamped by the same clock as the motion sensors, so the two can be lined up.
        let taken = CMSampleBufferGetPresentationTimeStamp(buffer).seconds
        DispatchQueue.main.async { if !self.isPlayingVideo { self.present(image, taken: taken) } }
    }

    /// Main thread: makes one frame the current one.
    private func present(_ image: CVImageBuffer, taken: Double) {
        bufferSize = CGSize(width: CVPixelBufferGetWidth(image), height: CVPixelBufferGetHeight(image))
        lastFrame = CACurrentMediaTime()
        frame = image
        // A stamp that makes no sense next to our own clock is not used.
        frameTime = abs(lastFrame - taken) < 0.5 ? taken : lastFrame
        frameNumber += 1
        onFrame?(image)
    }
}
