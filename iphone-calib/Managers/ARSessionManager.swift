import AVFoundation
import CoreVideo
import UIKit

// MARK: - CameraFPS

enum CameraFPS: String, CaseIterable, Identifiable {
    case fps60 = "60"
    case fps30 = "30"
    case fps20 = "20"
    case fps10 = "10"

    var id: String { rawValue }

    var value: Double? {
        switch self {
        case .fps60: return 60
        case .fps30: return 30
        case .fps20: return 20
        case .fps10: return 10
        }
    }
}

// MARK: - CameraResolution

enum CameraResolution: String, CaseIterable, Identifiable {
    case r2160 = "2160p"
    case r1080 = "1080p"
    case r540  = "540p"

    var id: String { rawValue }

    var maxWidth: Int32? {
        switch self {
        case .r2160: return 3840
        case .r1080: return 1920
        case .r540:  return 960
        }
    }
}

// MARK: - CameraLens

enum CameraLens: String, CaseIterable, Identifiable {
    case ultraWide = "Ultrawide"
    case wide      = "Wide"
    case telephoto = "Telephoto"

    var id: String { rawValue }

    var deviceType: AVCaptureDevice.DeviceType {
        switch self {
        case .ultraWide:  return .builtInUltraWideCamera
        case .wide:       return .builtInWideAngleCamera
        case .telephoto:  return .builtInTelephotoCamera
        }
    }
}

/// Drives an AVFoundation capture session targeting the ultrawide camera
/// (falling back to wide-angle) and exposes raw CVPixelBuffer frames.
final class ARSessionManager: NSObject, ObservableObject {

    @Published private(set) var isRunning = false

    // MARK: - Camera selection

    @Published private(set) var availableLenses: [CameraLens] = []
    @Published private(set) var activeLens: CameraLens = .ultraWide

    // MARK: - Format control

    @Published var selectedFPS: CameraFPS = .fps60 {
        didSet { reapplyFormat() }
    }
    @Published var selectedResolution: CameraResolution = .r2160 {
        didSet { reapplyFormat() }
    }

    // MARK: - Exposure control

    /// When false, `exposureDurationNorm` and `isoNorm` drive a custom exposure.
    @Published var isAutoExposure: Bool = true {
        didSet {
            if isAutoExposure {
                applyAutoExposure()
            } else {
                captureCurrentExposureToNorms()   // seed sliders from actual values
                scheduleManualExposure()
            }
        }
    }
    /// Normalised [0, 1] shutter duration on a log scale.
    @Published var exposureDurationNorm: Double = 0.5 {
        didSet { guard !isAutoExposure, !_bypassExposureDidSet else { return }; scheduleManualExposure() }
    }
    /// Normalised [0, 1] ISO on a linear scale.
    @Published var isoNorm: Double = 0.3 {
        didSet { guard !isAutoExposure, !_bypassExposureDidSet else { return }; scheduleManualExposure() }
    }

    /// Minimum shutter duration supported by the active format (seconds).
    var minExposureDuration: Double {
        captureDevice?.activeFormat.minExposureDuration.seconds ?? (1.0 / 8000)
    }
    /// Maximum shutter duration supported by the active format (seconds).
    var maxExposureDuration: Double {
        captureDevice?.activeFormat.maxExposureDuration.seconds ?? (1.0 / 3)
    }
    var minISO: Double { Double(captureDevice?.activeFormat.minISO ?? 22) }
    var maxISO: Double { Double(captureDevice?.activeFormat.maxISO ?? 3552) }

    private var captureDevice: AVCaptureDevice?
    /// Pre-populated at init; avoids a DiscoverySession allocation on every lens switch.
    private var deviceCache: [CameraLens: AVCaptureDevice] = [:]

    private let captureSession = AVCaptureSession()
    private let videoOutput    = AVCaptureVideoDataOutput()
    /// Dedicated queue for AVCaptureSession configuration (begin/commitConfiguration,
    /// format selection, device lock). Kept separate from outputQueue so frame
    /// delivery callbacks never delay camera switching or format changes.
    private let configQueue    = DispatchQueue(label: "com.calibration.camera.config",
                                               qos: .userInitiated)
    private let outputQueue    = DispatchQueue(label: "com.calibration.camera.output",
                                               qos: .userInitiated)
    private var orientationObserver: NSObjectProtocol?

    /// UIView hosting the live camera preview.
    let previewView = CameraPreviewHostView()

    /// Delivers every new frame on an arbitrary background queue.
    var onNewFrame: ((SyncedFrame) -> Void)?

    override init() {
        super.init()
        configurePipeline()
        configureOrientationUpdates()
    }

    deinit {
        if let orientationObserver {
            NotificationCenter.default.removeObserver(orientationObserver)
        }
        UIDevice.current.endGeneratingDeviceOrientationNotifications()
        videoOutput.setSampleBufferDelegate(nil, queue: nil)
    }

    // MARK: - Private setup

    private func configurePipeline() {
        captureSession.beginConfiguration()
        captureSession.sessionPreset = .inputPriority

        // Discover all available rear cameras and populate the lens picker.
        let allDiscovery = AVCaptureDevice.DiscoverySession(
            deviceTypes: [.builtInUltraWideCamera, .builtInWideAngleCamera, .builtInTelephotoCamera],
            mediaType: .video,
            position: .back
        )
        // Cache every discovered device keyed by its CameraLens enum value.
        for device in allDiscovery.devices {
            if let lens = CameraLens.allCases.first(where: { $0.deviceType == device.deviceType }) {
                deviceCache[lens] = device
            }
        }
        availableLenses = CameraLens.allCases.filter { deviceCache[$0] != nil }

        // Prefer ultrawide; fall back to wide-angle.
        guard let device = deviceCache[.ultraWide] ?? deviceCache[.wide] else {
            captureSession.commitConfiguration()
            print("[ARSessionManager] No suitable rear camera found")
            return
        }
        captureDevice = device
        activeLens = CameraLens.allCases.first { $0.deviceType == device.deviceType } ?? .wide
        print("[ARSessionManager] Selected camera: \(device.localizedName) (\(device.deviceType.rawValue))")

        guard let input = try? AVCaptureDeviceInput(device: device),
              captureSession.canAddInput(input) else {
            captureSession.commitConfiguration()
            return
        }
        captureSession.addInput(input)

        // Choose a format matching the selected fps/resolution — must happen after addInput.
        applyBestFormat(to: device, fps: selectedFPS, resolution: selectedResolution)

        videoOutput.videoSettings = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
        ]
        videoOutput.alwaysDiscardsLateVideoFrames = true
        videoOutput.setSampleBufferDelegate(self, queue: outputQueue)
        guard captureSession.canAddOutput(videoOutput) else {
            captureSession.commitConfiguration()
            return
        }
        captureSession.addOutput(videoOutput)

        if let conn = videoOutput.connection(with: .video) {
            if conn.isCameraIntrinsicMatrixDeliverySupported {
                conn.isCameraIntrinsicMatrixDeliveryEnabled = true
            }
        }

        captureSession.commitConfiguration()

        let previewLayer = AVCaptureVideoPreviewLayer(session: captureSession)
        // Preserve full FOV so the view does not appear to "zoom" when
        // overlays refresh or when the session restarts.
        previewLayer.videoGravity = .resizeAspect
        previewView.setPreviewLayer(previewLayer)
        refreshVideoOrientation()
    }

    private func configureOrientationUpdates() {
        UIDevice.current.beginGeneratingDeviceOrientationNotifications()
        orientationObserver = NotificationCenter.default.addObserver(
            forName: UIDevice.orientationDidChangeNotification,
            object: nil,
            queue: .main
        ) { [weak self] _ in
            self?.refreshVideoOrientation()
        }
    }

    private func currentInterfaceOrientation() -> UIInterfaceOrientation? {
        if let sceneOrientation = previewView.window?.windowScene?.interfaceOrientation {
            return sceneOrientation
        }

        let scene = UIApplication.shared.connectedScenes
            .compactMap { $0 as? UIWindowScene }
            .first { $0.activationState == .foregroundActive }
        return scene?.interfaceOrientation
    }

    private func refreshVideoOrientation() {
        guard let interfaceOrientation = currentInterfaceOrientation(),
              let videoOrientation = AVCaptureVideoOrientation(interfaceOrientation: interfaceOrientation) else {
            return
        }

        configQueue.async { [weak self] in
            guard let self,
                  let conn = self.videoOutput.connection(with: .video),
                  conn.isVideoOrientationSupported else {
                return
            }
            if conn.videoOrientation != videoOrientation {
                conn.videoOrientation = videoOrientation
            }
        }

        if let conn = previewView.previewLayer?.connection,
           conn.isVideoOrientationSupported,
           conn.videoOrientation != videoOrientation {
            conn.videoOrientation = videoOrientation
        }
    }

    // MARK: - Lifecycle

    func start() {
        configQueue.async { [weak self] in
            guard let self, !self.captureSession.isRunning else { return }
            self.captureSession.startRunning()
            DispatchQueue.main.async {
                self.isRunning = true
                self.refreshVideoOrientation()
            }
        }
    }

    func stop() {
        configQueue.async { [weak self] in
            guard let self, self.captureSession.isRunning else { return }
            self.captureSession.stopRunning()
            DispatchQueue.main.async { self.isRunning = false }
        }
    }

    func reset() {
        stop()
    }

    // MARK: - Camera switching

    func switchLens(to lens: CameraLens) {
        guard availableLenses.contains(lens), lens != activeLens else { return }
        guard let newDevice = deviceCache[lens] else { return }
        // Update the UI immediately so the selection feels instant.
        activeLens = lens
        let fps = selectedFPS
        let res = selectedResolution

        configQueue.async { [weak self] in
            guard let self else { return }
            self.captureSession.beginConfiguration()
            self.captureSession.inputs
                .compactMap { $0 as? AVCaptureDeviceInput }
                .forEach { self.captureSession.removeInput($0) }
            guard let newInput = try? AVCaptureDeviceInput(device: newDevice),
                  self.captureSession.canAddInput(newInput) else {
                self.captureSession.commitConfiguration()
                return
            }
            self.captureSession.addInput(newInput)
            self.applyBestFormat(to: newDevice, fps: fps, resolution: res)
            if let conn = self.videoOutput.connection(with: .video),
               conn.isCameraIntrinsicMatrixDeliverySupported {
                conn.isCameraIntrinsicMatrixDeliveryEnabled = true
            }
            self.captureSession.commitConfiguration()
            self.captureDevice = newDevice
            DispatchQueue.main.async {
                print("[ARSessionManager] Switched to \(lens.rawValue) (\(newDevice.localizedName))")
                if !self.isAutoExposure { self.scheduleManualExposure() }
                self.refreshVideoOrientation()
            }
        }
    }

    // MARK: - Format helper

    /// Called when selectedFPS or selectedResolution changes; re-applies the
    /// format on the capture queue. Must be called from the main thread.
    private func reapplyFormat() {
        guard let device = captureDevice else { return }
        let fps = selectedFPS
        let res = selectedResolution
        configQueue.async { [weak self] in
            guard let self else { return }
            self.captureSession.beginConfiguration()
            self.applyBestFormat(to: device, fps: fps, resolution: res)
            self.captureSession.commitConfiguration()
        }
    }

    /// Selects the best format matching the given fps and resolution constraints
    /// and locks the frame duration.
    /// Must be called from within a beginConfiguration/commitConfiguration pair.
    private func applyBestFormat(to device: AVCaptureDevice,
                                 fps: CameraFPS = .fps60,
                                 resolution: CameraResolution = .r2160) {
        let videoFormats = device.formats.filter {
            CMFormatDescriptionGetMediaType($0.formatDescription) == kCMMediaType_Video
        }

        // Determine the native FOV (widest format = uncropped sensor).
        // We only prefer formats whose FOV is within this tolerance to avoid
        // selecting a digitally-cropped format that changes the apparent zoom level.
        let nativeFOV = videoFormats.map { $0.videoFieldOfView }.max() ?? 0
        let fovTolerance: Float = 2.0

        // Determine the dominant aspect ratio (widest native format sets the reference).
        // This filters out 4:3 formats so switching to a lower resolution never changes
        // the perceived FOV by switching aspect ratio (e.g. 480×360 instead of 480×270).
        let referenceFormat = videoFormats.max {
            CMVideoFormatDescriptionGetDimensions($0.formatDescription).width <
            CMVideoFormatDescriptionGetDimensions($1.formatDescription).width
        }
        let refDim = referenceFormat.map { CMVideoFormatDescriptionGetDimensions($0.formatDescription) }
        let nativeAspect: Double = refDim.map { Double($0.width) / Double($0.height) } ?? (16.0 / 9.0)
        let aspectTolerance = 0.05

        // Filter by resolution upper bound; also require the native aspect ratio.
        let resPool: [AVCaptureDevice.Format]
        if let maxWidth = resolution.maxWidth {
            let under = videoFormats.filter { fmt in
                let d = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                let aspect = Double(d.width) / Double(d.height)
                return d.width <= maxWidth && abs(aspect - nativeAspect) <= aspectTolerance
            }
            // Fall back without aspect filter if nothing fits (shouldn't happen in practice).
            let underFallback = videoFormats.filter {
                CMVideoFormatDescriptionGetDimensions($0.formatDescription).width <= maxWidth
            }
            resPool = under.isEmpty ? (underFallback.isEmpty ? videoFormats : underFallback) : under
        } else {
            resPool = videoFormats
        }

        // Prefer formats that preserve the native FOV (binned/scaled, not cropped).
        // Fall back to the full pool if no matching FOV is available at this resolution.
        let fovPool = resPool.filter { abs($0.videoFieldOfView - nativeFOV) <= fovTolerance }
        let fovFilteredPool = fovPool.isEmpty ? resPool : fovPool

        // Filter by fps support (nil = Max, no constraint).
        let finalPool: [AVCaptureDevice.Format]
        if let targetFps = fps.value {
            let fpsFiltered = fovFilteredPool.filter { fmt in
                fmt.videoSupportedFrameRateRanges.contains {
                    $0.minFrameRate <= targetFps && $0.maxFrameRate >= targetFps
                }
            }
            finalPool = fpsFiltered.isEmpty ? fovFilteredPool : fpsFiltered
        } else {
            finalPool = fovFilteredPool
        }

        guard let chosenFormat = finalPool.max(by: {
            CMVideoFormatDescriptionGetDimensions($0.formatDescription).width <
            CMVideoFormatDescriptionGetDimensions($1.formatDescription).width
        }) else { return }

        // Determine actual frame duration to lock.
        let actualFps: Double
        if let targetFps = fps.value {
            actualFps = targetFps
        } else {
            actualFps = chosenFormat.videoSupportedFrameRateRanges
                .map { $0.maxFrameRate }.max() ?? 30
        }

        do {
            try device.lockForConfiguration()
            device.activeFormat = chosenFormat
            let frameDuration = CMTime(value: 1, timescale: CMTimeScale(actualFps))
            device.activeVideoMinFrameDuration = frameDuration
            device.activeVideoMaxFrameDuration = frameDuration
            device.unlockForConfiguration()
            let dim = CMVideoFormatDescriptionGetDimensions(chosenFormat.formatDescription)
            print("[ARSessionManager] Format: \(dim.width)×\(dim.height) @ \(Int(actualFps)) fps")
        } catch {
            print("[ARSessionManager] Format lock failed: \(error)")
        }
    }

    // MARK: - Exposure helpers

    /// Cancels any pending hardware update and reschedules one after a short
    /// debounce delay. Values are captured at schedule time so the work item
    /// never touches @Published properties from the background queue.
    private func scheduleManualExposure() {
        exposureWorkItem?.cancel()
        // Capture slider positions from the main thread at schedule time.
        let durNorm = exposureDurationNorm
        let isoNorm = self.isoNorm
        guard let device = captureDevice,
              device.isExposureModeSupported(.custom) else { return }
        let item = DispatchWorkItem {
            // Read bounds from activeFormat at execution time — they may have
            // changed since scheduling (e.g. after a lens switch).
            let fmt    = device.activeFormat
            let minDur = fmt.minExposureDuration.seconds
            let maxDur = fmt.maxExposureDuration.seconds
            let minISO = fmt.minISO
            let maxISO = fmt.maxISO

            let logMin  = log(max(minDur, 1e-9))
            let logMax  = log(max(maxDur, 1e-9))
            let durSec  = exp(logMin + durNorm * (logMax - logMin))
            // Clamp strictly to the format range to prevent floating-point
            // overshoot from triggering an NSRangeException.
            let clampedDur = max(minDur, min(maxDur, durSec))
            let duration = CMTimeMakeWithSeconds(clampedDur, preferredTimescale: 1_000_000)
            let iso = max(minISO, min(maxISO, minISO + Float(isoNorm) * (maxISO - minISO)))
            do {
                try device.lockForConfiguration()
                device.setExposureModeCustom(duration: duration, iso: iso, completionHandler: nil)
                device.unlockForConfiguration()
            } catch {
                print("[ARSessionManager] Manual exposure lock failed: \(error)")
            }
        }
        exposureWorkItem = item
        configQueue.asyncAfter(deadline: .now() + 0.03, execute: item)
    }

    private func applyAutoExposure() {
        guard let device = captureDevice,
              device.isExposureModeSupported(.continuousAutoExposure) else { return }
        outputQueue.async {
            do {
                try device.lockForConfiguration()
                device.exposureMode = .continuousAutoExposure
                device.unlockForConfiguration()
            } catch {
                print("[ARSessionManager] Auto-exposure lock failed: \(error)")
            }
        }
    }

    /// Reads the current device exposure values and seeds the norm properties
    /// without triggering a re-apply (avoids the didSet loop).
    private func captureCurrentExposureToNorms() {
        guard let device = captureDevice else { return }
        let logMin = log(max(minExposureDuration, 1e-9))
        let logMax = log(max(maxExposureDuration, 1e-9))
        let logCur = log(max(device.exposureDuration.seconds, 1e-9))
        let newDurNorm = max(0, min(1, (logCur - logMin) / (logMax - logMin)))
        let newIsoNorm = max(0, min(1, (Double(device.iso) - minISO) / (maxISO - minISO)))
        // Bypass didSet by using withoutActuallyEscaping workaround — set directly
        // by temporarily disabling the guard via a flag.
        _bypassExposureDidSet = true
        exposureDurationNorm = newDurNorm
        isoNorm = newIsoNorm
        _bypassExposureDidSet = false
    }

    private var _bypassExposureDidSet = false
    private var exposureWorkItem: DispatchWorkItem?
}

private extension AVCaptureVideoOrientation {
    init?(interfaceOrientation: UIInterfaceOrientation) {
        switch interfaceOrientation {
        case .portrait:
            self = .portrait
        case .portraitUpsideDown:
            self = .portraitUpsideDown
        case .landscapeLeft:
            self = .landscapeLeft
        case .landscapeRight:
            self = .landscapeRight
        default:
            return nil
        }
    }
}

// MARK: - AVCaptureVideoDataOutputSampleBufferDelegate

extension ARSessionManager: AVCaptureVideoDataOutputSampleBufferDelegate {

    func captureOutput(_ output: AVCaptureOutput,
                       didOutput sampleBuffer: CMSampleBuffer,
                       from connection: AVCaptureConnection) {
        guard let pixelBuffer = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }

        // CMSampleBuffer presentation time is on the same host clock as CoreMotion.
        let ts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer).seconds

        let w = CVPixelBufferGetWidth(pixelBuffer)
        let h = CVPixelBufferGetHeight(pixelBuffer)

        // Extract the 3×3 intrinsic matrix embedded in each sample buffer.
        let intrinsics: CameraIntrinsics
        if let data = CMGetAttachment(
            sampleBuffer,
            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
            attachmentModeOut: nil
        ) as? Data, data.count == MemoryLayout<matrix_float3x3>.size {
            let m = data.withUnsafeBytes { $0.load(as: matrix_float3x3.self) }
            // Column-major: col0=(fx,0,0), col1=(0,fy,0), col2=(cx,cy,1)
            intrinsics = CameraIntrinsics(
                fx: m[0][0], fy: m[1][1],
                cx: m[2][0], cy: m[2][1],
                imageWidth: w, imageHeight: h
            )
        } else {
            intrinsics = CameraIntrinsics(fx: 0, fy: 0, cx: 0, cy: 0,
                                          imageWidth: w, imageHeight: h)
        }

        let frame = SyncedFrame(
            timestamp: ts,
            cameraImage: pixelBuffer,
            intrinsics: intrinsics,
            imuSamplesWindow: []   // filled by SensorSyncManager
        )
        onNewFrame?(frame)
    }
}
