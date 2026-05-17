import AVFoundation
import CoreVideo
import UIKit

/// Drives an AVFoundation capture session targeting the ultrawide camera
/// (falling back to wide-angle) and exposes raw CVPixelBuffer frames.
final class ARSessionManager: NSObject, ObservableObject {

    @Published private(set) var isRunning = false

    private let captureSession = AVCaptureSession()
    private let videoOutput    = AVCaptureVideoDataOutput()
    private let outputQueue    = DispatchQueue(label: "com.calibration.camera",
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

        // Prefer ultrawide; fall back to wide-angle.
        let discovery = AVCaptureDevice.DiscoverySession(
            deviceTypes: [.builtInUltraWideCamera, .builtInWideAngleCamera],
            mediaType: .video,
            position: .back
        )
        guard let device = discovery.devices.first else {
            captureSession.commitConfiguration()
            print("[ARSessionManager] No suitable rear camera found")
            return
        }
        print("[ARSessionManager] Selected camera: \(device.localizedName) (\(device.deviceType.rawValue))")

        guard let input = try? AVCaptureDeviceInput(device: device),
              captureSession.canAddInput(input) else {
            captureSession.commitConfiguration()
            return
        }
        captureSession.addInput(input)

        // Choose a format around 1920 px wide — more than enough for calibration,
        // much cheaper than the sensor's native maximum.
        // This MUST happen after addInput; adding an input resets activeFormat.
        let targetWidth: Int32 = 1920
        let targetFps: Double  = 10
        let videoFormats = device.formats.filter {
            CMFormatDescriptionGetMediaType($0.formatDescription) == kCMMediaType_Video
        }
        // Keep only formats that support the target frame rate.
        let fpsFiltered = videoFormats.filter { fmt in
            fmt.videoSupportedFrameRateRanges.contains {
                $0.minFrameRate <= targetFps && $0.maxFrameRate >= targetFps
            }
        }
        let pool = fpsFiltered.isEmpty ? videoFormats : fpsFiltered
        // Prefer the highest width ≤ targetWidth; fall back to the narrowest available.
        let candidates = pool.filter {
            CMVideoFormatDescriptionGetDimensions($0.formatDescription).width <= targetWidth
        }
        let finalPool = candidates.isEmpty ? pool : candidates
        if let chosenFormat = finalPool.max(by: {
            CMVideoFormatDescriptionGetDimensions($0.formatDescription).width <
            CMVideoFormatDescriptionGetDimensions($1.formatDescription).width
        }) {
            do {
                try device.lockForConfiguration()
                device.activeFormat = chosenFormat
                // Lock frame rate — this controls both the data output and the preview layer.
                let frameDuration = CMTime(value: 1, timescale: CMTimeScale(targetFps))
                device.activeVideoMinFrameDuration = frameDuration
                device.activeVideoMaxFrameDuration = frameDuration
                device.unlockForConfiguration()
                let dim = CMVideoFormatDescriptionGetDimensions(chosenFormat.formatDescription)
                print("[ARSessionManager] Format: \(dim.width)×\(dim.height) @ \(Int(targetFps)) fps")
            } catch {
                print("[ARSessionManager] Format lock failed: \(error)")
            }
        }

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

        outputQueue.async { [weak self] in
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
        outputQueue.async { [weak self] in
            guard let self, !self.captureSession.isRunning else { return }
            self.captureSession.startRunning()
            DispatchQueue.main.async {
                self.isRunning = true
                self.refreshVideoOrientation()
            }
        }
    }

    func stop() {
        outputQueue.async { [weak self] in
            guard let self, self.captureSession.isRunning else { return }
            self.captureSession.stopRunning()
            DispatchQueue.main.async { self.isRunning = false }
        }
    }

    func reset() {
        stop()
    }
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
