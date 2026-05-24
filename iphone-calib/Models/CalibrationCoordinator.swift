import Foundation
import Combine
import UIKit
import QuartzCore

/// Central state manager for the calibration app.
///
/// Owns the sensor managers, the ObjC++ calibrators, and drives the SwiftUI
/// view hierarchy through `@Published` properties.
@MainActor
final class CalibrationCoordinator: ObservableObject {

    // MARK: - Published UI state

    @Published var calibrationMode: CalibrationMode = .cameraIntrinsics {
        didSet {
            guard calibrationMode != oldValue else { return }
            detectedCount    = 0
            totalFrameCount  = 0
            detectionOverlay = nil
            arManager.previewView.updateDetectedPoints([])
            statusMessage    = calibrationMode == .cameraIntrinsics
                ? "Ready — tap Capture to add images"
                : "Ready — press Start to collect data"
            if calibrationMode == .imuExtrinsics {
                startIMUDisplay()
            } else {
                stopIMUDisplay()
            }
        }
    }
    @Published var isCollecting   = false
    @Published var isCalibrating  = false
    @Published var statusMessage  = "Ready — tap Capture to add images"

    /// Live ChArUco-detection preview image (updated at ~10 fps while collecting).
    @Published var detectionOverlay: UIImage?

    // Counters shown in StatusOverlayView
    @Published var totalFrameCount = 0
    @Published var detectedCount   = 0

    // Results
    @Published var cameraResult: CameraCalibResultSwift?
    @Published var imuResult:    IMUExtrinsicsResultSwift?

    /// Transient message shown after a save/load operation.
    @Published var saveLoadMessage: String?

    /// Latest IMU sample, throttled to ~20 Hz for display during collection.
    @Published var latestIMUSample: IMUSample?
    /// Rolling 10-second history of IMU samples (same ~20 Hz cadence) for the history plot.
    @Published var imuHistory: [IMUSample] = []

    var hasResults: Bool  { cameraResult != nil || imuResult != nil }
    var requiredCount: Int {
        calibrationMode == .cameraIntrinsics
            ? Int(cameraCalibrator.minFramesRequired)
            : Int(imuCalibrator.minPairsRequired)
    }
    var canCalibrate: Bool {
        switch calibrationMode {
        case .cameraIntrinsics:
            return !isCalibrating && detectedCount >= requiredCount
        case .imuExtrinsics:
            return !isCollecting && !isCalibrating && detectedCount >= requiredCount
        }
    }

    // MARK: - Internal frame cache

    private var lastFrame: SyncedFrame?
    /// Throttle live ChArUco detection to ~10 fps so OpenCV does not run every camera frame.
    private var lastDetectionTime: TimeInterval = 0
    private static let detectionInterval: TimeInterval = 0.10   // 100 ms ≈ 10 fps
    /// Throttle IMU display updates to ~20 Hz.
    private var lastIMUDisplayTime: TimeInterval = 0
    private static let imuDisplayInterval: TimeInterval = 0.05  // 50 ms ≈ 20 fps

    // MARK: - Sensor infrastructure

    let arManager = ARSessionManager()
    let imuManager = IMUManager()
    private lazy var sensorSync = SensorSyncManager(
        arSessionManager: arManager,
        imuManager: imuManager
    )

    // MARK: - Calibrators

    private let cameraCalibrator = CameraCalibrator()
    private let imuCalibrator    = IMUExtrinsicsCalibrator()

    // MARK: - Init

    init() {
        setupSensorSync()
        loadCameraResult()
        saveLoadMessage = nil   // don't surface the auto-load message on startup
    }

    // MARK: - Sensor sync handler

    private func setupSensorSync() {
        sensorSync.onSyncedFrame = { [weak self] frame in
            Task { @MainActor [weak self] in
                self?.handleFrame(frame)
            }
        }
    }

    private func handleFrame(_ frame: SyncedFrame) {
        switch calibrationMode {

        case .cameraIntrinsics:
            // Always cache the latest frame.
            lastFrame = frame
            totalFrameCount += 1
            // Run OpenCV detection only at ~10 fps to keep the CPU cool.
            let now = CACurrentMediaTime()
            guard now - lastDetectionTime >= Self.detectionInterval else { return }
            lastDetectionTime = now
            let points = cameraCalibrator
                .detectedNormalizedPoints(fromFrame: frame.cameraImage)
                .map(\ .cgPointValue)
            arManager.previewView.updateDetectedPoints(points)
            detectionOverlay = nil

        case .imuExtrinsics:
            // Always show live board detection overlay at ~10 fps so the user can
            // see the board is being tracked, even before collection starts.
            let now = CACurrentMediaTime()
            if now - lastDetectionTime >= Self.detectionInterval {
                lastDetectionTime = now
                let points = cameraCalibrator
                    .detectedNormalizedPoints(fromFrame: frame.cameraImage)
                    .map(\.cgPointValue)
                arManager.previewView.updateDetectedPoints(points)
            }

            guard isCollecting else { return }
            totalFrameCount += 1
            // Use ARKit intrinsics (or stored camera-calib result if available)
            let K = intrinsicsMatrix(from: frame.intrinsics)
            let D = storedDistCoeffs()

            if let pose = cameraCalibrator.estimatePose(
                inFrame: frame.cameraImage,
                cameraMatrix: K, distCoeffs: D
            ) {
                imuCalibrator.addCameraPoseRotation(
                    pose.rotationMatrix,
                    translation: pose.tvec,
                    timestamp: frame.timestamp
                )
                // Convert IMU samples to ObjC mirror type
                let objcSamples = frame.imuSamplesWindow.map { s -> IMUSampleObjC in
                    let o = IMUSampleObjC()
                    o.timestamp = s.timestamp
                    o.gyrX = s.gyroscope.x; o.gyrY = s.gyroscope.y; o.gyrZ = s.gyroscope.z
                    o.accX = s.accelerometer.x; o.accY = s.accelerometer.y; o.accZ = s.accelerometer.z
                    return o
                }
                imuCalibrator.addIMUSamples(objcSamples)
                detectedCount = Int(imuCalibrator.poseCount)
                statusMessage = "Poses collected: \(detectedCount) / \(requiredCount)"
            }
        }
    }

    // MARK: - Control

    func startCollection() {
        isCollecting = true
        // IMU is already running from startIMUDisplay(); no restart needed.
        statusMessage = "Collecting data…"
    }

    func stopCollection() {
        isCollecting = false
        // Keep IMU running so live readings remain visible after stopping.
        statusMessage = "Stopped. \(detectedCount) samples collected. Tap Calibrate."
    }

    // MARK: - IMU display helpers

    private func startIMUDisplay() {
        imuManager.onNewSample = { [weak self] sample in
            guard let self else { return }
            let now = CACurrentMediaTime()
            guard now - self.lastIMUDisplayTime >= Self.imuDisplayInterval else { return }
            self.lastIMUDisplayTime = now
            Task { @MainActor [weak self] in
                guard let self else { return }
                self.latestIMUSample = sample
                // Maintain a rolling 10-second history at the same ~20 Hz cadence.
                self.imuHistory.append(sample)
                let cutoff = sample.timestamp - 5.0
                if let dropCount = self.imuHistory.firstIndex(where: { $0.timestamp >= cutoff }), dropCount > 0 {
                    self.imuHistory.removeFirst(dropCount)
                }
            }
        }
        imuManager.start()
    }

    private func stopIMUDisplay() {
        imuManager.onNewSample = nil
        latestIMUSample = nil
        imuHistory = []
        imuManager.stop()
    }

    /// Capture the current camera frame and accumulate its corners for intrinsic calibration.
    func captureIntrinsicsFrame() {
        guard let frame = lastFrame else {
            statusMessage = "No frame available — point the camera at the board"
            return
        }
        let accepted = cameraCalibrator.processFrame(frame.cameraImage)
        if accepted {
            detectedCount = Int(cameraCalibrator.detectedFrameCount)
            let needed = requiredCount
            if detectedCount < needed {
                statusMessage = "Captured \(detectedCount) image\(detectedCount == 1 ? "" : "s") — need \(needed - detectedCount) more"
            } else {
                statusMessage = "Captured \(detectedCount) images — tap Calibrate when ready"
            }
        } else {
            statusMessage = "Board not detected — reposition and try again"
        }
    }

    func reset() {
        isCollecting   = false
        isCalibrating  = false
        totalFrameCount = 0
        detectedCount   = 0
        cameraResult    = nil
        imuResult       = nil
        detectionOverlay = nil
        arManager.previewView.updateDetectedPoints([])
        lastFrame        = nil
        statusMessage    = calibrationMode == .cameraIntrinsics
            ? "Ready — tap Capture to add images"
            : "Ready — press Start to collect data"

        stopIMUDisplay()
        cameraCalibrator.reset()
        imuCalibrator.reset()
        imuManager.reset()
        sensorSync.reset()
        arManager.reset()
        arManager.start()   // restart preview
        if calibrationMode == .imuExtrinsics {
            startIMUDisplay()
        }
    }

    func runCalibration() {
        isCalibrating = true
        statusMessage = "Running calibration…"

        // Capture mode and calibrators before leaving the main actor.
        let mode        = calibrationMode
        let camCalib    = cameraCalibrator
        let imuCalib    = imuCalibrator

        Task.detached(priority: .userInitiated) {
            switch mode {
            case .cameraIntrinsics:
                let result = camCalib.calibrate()
                await MainActor.run { [weak self] in
                    guard let self else { return }
                    if let r = result {
                        self.cameraResult = CameraCalibResultSwift(from: r)
                        self.saveCameraResult()
                        self.statusMessage =
                            String(format: "Calibrated ✓  RMS %.3f px  (%d frames) — capture more to refine",
                                   r.reprojectionError, r.framesUsed)
                    } else {
                        self.statusMessage = "Calibration failed — collect more frames"
                    }
                    self.isCalibrating = false
                }
            case .imuExtrinsics:
                let result = imuCalib.calibrate()
                await MainActor.run { [weak self] in
                    guard let self else { return }
                    if let r = result {
                        self.imuResult = IMUExtrinsicsResultSwift(from: r)
                        self.statusMessage = String(
                            format: "IMU extrinsics calibrated ✓  residual %.2f°  (%d pairs)",
                            r.meanRotationResidualDeg, r.pairsUsed)
                    } else {
                        self.statusMessage = "Calibration failed — move device more"
                    }
                    self.isCalibrating = false
                }
            }
        }
    }

    // MARK: - Helpers

    /// Build a 3×3 K matrix (as nested NSNumber arrays) from ARKit intrinsics.
    private func intrinsicsMatrix(
        from i: CameraIntrinsics
    ) -> [[NSNumber]] {
        [
            [NSNumber(value: Double(i.fx)), 0, NSNumber(value: Double(i.cx))],
            [0, NSNumber(value: Double(i.fy)), NSNumber(value: Double(i.cy))],
            [0, 0, 1]
        ]
    }

    /// Return the distortion coefficients from a previous camera calibration,
    /// or a zero vector if none is available yet.
    private func storedDistCoeffs() -> [NSNumber] {
        if let r = cameraResult {
            return r.distortionCoeffs.map { NSNumber(value: $0) }
        }
        return [0, 0, 0, 0, 0].map { NSNumber(value: $0) }
    }

    // MARK: - Persistence

    private static let calibrationFileName = "camera_calibration.json"

    private static var calibrationFileURL: URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent(calibrationFileName)
    }

    func saveCameraResult() {
        guard let result = cameraResult else {
            saveLoadMessage = "Nothing to save — run calibration first"
            return
        }
        do {
            let data = try JSONEncoder().encode(result)
            try data.write(to: Self.calibrationFileURL, options: .atomicWrite)
            saveLoadMessage = "Saved to Documents/\(Self.calibrationFileName)"
        } catch {
            saveLoadMessage = "Save failed: \(error.localizedDescription)"
        }
    }

    func loadCameraResult() {
        let url = Self.calibrationFileURL
        guard FileManager.default.fileExists(atPath: url.path) else {
            saveLoadMessage = "No saved calibration found"
            return
        }
        do {
            let data = try Data(contentsOf: url)
            let result = try JSONDecoder().decode(CameraCalibResultSwift.self, from: data)
            cameraResult = result
            saveLoadMessage = String(format: "Loaded — RMS %.3f px  (%d frames)",
                                     result.reprojectionError, result.framesUsed)
        } catch {
            saveLoadMessage = "Load failed: \(error.localizedDescription)"
        }
    }
}
