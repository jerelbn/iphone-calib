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

    @Published var showIMUDisplay: Bool = false {
        didSet {
            if showIMUDisplay {
                startIMUDisplay()
            } else {
                stopIMUDisplay()
            }
        }
    }
    @Published var isCalibrating  = false
    @Published var statusMessage  = "Ready — tap Capture to add images"

    // Counters shown in StatusOverlayView
    @Published var totalFrameCount = 0
    @Published var detectedCount   = 0

    // Results
    @Published var cameraResult: CameraCalibResultSwift?

    /// Transient message shown after a save/load operation.
    @Published var saveLoadMessage: String?

    /// Latest IMU sample, throttled to ~20 Hz for display during collection.
    @Published var latestIMUSample: IMUSample?
    /// Rolling 10-second history of IMU samples (same ~20 Hz cadence) for the history plot.
    @Published var imuHistory: [IMUSample] = []

    var hasResults: Bool  { cameraResult != nil }
    var requiredCount: Int { Int(cameraCalibrator.minFramesRequired) }
    var canCalibrate: Bool { !isCalibrating && detectedCount >= requiredCount }

    // MARK: - Internal frame cache

    private var lastFrame: SyncedFrame?
    /// Serial queue for all OpenCV calibrator calls — keeps CameraCalibrator single-threaded.
    private let detectionQueue = DispatchQueue(label: "com.iphone-calib.detection", qos: .userInitiated)
    /// True while a background detection is in flight; incoming frames are dropped until it completes.
    private var detectionInFlight = false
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
        lastFrame = frame
        totalFrameCount += 1
        // Drop frame if the previous detection hasn't finished yet.
        guard !detectionInFlight else { return }
        detectionInFlight = true
        let pixelBuffer = frame.cameraImage
        let calibrator = cameraCalibrator
        let previewView = arManager.previewView
        detectionQueue.async {
            let points = calibrator
                .detectedNormalizedPoints(fromFrame: pixelBuffer)
                .map(\.cgPointValue)
            DispatchQueue.main.async { [weak self] in
                self?.detectionInFlight = false
                previewView.updateDetectedPoints(points)
            }
        }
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
        let pixelBuffer = frame.cameraImage
        let calibrator = cameraCalibrator
        detectionQueue.async {
            let accepted = calibrator.processFrame(pixelBuffer)
            let count = Int(calibrator.detectedFrameCount)
            DispatchQueue.main.async { [weak self] in
                guard let self else { return }
                if accepted {
                    self.detectedCount = count
                    let needed = self.requiredCount
                    if self.detectedCount < needed {
                        self.statusMessage = "Captured \(self.detectedCount) image\(self.detectedCount == 1 ? "" : "s") — need \(needed - self.detectedCount) more"
                    } else {
                        self.statusMessage = "Captured \(self.detectedCount) images — tap Calibrate when ready"
                    }
                } else {
                    self.statusMessage = "Board not detected — reposition and try again"
                }
            }
        }
    }

    func reset() {
        isCalibrating  = false
        totalFrameCount = 0
        detectedCount   = 0
        cameraResult    = nil
        arManager.previewView.updateDetectedPoints([])
        lastFrame        = nil
        statusMessage = "Ready — tap Capture to add images"

        cameraCalibrator.reset()
        imuManager.reset()
        sensorSync.reset()
        arManager.reset()
        arManager.start()   // restart preview
    }

    func runCalibration() {
        isCalibrating = true
        statusMessage = "Running calibration…"

        let camCalib = cameraCalibrator

        Task.detached(priority: .userInitiated) {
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
        }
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
