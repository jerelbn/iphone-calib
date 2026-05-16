import Foundation
import Combine
import UIKit

/// Central state manager for the calibration app.
///
/// Owns the sensor managers, the ObjC++ calibrators, and drives the SwiftUI
/// view hierarchy through `@Published` properties.
@MainActor
final class CalibrationCoordinator: ObservableObject {

    // MARK: - Published UI state

    @Published var calibrationMode: CalibrationMode = .cameraIntrinsics
    @Published var isCollecting   = false
    @Published var isCalibrating  = false
    @Published var statusMessage  = "Ready — press Start to collect data"
    @Published var lidarAvailable = false

    /// Live ChArUco-detection preview image (updated at ~10 fps while collecting).
    @Published var detectionOverlay: UIImage?

    // Counters shown in StatusOverlayView
    @Published var totalFrameCount = 0
    @Published var detectedCount   = 0

    // Results
    @Published var cameraResult: CameraCalibResultSwift?
    @Published var imuResult:    IMUExtrinsicsResultSwift?

    var hasResults: Bool  { cameraResult != nil || imuResult != nil }
    var requiredCount: Int {
        calibrationMode == .cameraIntrinsics
            ? Int(cameraCalibrator.minFramesRequired)
            : Int(imuCalibrator.minPairsRequired)
    }
    var canCalibrate: Bool {
        !isCollecting && !isCalibrating && detectedCount >= requiredCount
    }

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
        lidarAvailable = arManager.supportsLiDAR
        setupSensorSync()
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
        guard isCollecting else { return }
        totalFrameCount += 1

        switch calibrationMode {

        case .cameraIntrinsics:
            let accepted = cameraCalibrator.processFrame(frame.cameraImage)
            if accepted {
                detectedCount = Int(cameraCalibrator.detectedFrameCount)
                statusMessage = "Detected \(detectedCount) / \(requiredCount) frames"
            }
            // Refresh detection overlay at ~10 fps
            if totalFrameCount % 6 == 0 {
                detectionOverlay = cameraCalibrator.annotatedPreview(fromFrame: frame.cameraImage)
            }

        case .imuExtrinsics:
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
        imuManager.start()
        statusMessage = "Collecting data…"
    }

    func stopCollection() {
        isCollecting = false
        detectionOverlay = nil
        statusMessage = "Stopped. \(detectedCount) samples collected. Tap Calibrate."
    }

    func reset() {
        isCollecting   = false
        isCalibrating  = false
        totalFrameCount = 0
        detectedCount   = 0
        cameraResult    = nil
        imuResult       = nil
        detectionOverlay = nil
        statusMessage   = "Ready — press Start to collect data"

        cameraCalibrator.reset()
        imuCalibrator.reset()
        imuManager.reset()
        sensorSync.reset()
        arManager.reset()
        arManager.start()   // restart preview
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
                        self.statusMessage =
                            String(format: "Done ✓  RMS %.4f px  (%d frames)",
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
                        self.statusMessage = "IMU extrinsics calibration complete ✓"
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
}
