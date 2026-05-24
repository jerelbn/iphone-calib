import Foundation
import simd

// Monotonic timestamp in seconds, matching ARKit and CoreMotion clocks.
typealias Timestamp = Double

// MARK: - Raw sensor samples

struct IMUSample {
    let timestamp: Timestamp
    /// Angular velocity in rad/s (device body frame)
    let gyroscope: SIMD3<Double>
    /// Specific force in m/s² (gravity included, device body frame)
    let accelerometer: SIMD3<Double>
}

// MARK: - Synced frame

/// One camera frame together with the window of IMU samples collected since
/// the previous camera frame.
struct SyncedFrame {
    let timestamp: Timestamp
    /// YCbCr 4:2:0 full-range pixel buffer from ARFrame.
    let cameraImage: CVPixelBuffer
    /// ARKit estimated camera intrinsics for this frame.
    let intrinsics: CameraIntrinsics
    /// All IMU samples whose timestamps fall in (prev_frame_t, this_frame_t].
    let imuSamplesWindow: [IMUSample]
}

struct CameraIntrinsics {
    let fx: Float
    let fy: Float
    let cx: Float
    let cy: Float
    let imageWidth: Int
    let imageHeight: Int
}

// MARK: - Calibration modes

enum CalibrationMode: String, CaseIterable, Hashable {
    case cameraIntrinsics = "Camera Intrinsics"
}

// MARK: - Calibration results (Swift-side mirror types)

struct CameraCalibResultSwift: Codable {
    let cameraMatrix: [[Double]]   // 3×3
    let distortionCoeffs: [Double] // k1,k2,p1,p2,k3
    let reprojectionError: Double
    let framesUsed: Int
    /// Per-frame RMS reprojection error (pixels). One entry per calibration frame.
    let perFrameRMS: [Double]

    var fx: Double { cameraMatrix[0][0] }
    var fy: Double { cameraMatrix[1][1] }
    var cx: Double { cameraMatrix[0][2] }
    var cy: Double { cameraMatrix[1][2] }

    init(from objc: CameraCalibrationResult) {
        cameraMatrix     = objc.cameraMatrix.map { $0.map { $0.doubleValue } }
        distortionCoeffs = objc.distortionCoeffs.map { $0.doubleValue }
        reprojectionError = objc.reprojectionError
        framesUsed       = Int(objc.framesUsed)
        perFrameRMS      = (objc.perFrameRMS ?? []).map { $0.doubleValue }
    }
}


