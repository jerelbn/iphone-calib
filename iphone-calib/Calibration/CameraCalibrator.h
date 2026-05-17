#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <AVFoundation/AVFoundation.h>

NS_ASSUME_NONNULL_BEGIN

// ---------------------------------------------------------------------------
// Result type returned after successful calibration.
// ---------------------------------------------------------------------------
@interface CameraCalibrationResult : NSObject

/// 3×3 camera matrix [[fx,0,cx],[0,fy,cy],[0,0,1]] as nested NSNumber arrays.
@property (nonatomic, strong) NSArray<NSArray<NSNumber *> *> *cameraMatrix;

/// Distortion coefficients [k1, k2, p1, p2, k3].
@property (nonatomic, strong) NSArray<NSNumber *> *distortionCoeffs;

/// RMS re-projection error in pixels.
@property (nonatomic, assign) double reprojectionError;

/// Number of frames that contributed to the calibration solve.
@property (nonatomic, assign) NSInteger framesUsed;

/// Per-frame RMS reprojection error (one value per frame, in pixels).
@property (nonatomic, strong) NSArray<NSNumber *> *perFrameRMS;

@end

// ---------------------------------------------------------------------------
// Board pose returned from estimatePose.
// ---------------------------------------------------------------------------
@interface BoardPose : NSObject
/// Rotation vector (Rodrigues, 3 components).
@property (nonatomic, strong) NSArray<NSNumber *> *rvec;
/// Translation vector in metres (3 components).
@property (nonatomic, strong) NSArray<NSNumber *> *tvec;
/// 3×3 rotation matrix derived from rvec.
@property (nonatomic, strong) NSArray<NSArray<NSNumber *> *> *rotationMatrix;
@end

// ---------------------------------------------------------------------------
// Main calibrator class.
// ---------------------------------------------------------------------------

/// Accumulates ChArUco board detections from CVPixelBuffer frames and
/// computes camera intrinsics via a Levenberg-Marquardt nonlinear
/// least-squares solver that jointly optimises intrinsics (fx, fy, cx, cy,
/// k1, k2, p1, p2, k3) and per-frame poses to minimise reprojection error.
///
/// Board parameters (print at physical size):
///   Dictionary : DICT_4X4_50
///   Squares    : 5 × 7
///   Square len : 0.035 m  (35 mm) — board is 175 × 245 mm, fits US Letter 8.5"×11"
///   Marker len : 0.025 m  (25 mm)
@interface CameraCalibrator : NSObject

/// Number of frames in which a valid board was detected (≥ 6 corners).
@property (nonatomic, assign, readonly) NSInteger detectedFrameCount;

/// Minimum number of detected frames before calibration can be run.
@property (nonatomic, assign, readonly) NSInteger minFramesRequired;

// ── Data collection ─────────────────────────────────────────────────────────

/// Attempt to detect the ChArUco board in the given pixel buffer.
/// @return YES if at least 6 corners were found and the frame was accepted.
- (BOOL)processFrame:(CVPixelBufferRef)pixelBuffer;

// ── Calibration ─────────────────────────────────────────────────────────────

/// Run nonlinear least-squares (Levenberg-Marquardt) with all accumulated
/// corner sets. Returns nil when fewer than minFramesRequired frames were detected.
- (nullable CameraCalibrationResult *)calibrate;

// ── Pose estimation (for IMU extrinsics mode) ────────────────────────────────

/// Detect the board and estimate its 6-DOF pose using the supplied camera
/// parameters. Returns nil if detection fails or fewer than 4 corners found.
- (nullable BoardPose *)estimatePoseInFrame:(CVPixelBufferRef)pixelBuffer
                               cameraMatrix:(NSArray<NSArray<NSNumber *> *> *)K
                                 distCoeffs:(NSArray<NSNumber *> *)d;

// ── Utilities ────────────────────────────────────────────────────────────────

/// Returns an annotated RGBA UIImage with detected markers / corners drawn.
- (nullable UIImage *)annotatedPreviewFromFrame:(CVPixelBufferRef)pixelBuffer;

/// Returns detected ChArUco corners as normalized points (x,y in [0,1])
/// in the raw frame coordinate system.
- (NSArray<NSValue *> *)detectedNormalizedPointsFromFrame:(CVPixelBufferRef)pixelBuffer;

/// Discard all accumulated data and reset counters.
- (void)reset;

@end

NS_ASSUME_NONNULL_END
