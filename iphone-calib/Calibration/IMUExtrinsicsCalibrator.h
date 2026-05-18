#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

// ---------------------------------------------------------------------------
// IMU sample (Obj-C mirror of the Swift IMUSample struct)
// ---------------------------------------------------------------------------
@interface IMUSampleObjC : NSObject
@property (nonatomic, assign) double timestamp;
@property (nonatomic, assign) double gyrX, gyrY, gyrZ;    ///< rad/s
@property (nonatomic, assign) double accX, accY, accZ;    ///< m/s²
@end

// ---------------------------------------------------------------------------
// Calibration result
// ---------------------------------------------------------------------------
@interface IMUExtrinsicsResult : NSObject

/// 3×3 rotation matrix R_cam2imu:  v_imu = R_cam2imu * v_cam
@property (nonatomic, strong) NSArray<NSArray<NSNumber *> *> *rotation;

/// 3×1 translation (metres):  t_cam_in_imu = R_cam2imu * p_cam + translation
@property (nonatomic, strong) NSArray<NSNumber *> *translation;

/// Name of the hand-eye method used.
@property (nonatomic, copy) NSString *method;

/// Mean angular residual of the hand-eye equation (A·X = X·B) across all
/// motion pairs, expressed in degrees.  Lower is better; < 2° is excellent.
@property (nonatomic, assign) double meanRotationResidualDeg;

/// Number of relative-motion pairs that passed the excitation filter and were
/// used in the final hand-eye solve.
@property (nonatomic, assign) NSInteger pairsUsed;

@end

// ---------------------------------------------------------------------------
// Calibrator
// ---------------------------------------------------------------------------

/// Estimates the rigid-body transform between the camera and IMU frames using
/// OpenCV's cv::calibrateHandEye.
///
/// Workflow:
///   1. Simultaneously record camera board-poses (from ChArUco tracking) and
///      IMU samples while moving the device through varied motions.
///   2. Call -addCameraPoseRotation:translation:timestamp: for every frame
///      where a valid board pose was estimated.
///   3. Call -addIMUSamples: with the corresponding window of raw gyro data.
///   4. Call -calibrate once enough motion pairs are available.
@interface IMUExtrinsicsCalibrator : NSObject

/// Number of camera poses collected so far.
@property (nonatomic, assign, readonly) NSInteger poseCount;

/// Minimum number of relative-motion pairs required before -calibrate may run.
@property (nonatomic, assign) NSInteger minPairsRequired;

/// Add one camera board-pose (rotation matrix 3×3 + translation 3×1) with its
/// acquisition timestamp.
- (void)addCameraPoseRotation:(NSArray<NSArray<NSNumber *> *> *)R
                  translation:(NSArray<NSNumber *> *)t
                    timestamp:(double)timestamp;

/// Append raw IMU samples to the internal buffer.
- (void)addIMUSamples:(NSArray<IMUSampleObjC *> *)samples;

/// Run two-phase IMU-camera extrinsic calibration and return the result.
/// Phase 1: optimises all camera Pose3 nodes jointly using gtsam::ImuFactor
/// (body_P_sensor = Rx(π)) with board-detection priors — this smooths poses
/// using full IMU preintegration (both gyro and accelerometer, g=0).
/// Phase 2: runs Pose3 hand-eye optimisation on the refined poses, seeded
/// from the known Rx(180°) prior, to produce the final T_cam2imu extrinsic.
/// Returns nil when fewer than minPairsRequired pairs are available.
- (nullable IMUExtrinsicsResult *)calibrate;

/// Clear all accumulated data and reset counters.
- (void)reset;

@end

NS_ASSUME_NONNULL_END
