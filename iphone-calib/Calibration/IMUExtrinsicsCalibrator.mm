#import "IMUExtrinsicsCalibrator.h"

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

// Eigen is header-only; the Xcode HEADER_SEARCH_PATHS setting points to the
// Eigen/ directory at the repo root.
#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <vector>

static const int kDefaultMinPairs = 30;

// ---------------------------------------------------------------------------
@implementation IMUSampleObjC
@end

@implementation IMUExtrinsicsResult
@end

// ---------------------------------------------------------------------------
@interface IMUExtrinsicsCalibrator ()
@property (nonatomic, assign) NSInteger poseCount;
@end

@implementation IMUExtrinsicsCalibrator {
    // Per-frame board poses in the camera frame (board → camera transform).
    std::vector<cv::Mat> _R_board2cam;   // 3×3 CV_64F
    std::vector<cv::Mat> _t_board2cam;   // 3×1 CV_64F
    std::vector<double>  _poseTimestamps;

    // All raw IMU samples (merged from every -addIMUSamples: call).
    std::vector<IMUSampleObjC *> _imuSamples;
}

// ---------------------------------------------------------------------------
- (instancetype)init {
    self = [super init];
    if (self) {
        _poseCount       = 0;
        _minPairsRequired = kDefaultMinPairs;
    }
    return self;
}

// ---------------------------------------------------------------------------
// MARK: - Data ingestion
// ---------------------------------------------------------------------------

- (void)addCameraPoseRotation:(NSArray<NSArray<NSNumber *> *> *)R_arr
                  translation:(NSArray<NSNumber *> *)t_arr
                    timestamp:(double)timestamp {
    cv::Mat R(3, 3, CV_64F), t(3, 1, CV_64F);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            R.at<double>(r, c) = [R_arr[r][c] doubleValue];
    for (int i = 0; i < 3; i++)
        t.at<double>(i, 0) = [t_arr[i] doubleValue];

    _R_board2cam.push_back(R);
    _t_board2cam.push_back(t);
    _poseTimestamps.push_back(timestamp);
    _poseCount = (NSInteger)_R_board2cam.size();
}

- (void)addIMUSamples:(NSArray<IMUSampleObjC *> *)samples {
    for (IMUSampleObjC *s in samples)
        _imuSamples.push_back(s);
    // Keep samples sorted by timestamp for fast range queries.
    std::sort(_imuSamples.begin(), _imuSamples.end(),
              [](IMUSampleObjC *a, IMUSampleObjC *b){
                  return a.timestamp < b.timestamp;
              });
}

// ---------------------------------------------------------------------------
// MARK: - Gyroscope integration
// ---------------------------------------------------------------------------

/// Integrate gyroscope samples in [t_start, t_end] using the trapezoidal rule
/// and return the incremental rotation matrix (3×3, CV_64F).
- (cv::Mat)integrateGyroFrom:(double)t_start to:(double)t_end {
    // Collect samples in window (already sorted).
    std::vector<IMUSampleObjC *> window;
    for (IMUSampleObjC *s : _imuSamples) {
        if (s.timestamp >= t_start && s.timestamp <= t_end)
            window.push_back(s);
    }
    if (window.size() < 2)
        return cv::Mat::eye(3, 3, CV_64F);

    cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
    for (size_t i = 1; i < window.size(); i++) {
        const double dt = window[i].timestamp - window[i-1].timestamp;
        if (dt <= 0.0) continue;
        // Mid-point angular velocity
        const double wx = (window[i].gyrX + window[i-1].gyrX) * 0.5 * dt;
        const double wy = (window[i].gyrY + window[i-1].gyrY) * 0.5 * dt;
        const double wz = (window[i].gyrZ + window[i-1].gyrZ) * 0.5 * dt;

        cv::Mat rvec = (cv::Mat_<double>(3,1) << wx, wy, wz);
        cv::Mat dR;
        cv::Rodrigues(rvec, dR);
        R = R * dR;
    }
    return R;
}

// ---------------------------------------------------------------------------
// MARK: - Calibration
// ---------------------------------------------------------------------------

- (nullable IMUExtrinsicsResult *)calibrate {
    const int nPoses = (int)_R_board2cam.size();
    if (nPoses < _minPairsRequired + 1) return nil;

    // Build relative-motion pairs for hand-eye calibration.
    //
    // Hand-eye convention used here:
    //   A  = relative motion of the "gripper"  → integrated IMU rotation
    //   B  = relative motion of the "target"   → relative camera board-pose
    //
    // cv::calibrateHandEye solves:  A * X = X * B
    // where X = R_cam2imu (the camera-to-IMU rotation).
    std::vector<cv::Mat> R_A, t_A;   // IMU (gripper) relative motions
    std::vector<cv::Mat> R_B, t_B;   // camera (target) relative motions

    for (int i = 0; i + 1 < nPoses; i++) {
        // Camera relative rotation:  R_i+1 * R_i^T
        cv::Mat R_cam_rel = _R_board2cam[i+1] * _R_board2cam[i].t();
        cv::Mat t_cam_rel = _t_board2cam[i+1] - R_cam_rel * _t_board2cam[i];

        // IMU relative rotation from gyro integration
        cv::Mat R_imu_rel = [self integrateGyroFrom:_poseTimestamps[i]
                                                 to:_poseTimestamps[i+1]];

        // Filter out near-zero rotations (insufficient excitation).
        cv::Mat rvec_cam, rvec_imu;
        cv::Rodrigues(R_cam_rel, rvec_cam);
        cv::Rodrigues(R_imu_rel, rvec_imu);
        const double angle_cam = cv::norm(rvec_cam);
        const double angle_imu = cv::norm(rvec_imu);
        if (angle_cam < 0.05 || angle_imu < 0.05) continue;  // < ~3°, skip

        R_A.push_back(R_imu_rel);
        t_A.push_back(cv::Mat::zeros(3, 1, CV_64F));   // gyro only → no translation
        R_B.push_back(R_cam_rel);
        t_B.push_back(t_cam_rel);
    }

    if ((int)R_A.size() < _minPairsRequired) return nil;

    cv::Mat R_cam2imu, t_cam2imu;
    try {
        cv::calibrateHandEye(
            R_A, t_A,
            R_B, t_B,
            R_cam2imu, t_cam2imu,
            cv::CALIB_HAND_EYE_TSAI
        );
    } catch (const cv::Exception &e) {
        NSLog(@"[IMUExtrinsicsCalibrator] calibrateHandEye failed: %s", e.what());
        return nil;
    }

    // Refine translation using Eigen least-squares:
    // For each motion pair i: t_A_i = R_cam2imu * t_B_i + (I - R_A_i) * t_cam2imu
    // => (I - R_A_i) * t_cam2imu = t_A_i - R_cam2imu * t_B_i
    // Stack equations and solve with SVD.
    const int n = (int)R_A.size();
    Eigen::MatrixXd M(3*n, 3);
    Eigen::VectorXd b_vec(3*n);

    Eigen::Matrix3d R_x;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            R_x(r,c) = R_cam2imu.at<double>(r,c);

    for (int i = 0; i < n; i++) {
        Eigen::Matrix3d Ra, Rb;
        Eigen::Vector3d ta, tb;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                Ra(r,c) = R_A[i].at<double>(r,c);
                Rb(r,c) = R_B[i].at<double>(r,c);
            }
            ta(r) = t_A[i].at<double>(r,0);
            tb(r) = t_B[i].at<double>(r,0);
        }
        M.block<3,3>(3*i, 0) = Eigen::Matrix3d::Identity() - Ra;
        b_vec.segment<3>(3*i) = ta - R_x * tb;
    }

    // Solve M * t = b_vec (overdetermined, least-squares via SVD)
    Eigen::Vector3d t_refined = M.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV)
                                  .solve(b_vec);

    // If gyro-only t_A is all zeros, the translation will be poorly conditioned;
    // fall back to the OpenCV estimate in that case.
    const bool use_refined = (t_refined.norm() < 0.5);  // sanity: < 50 cm
    for (int i = 0; i < 3; i++) {
        t_cam2imu.at<double>(i, 0) = use_refined
            ? t_refined(i)
            : t_cam2imu.at<double>(i, 0);
    }

    // Build result
    IMUExtrinsicsResult *result = [[IMUExtrinsicsResult alloc] init];

    NSMutableArray<NSArray<NSNumber *> *> *rotArr = [NSMutableArray array];
    for (int r = 0; r < 3; r++) {
        NSMutableArray<NSNumber *> *row = [NSMutableArray array];
        for (int c = 0; c < 3; c++) [row addObject:@(R_cam2imu.at<double>(r,c))];
        [rotArr addObject:row];
    }
    result.rotation = rotArr;

    NSMutableArray<NSNumber *> *transArr = [NSMutableArray array];
    for (int i = 0; i < 3; i++) [transArr addObject:@(t_cam2imu.at<double>(i,0))];
    result.translation = transArr;
    result.method = @"Tsai + Eigen LS";
    return result;
}

// ---------------------------------------------------------------------------
- (void)reset {
    _R_board2cam.clear();
    _t_board2cam.clear();
    _poseTimestamps.clear();
    _imuSamples.clear();
    _poseCount = 0;
}

@end
