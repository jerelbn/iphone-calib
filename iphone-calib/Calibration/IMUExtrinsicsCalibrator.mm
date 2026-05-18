#import "IMUExtrinsicsCalibrator.h"

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

// Eigen is header-only; the Xcode HEADER_SEARCH_PATHS setting points to the
// Eigen/ directory at the repo root.
#include <Eigen/Dense>
#include <Eigen/SVD>

#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/CustomFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/base/numericalDerivative.h>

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

    const int n = (int)R_A.size();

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

    // -----------------------------------------------------------------------
    // MARK: - GTSAM nonlinear refinement on SO(3)
    // Tsai gives a good algebraic initial estimate; iterating on the full
    // rotation manifold with Levenberg-Marquardt minimises the true nonlinear
    // hand-eye residuals and produces a better-conditioned result.
    // -----------------------------------------------------------------------
    {
        // Helper: cv::Mat (3×3 CV_64F) → gtsam::Rot3
        auto toRot3 = [](const cv::Mat& R) {
            Eigen::Matrix3d m;
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    m(r, c) = R.at<double>(r, c);
            return gtsam::Rot3(m);
        };

        const gtsam::Key xKey = gtsam::Symbol('x', 0);

        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;

        // Seed with the Tsai estimate.
        gtsam::Rot3 X0 = toRot3(R_cam2imu);
        initial.insert(xKey, X0);

        // Soft prior — anchors the solution near the Tsai estimate when motion
        // pairs are noisy or under-constrained (σ ≈ 28°).
        graph.add(gtsam::PriorFactor<gtsam::Rot3>(
            xKey, X0,
            gtsam::noiseModel::Isotropic::Sigma(3, 0.5)));

        // One hand-eye constraint per motion pair.
        // Error: Logmap( R_A · X · R_B⁻¹ · X⁻¹ )  (zero when A·X = X·B)
        auto dataNoise = gtsam::noiseModel::Isotropic::Sigma(3, 0.05);  // ~3°
        for (int i = 0; i < n; i++) {
            gtsam::Rot3 RA = toRot3(R_A[i]);
            gtsam::Rot3 RB = toRot3(R_B[i]);

            auto errFn = [RA, RB, xKey](
                const gtsam::CustomFactor& /*cf*/,
                const gtsam::Values& values,
                const gtsam::JacobianVector* H) -> gtsam::Vector
            {
                const gtsam::Rot3 X = values.at<gtsam::Rot3>(xKey);
                auto f = [RA, RB](const gtsam::Rot3& x) -> gtsam::Vector3 {
                    return gtsam::Rot3::Logmap(
                        RA.compose(x).compose(RB.inverse()).compose(x.inverse()));
                };
                if (H && !H->empty())
                    (*const_cast<gtsam::JacobianVector*>(H))[0] =
                        gtsam::numericalDerivative11<gtsam::Vector3, gtsam::Rot3>(f, X);
                return f(X);
            };
            graph.add(gtsam::CustomFactor(dataNoise, {xKey}, errFn));
        }

        try {
            gtsam::LevenbergMarquardtOptimizer opt(graph, initial);
            gtsam::Values refined = opt.optimize();
            gtsam::Matrix3 R_mat = refined.at<gtsam::Rot3>(xKey).matrix();
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    R_cam2imu.at<double>(r, c) = R_mat(r, c);
        } catch (const std::exception& e) {
            NSLog(@"[IMUExtrinsicsCalibrator] GTSAM refinement failed: %s – using Tsai result",
                  e.what());
        }
    }

    // Refine translation using Eigen least-squares:
    // For each motion pair i: t_A_i = R_cam2imu * t_B_i + (I - R_A_i) * t_cam2imu
    // => (I - R_A_i) * t_cam2imu = t_A_i - R_cam2imu * t_B_i
    // Stack equations and solve with SVD.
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

    // Compute mean rotation residual: how well A·X = X·B holds for each pair.
    // R_err = R_A[i] · R_cam2imu · R_B[i]ᵀ · R_cam2imuᵀ  (should be identity)
    double sumResidDeg = 0.0;
    for (int i = 0; i < n; i++) {
        cv::Mat R_err = R_A[i] * R_cam2imu * R_B[i].t() * R_cam2imu.t();
        cv::Mat rvec_err;
        cv::Rodrigues(R_err, rvec_err);
        sumResidDeg += cv::norm(rvec_err) * (180.0 / M_PI);
    }
    result.meanRotationResidualDeg = sumResidDeg / n;
    result.pairsUsed = n;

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
    result.method = @"Tsai+GTSAM+EigenLS";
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
