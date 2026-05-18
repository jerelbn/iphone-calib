#import "IMUExtrinsicsCalibrator.h"

#include <opencv2/core.hpp>

// Eigen is header-only; the Xcode HEADER_SEARCH_PATHS setting points to the
// Eigen/ directory at the repo root.
#include <Eigen/Dense>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/ImuFactor.h>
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
// MARK: - IMU preintegration (rotation)
// ---------------------------------------------------------------------------

/// Preintegrate IMU samples in [t_start, t_end] using GTSAM PreintegratedImuMeasurements
/// and return the incremental rotation deltaRij.
static gtsam::Rot3 preintegrateRotation(
    const std::vector<IMUSampleObjC *>& allSamples,
    double t_start, double t_end,
    const boost::shared_ptr<gtsam::PreintegrationParams>& params)
{
    // Binary-search for the window [t_start, t_end] (samples are sorted).
    auto cmpLo = [](IMUSampleObjC *s, double t) { return s.timestamp < t; };
    auto cmpHi = [](double t, IMUSampleObjC *s) { return t < s.timestamp; };
    auto beg = std::lower_bound(allSamples.begin(), allSamples.end(), t_start, cmpLo);
    auto end = std::upper_bound(allSamples.begin(), allSamples.end(), t_end,   cmpHi);

    if (std::distance(beg, end) < 2)
        return gtsam::Rot3();  // identity — not enough samples

    gtsam::PreintegratedImuMeasurements pim(params, gtsam::imuBias::ConstantBias());
    for (auto it = beg; std::next(it) != end; ++it) {
        const double dt = (*std::next(it)).timestamp - (*it).timestamp;
        if (dt <= 0.0) continue;
        const gtsam::Vector3 acc ((*it).accX,  (*it).accY,  (*it).accZ);
        const gtsam::Vector3 gyro((*it).gyrX,  (*it).gyrY,  (*it).gyrZ);
        pim.integrateMeasurement(acc, gyro, dt);
    }
    return pim.deltaRij();
}

// ---------------------------------------------------------------------------
// MARK: - Calibration
// ---------------------------------------------------------------------------

- (nullable IMUExtrinsicsResult *)calibrate {
    const int nPoses = (int)_R_board2cam.size();
    if (nPoses < _minPairsRequired + 1) return nil;

    // Binary-search helpers (samples are kept sorted).
    auto cmpLo = [](IMUSampleObjC *s, double t) { return s.timestamp < t; };
    auto cmpHi = [](double t, IMUSampleObjC *s) { return t < s.timestamp; };

    // Key helpers
    auto P = [](int i) -> gtsam::Key { return gtsam::Symbol('p', i); };
    auto V = [](int i) -> gtsam::Key { return gtsam::Symbol('v', i); };
    const gtsam::Key bKey = gtsam::Symbol('b', 0);
    const gtsam::Key xKey = gtsam::Symbol('x', 0);

    // Helper: cv::Mats → Pose3 (board→camera)
    auto toPose3 = [&](int i) {
        Eigen::Matrix3d Rm; Eigen::Vector3d tm;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) Rm(r,c) = _R_board2cam[i].at<double>(r,c);
            tm(r) = _t_board2cam[i].at<double>(r, 0);
        }
        return gtsam::Pose3(gtsam::Rot3(Rm), gtsam::Point3(tm));
    };

    // -----------------------------------------------------------------------
    // MARK: - Phase 1 — Camera pose graph with ImuFactor
    //
    // Variables : {Pose3 cam_pose[i], Vector3 vel[i], imuBias bias}
    // Body frame : camera.   Sensor frame : IMU.
    // body_P_sensor = Pose3(Rx(π), 0) — known rotation prior (Rx(π) is self-
    //                 inverse so body_P_sensor = X_known = X_known^{-1}).
    // g = 0 avoids gravity-direction ambiguity in the board/world frame.
    // Camera priors from board detection anchor absolute pose; ImuFactor
    // constrains inter-frame consistency via full preintegration.
    // -----------------------------------------------------------------------
    auto pgParams = boost::make_shared<gtsam::PreintegrationParams>(
        gtsam::Vector3::Zero());  // g = 0
    pgParams->setGyroscopeCovariance(Eigen::Matrix3d::Identity() * 1e-4);
    pgParams->setAccelerometerCovariance(Eigen::Matrix3d::Identity() * 1e-2);
    pgParams->setIntegrationCovariance(Eigen::Matrix3d::Identity() * 1e-8);
    pgParams->setBodyPSensor(                                     // IMU in camera body frame
        gtsam::Pose3(gtsam::Rot3::Rx(M_PI), gtsam::Point3::Zero()));

    gtsam::NonlinearFactorGraph pgGraph;
    gtsam::Values               pgInitial;

    const gtsam::imuBias::ConstantBias zeroBias;
    const gtsam::Vector3               zeroVel = gtsam::Vector3::Zero();

    // Bias prior (zero-mean, loose).
    pgInitial.insert(bKey, zeroBias);
    pgGraph.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(
        bKey, zeroBias,
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << 1e-3, 1e-3, 1e-3, 1e-2, 1e-2, 1e-2).finished())));

    // Initial velocity prior (quasi-static assumption).
    pgInitial.insert(V(0), zeroVel);
    pgGraph.add(gtsam::PriorFactor<gtsam::Vector3>(
        V(0), zeroVel,
        gtsam::noiseModel::Isotropic::Sigma(3, 0.1)));

    // Camera pose prior noise: ~0.6° rotation, ~5 mm position.
    auto camNoise = gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector6() << 0.01, 0.01, 0.01, 0.005, 0.005, 0.005).finished());

    for (int i = 0; i < nPoses; i++) {
        // T_WC_i = camera body pose in world (board) frame.
        // C_i = Pose3(R_board2cam, t_board2cam) maps board→camera,
        // so T_WC_i = C_i.inverse() places the camera in board-world.
        const gtsam::Pose3 T_WC_i = toPose3(i).inverse();
        pgInitial.insert(P(i), T_WC_i);
        pgGraph.add(gtsam::PriorFactor<gtsam::Pose3>(P(i), T_WC_i, camNoise));

        if (i > 0) {
            pgInitial.insert(V(i), zeroVel);

            // Preintegrate IMU samples in (t_{i-1}, t_i] in camera body frame
            // (body_P_sensor handles the IMU→camera rotation).
            gtsam::PreintegratedImuMeasurements pim(pgParams, zeroBias);
            auto beg = std::lower_bound(_imuSamples.begin(), _imuSamples.end(),
                                        _poseTimestamps[i-1], cmpLo);
            auto end = std::upper_bound(_imuSamples.begin(), _imuSamples.end(),
                                        _poseTimestamps[i],   cmpHi);
            for (auto it = beg; std::next(it) != end; ++it) {
                const double dt = (*std::next(it)).timestamp - (*it).timestamp;
                if (dt <= 0.0) continue;
                pim.integrateMeasurement(
                    gtsam::Vector3((*it).accX, (*it).accY, (*it).accZ),
                    gtsam::Vector3((*it).gyrX, (*it).gyrY, (*it).gyrZ), dt);
            }
            pgGraph.add(gtsam::ImuFactor(P(i-1), V(i-1), P(i), V(i), bKey, pim));
        }
    }

    // Optimize — falls back to raw board poses on failure.
    std::vector<gtsam::Pose3> refinedCamPoses(nPoses);
    try {
        gtsam::Values pgResult =
            gtsam::LevenbergMarquardtOptimizer(pgGraph, pgInitial).optimize();
        for (int i = 0; i < nPoses; i++)
            refinedCamPoses[i] = pgResult.at<gtsam::Pose3>(P(i));
    } catch (const std::exception& e) {
        NSLog(@"[IMUExtrinsicsCalibrator] Pose graph failed: %s – using raw detections",
              e.what());
        for (int i = 0; i < nPoses; i++)
            refinedCamPoses[i] = toPose3(i).inverse();
    }

    // -----------------------------------------------------------------------
    // MARK: - Phase 2 — Pose3 hand-eye on refined camera poses
    //
    // A = IMU relative rotation (raw sensor frame, no body_P_sensor)
    // B = camera relative Pose3 derived from refined T_WC poses
    // X = T_cam2imu  (Pose3, SE(3) manifold), seeded from Rx(π)
    //
    // Error per pair:  Logmap6( A · X · B⁻¹ · X⁻¹ )  → 0 when A·X = X·B
    // -----------------------------------------------------------------------
    auto heParams = boost::make_shared<gtsam::PreintegrationParams>(
        gtsam::Vector3::Zero());  // g = 0, raw IMU frame
    heParams->setGyroscopeCovariance(Eigen::Matrix3d::Identity() * 1e-4);
    heParams->setAccelerometerCovariance(Eigen::Matrix3d::Identity() * 1e-2);
    heParams->setIntegrationCovariance(Eigen::Matrix3d::Identity() * 1e-8);
    // No body_P_sensor → deltaRij is in the raw IMU sensor frame.

    std::vector<gtsam::Rot3>  gRA;
    std::vector<gtsam::Pose3> gB;

    for (int i = 0; i + 1 < nPoses; i++) {
        // Camera relative motion from refined world poses.
        // C_i = T_WC_i^{-1} (board→camera).
        // B_i = C_{i+1} · C_i^{-1} = relative camera motion (board-fixed ref).
        const gtsam::Pose3 B_i =
            refinedCamPoses[i+1].inverse().compose(refinedCamPoses[i]);

        // IMU relative rotation in IMU sensor frame.
        const gtsam::Rot3 RA =
            preintegrateRotation(_imuSamples, _poseTimestamps[i],
                                 _poseTimestamps[i+1], heParams);

        // Excitation filter: skip near-zero motions (< ~3°).
        if (gtsam::Rot3::Logmap(B_i.rotation()).norm() < 0.05) continue;
        if (gtsam::Rot3::Logmap(RA).norm()               < 0.05) continue;

        gRA.push_back(RA);
        gB.push_back(B_i);
    }

    const int n = (int)gRA.size();
    if (n < _minPairsRequired) return nil;

    gtsam::NonlinearFactorGraph heGraph;
    gtsam::Values               heInitial;

    const gtsam::Pose3 X0(gtsam::Rot3::Rx(M_PI), gtsam::Point3(0, 0, 0));
    heInitial.insert(xKey, X0);

    // Prior: tight rotation (known ~Rx(180°), σ ≈ 6°), loose translation.
    heGraph.add(gtsam::PriorFactor<gtsam::Pose3>(
        xKey, X0,
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << 0.1, 0.1, 0.1, 0.5, 0.5, 0.5).finished())));

    auto dataNoise = gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector6() << 0.05, 0.05, 0.05, 0.1, 0.1, 0.1).finished());

    for (int i = 0; i < n; i++) {
        const gtsam::Pose3 A_i(gRA[i], gtsam::Point3::Zero());
        const gtsam::Pose3 B_i = gB[i];

        auto errFn = [A_i, B_i, xKey](
            const gtsam::CustomFactor& /*cf*/,
            const gtsam::Values& values,
            const gtsam::JacobianVector* H) -> gtsam::Vector
        {
            const gtsam::Pose3 X = values.at<gtsam::Pose3>(xKey);
            auto f = [A_i, B_i](const gtsam::Pose3& x) -> gtsam::Vector6 {
                return gtsam::Pose3::Logmap(
                    A_i.compose(x).compose(B_i.inverse()).compose(x.inverse()));
            };
            if (H && !H->empty())
                (*const_cast<gtsam::JacobianVector*>(H))[0] =
                    gtsam::numericalDerivative11<gtsam::Vector6, gtsam::Pose3>(f, X);
            return f(X);
        };
        heGraph.add(gtsam::CustomFactor(dataNoise, {xKey}, errFn));
    }

    gtsam::Pose3 X_opt = X0;
    try {
        X_opt = gtsam::LevenbergMarquardtOptimizer(heGraph, heInitial)
                    .optimize().at<gtsam::Pose3>(xKey);
    } catch (const std::exception& e) {
        NSLog(@"[IMUExtrinsicsCalibrator] Hand-eye optimisation failed: %s – using Rx(π)",
              e.what());
    }

    // -----------------------------------------------------------------------
    // MARK: - Build result
    // -----------------------------------------------------------------------
    IMUExtrinsicsResult *result = [[IMUExtrinsicsResult alloc] init];

    // Mean rotation residual of the hand-eye equation.
    double sumResidDeg = 0.0;
    for (int i = 0; i < n; i++) {
        const gtsam::Rot3 err =
            gRA[i].compose(X_opt.rotation())
                  .compose(gB[i].rotation().inverse())
                  .compose(X_opt.rotation().inverse());
        sumResidDeg += gtsam::Rot3::Logmap(err).norm() * (180.0 / M_PI);
    }
    result.meanRotationResidualDeg = sumResidDeg / n;
    result.pairsUsed = n;

    const gtsam::Matrix3 R_mat = X_opt.rotation().matrix();
    const gtsam::Vector3 t_vec = X_opt.translation();

    NSMutableArray<NSArray<NSNumber *> *> *rotArr = [NSMutableArray array];
    for (int r = 0; r < 3; r++) {
        NSMutableArray<NSNumber *> *row = [NSMutableArray array];
        for (int c = 0; c < 3; c++) [row addObject:@(R_mat(r,c))];
        [rotArr addObject:row];
    }
    result.rotation = rotArr;

    NSMutableArray<NSNumber *> *transArr = [NSMutableArray array];
    for (int i = 0; i < 3; i++) [transArr addObject:@(t_vec(i))];
    result.translation = transArr;
    result.method = @"PoseGraph-ImuFactor+HandEye-Pose3";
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
