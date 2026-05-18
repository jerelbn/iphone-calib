#import "CameraCalibrator.h"

// OpenCV 4.7+ moved the ArUco/ChArUco API into <opencv2/objdetect/>.
// Earlier builds kept it in <opencv2/aruco/>.
#if __has_include(<opencv2/objdetect/charuco_detector.hpp>)
#  include <opencv2/objdetect/charuco_detector.hpp>
#  include <opencv2/objdetect/aruco_detector.hpp>
#else
#  include <opencv2/aruco/charuco.hpp>
#endif

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>

#include <Eigen/Dense>
#include <cmath>

// ---------------------------------------------------------------------------
// MARK: - GTSAM camera calibration
// ---------------------------------------------------------------------------
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdocumentation"
#pragma clang diagnostic ignored "-Wundef"
#pragma clang diagnostic ignored "-Wunused-parameter"
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtParams.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Symbol.h>
#pragma clang diagnostic pop

// ---------------------------------------------------------------------------
// MARK: - GTSAM-based camera calibration
//
// Parameter vector layout (shared between pose initialisation and result read-back)
//   [0]     fx
//   [1]     fy
//   [2]     cx
//   [3]     cy
//   [4..7]  k1, k2, p1, p2  (Cal3DS2 distortion; no k3)
//   [8]     0.0  (reserved; was k3)
//   [9+6i .. 9+6i+5]  rx,ry,rz, tx,ty,tz  for frame i  (OpenCV Rodrigues / world-to-cam)
// ---------------------------------------------------------------------------

/// Factor: reprojection error for a single 2-D corner with known 3-D board position.
class CalibrationFactor
    : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Cal3DS2>
{
    gtsam::Point3 worldPt_;
    gtsam::Point2 observed_;

public:
    CalibrationFactor(gtsam::Key poseKey, gtsam::Key calKey,
                      const gtsam::Point3 &pt, const gtsam::Point2 &obs,
                      const gtsam::SharedNoiseModel &model)
        : gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Cal3DS2>(
              model, poseKey, calKey),
          worldPt_(pt), observed_(obs) {}

    gtsam::Vector evaluateError(
        const gtsam::Pose3    &pose,
        const gtsam::Cal3DS2  &cal,
        boost::optional<gtsam::Matrix &> H1 = boost::none,
        boost::optional<gtsam::Matrix &> H2 = boost::none) const override
    {
        // DimK for Cal3DS2 = 9
        static constexpr int DimK = gtsam::Cal3DS2::dimension;

        gtsam::PinholeCamera<gtsam::Cal3DS2> cam(pose, cal);
        try {
            if (H1 || H2) {
                Eigen::Matrix<double, 2, 6>    Dp;
                Eigen::Matrix<double, 2, DimK> Dc;
                gtsam::Point2 proj = cam.project(
                    worldPt_,
                    H1 ? gtsam::OptionalJacobian<2,6>(Dp)    : gtsam::OptionalJacobian<2,6>(),
                    gtsam::OptionalJacobian<2,3>(),           // Dpoint: fixed board point
                    H2 ? gtsam::OptionalJacobian<2,DimK>(Dc) : gtsam::OptionalJacobian<2,DimK>());
                if (H1) { H1->resize(2, 6);    *H1 = Dp; }
                if (H2) { H2->resize(2, DimK); *H2 = Dc; }
                return proj - observed_;
            } else {
                return cam.project(worldPt_) - observed_;
            }
        } catch (const gtsam::CheiralityException &) {
            if (H1) { H1->resize(2, 6);    H1->setZero(); }
            if (H2) { H2->resize(2, DimK); H2->setZero(); }
            return gtsam::Vector2::Zero();
        }
    }
};

/// Run GTSAM LM optimisation.  Reads and writes params using the same layout
/// as nlsCalibrateLM.  Returns RMS reprojection error.
static double gtsamCalibrateLM(
    const std::vector<std::vector<cv::Point3f>> &objPts,
    const std::vector<std::vector<cv::Point2f>> &imgPts,
    Eigen::VectorXd                             &params)
{
    const int N = (int)objPts.size();

    // ----- Initial calibration from params -----
    const double fx0 = params[0], fy0 = params[1];
    const double cx0 = params[2], cy0 = params[3];
    const double k1_0 = params[4], k2_0 = params[5];
    const double p1_0 = params[6], p2_0 = params[7];
    // Cal3DS2: (fx, fy, skew, cx, cy, k1, k2, p1, p2)  — no k3
    gtsam::Cal3DS2 cal0(fx0, fy0, 0.0, cx0, cy0, k1_0, k2_0, p1_0, p2_0);

    // ----- Initial poses (convert from OpenCV world-to-cam to GTSAM cam-in-world) -----
    gtsam::Values initial;
    initial.insert(gtsam::Symbol('K', 0), cal0);

    for (int i = 0; i < N; ++i) {
        const int off = 9 + 6 * i;
        const Eigen::Vector3d rv(params[off], params[off+1], params[off+2]);
        const Eigen::Vector3d tv(params[off+3], params[off+4], params[off+5]);
        // OpenCV solvePnP gives world-to-camera: p_c = R_oc * p_w + t_oc
        // GTSAM Pose3 is camera-in-world (T_wc): p_c = R_cw * (p_w - t_wc)
        //   => R_cw = R_oc, t_wc = -R_oc^T * t_oc
        cv::Mat rvec_cv = (cv::Mat_<double>(3,1) << rv[0], rv[1], rv[2]);
        cv::Mat Rcv;
        cv::Rodrigues(rvec_cv, Rcv);
        Eigen::Matrix3d R_oc;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                R_oc(r, c) = Rcv.at<double>(r, c);
        const Eigen::Vector3d t_wc = -(R_oc.transpose() * tv);
        gtsam::Rot3   rot(R_oc.transpose());
        gtsam::Point3 trans(t_wc[0], t_wc[1], t_wc[2]);
        initial.insert(gtsam::Symbol('x', i), gtsam::Pose3(rot, trans));
    }

    // ----- Factor graph -----
    gtsam::NonlinearFactorGraph graph;
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(2, 1.0); // 1-pixel sigma

    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < (int)objPts[i].size(); ++j) {
            const gtsam::Point3 pt(objPts[i][j].x, objPts[i][j].y, objPts[i][j].z);
            const gtsam::Point2 obs(imgPts[i][j].x, imgPts[i][j].y);
            graph.add(CalibrationFactor(
                gtsam::Symbol('x', i), gtsam::Symbol('K', 0), pt, obs, noise));
        }
    }

    // Soft prior on calibration to anchor scale (prevents degenerate solutions)
    const auto calNoise = gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector(9) << 500, 500, 500, 500, 0.01, 0.01, 0.01, 0.01, 0.01)
            .finished());
    graph.addPrior<gtsam::Cal3DS2>(gtsam::Symbol('K', 0), cal0, calNoise);

    // ----- LM optimiser -----
    gtsam::LevenbergMarquardtParams lmParams;
    lmParams.maxIterations     = 200;
    lmParams.relativeErrorTol  = 1e-8;
    lmParams.absoluteErrorTol  = 1e-8;
    lmParams.verbosity         = gtsam::NonlinearOptimizerParams::SILENT;

    gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, lmParams);
    const gtsam::Values result = optimizer.optimize();

    // ----- Read back calibration -----
    const gtsam::Cal3DS2 calR = result.at<gtsam::Cal3DS2>(gtsam::Symbol('K', 0));
    params[0] = calR.fx();
    params[1] = calR.fy();
    params[2] = calR.px();
    params[3] = calR.py();
    params[4] = calR.k1();
    params[5] = calR.k2();
    params[6] = calR.p1();
    params[7] = calR.p2();
    params[8] = 0.0;  // k3 — not modelled by Cal3DS2

    // ----- Read back poses (convert GTSAM cam-in-world back to OpenCV world-to-cam) -----
    for (int i = 0; i < N; ++i) {
        const gtsam::Pose3    pose  = result.at<gtsam::Pose3>(gtsam::Symbol('x', i));
        // pose.rotation().matrix() = R_wc (camera-in-world); transpose gives R_oc (world-to-cam)
        const Eigen::Matrix3d R_oc  = pose.rotation().matrix().transpose();
        const Eigen::Vector3d t_wc  = pose.translation();
        const Eigen::Vector3d t_oc  = -(R_oc * t_wc);            // OpenCV translation

        cv::Mat Rcv(3, 3, CV_64F);
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                Rcv.at<double>(r, c) = R_oc(r, c);
        cv::Mat rvec;
        cv::Rodrigues(Rcv, rvec);

        const int off = 9 + 6 * i;
        params[off+0] = rvec.at<double>(0);
        params[off+1] = rvec.at<double>(1);
        params[off+2] = rvec.at<double>(2);
        params[off+3] = t_oc[0];
        params[off+4] = t_oc[1];
        params[off+5] = t_oc[2];
    }

    // ----- RMS reprojection error using final params -----
    cv::Mat K_final = (cv::Mat_<double>(3,3) <<
        params[0], 0.0,       params[2],
        0.0,       params[1], params[3],
        0.0,       0.0,       1.0);
    cv::Mat D_final = (cv::Mat_<double>(4,1) <<
        params[4], params[5], params[6], params[7]);
    int    totalObs = 0;
    double sumSq    = 0.0;
    for (int i = 0; i < N; ++i) {
        const int off = 9 + 6 * i;
        cv::Mat rvec_f = (cv::Mat_<double>(3,1) << params[off], params[off+1], params[off+2]);
        cv::Mat tvec_f = (cv::Mat_<double>(3,1) << params[off+3], params[off+4], params[off+5]);
        std::vector<cv::Point2f> projected;
        cv::projectPoints(objPts[i], rvec_f, tvec_f, K_final, D_final, projected);
        for (int j = 0; j < (int)projected.size(); ++j) {
            const double du = projected[j].x - imgPts[i][j].x;
            const double dv = projected[j].y - imgPts[i][j].y;
            sumSq += du*du + dv*dv;
            ++totalObs;
        }
    }
    return std::sqrt(sumSq / (double)totalObs);
}

// ---------------------------------------------------------------------------
// Board constants — must match the printed calibration target.
// ---------------------------------------------------------------------------
static const int   kSquaresX      = 5;
static const int   kSquaresY      = 7;
static const float kSquareLength  = 0.035f;   // metres  (35 mm → 5×7 board fits US Letter)
static const float kMarkerLength  = 0.025f;   // metres  (25 mm ≈ 71 % of square)
static const int   kMinFrames     = 1;        // can calibrate with 1 frame; more = better quality
static const int   kMinCorners    = 6;        // per frame to be accepted

// ---------------------------------------------------------------------------
@implementation CameraCalibrationResult
@end

@implementation BoardPose
@end

// ---------------------------------------------------------------------------
@interface CameraCalibrator ()
@property (nonatomic, assign) NSInteger detectedFrameCount;
@end

@implementation CameraCalibrator {
    cv::aruco::Dictionary          _dict;
    cv::aruco::CharucoBoard        _board;
    cv::aruco::CharucoDetector    *_detector;   // heap-allocated to avoid Obj-C ARC issues

    // Accumulated per-frame data (parallel arrays).
    std::vector<std::vector<cv::Point2f>> _allCorners;
    std::vector<std::vector<int>>         _allIds;

    cv::Size _imageSize;
}

// ---------------------------------------------------------------------------
- (instancetype)init {
    self = [super init];
    if (self) {
        _detectedFrameCount = 0;
        _dict  = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
        _board = cv::aruco::CharucoBoard(
                     cv::Size(kSquaresX, kSquaresY),
                     kSquareLength, kMarkerLength, _dict);

        cv::aruco::CharucoParameters  cp;
        cv::aruco::DetectorParameters dp;
        dp.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
        _detector = new cv::aruco::CharucoDetector(_board, cp, dp);
    }
    return self;
}

- (void)dealloc {
    delete _detector;
    _detector = nullptr;
}

// ---------------------------------------------------------------------------
// MARK: - Pixel buffer → grayscale cv::Mat
// ---------------------------------------------------------------------------
static cv::Mat grayFromPixelBuffer(CVPixelBufferRef pb) {
    CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    const size_t w    = CVPixelBufferGetWidth(pb);
    const size_t h    = CVPixelBufferGetHeight(pb);
    void        *base = CVPixelBufferGetBaseAddress(pb);
    const size_t bpr  = CVPixelBufferGetBytesPerRow(pb);
    const OSType fmt  = CVPixelBufferGetPixelFormatType(pb);

    cv::Mat gray;
    if (fmt == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ||
        fmt == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange) {
        // For bi-planar YCbCr use the plane-specific accessors; CVPixelBufferGetBaseAddress
        // is undefined for bi-planar formats on IOSurface-backed buffers.
        void        *yBase = CVPixelBufferGetBaseAddressOfPlane(pb, 0);
        const size_t yBpr  = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
        cv::Mat luma((int)h, (int)w, CV_8UC1, yBase, yBpr);
        luma.copyTo(gray);
    } else if (fmt == kCVPixelFormatType_32BGRA) {
        cv::Mat bgra((int)h, (int)w, CV_8UC4, base, bpr);
        cv::cvtColor(bgra, gray, cv::COLOR_BGRA2GRAY);
    } else {
        // Assume 32RGBA (e.g. kCVPixelFormatType_32RGBA).
        cv::Mat rgba((int)h, (int)w, CV_8UC4, base, bpr);
        cv::cvtColor(rgba, gray, cv::COLOR_RGBA2GRAY);
    }
    CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    return gray;
}

// ---------------------------------------------------------------------------
// MARK: - Detection helper
// ---------------------------------------------------------------------------
- (bool)detect:(const cv::Mat &)gray
      corners:(std::vector<cv::Point2f> &)corners
          ids:(std::vector<int> &)ids
markerCorners:(std::vector<std::vector<cv::Point2f>> &)mc
   markerIds:(std::vector<int> &)mi {

    _detector->detectBoard(gray, corners, ids, mc, mi);
    return (int)ids.size() >= kMinCorners;
}

// ---------------------------------------------------------------------------
// MARK: - Public API
// ---------------------------------------------------------------------------
- (NSInteger)minFramesRequired { return kMinFrames; }

- (BOOL)processFrame:(CVPixelBufferRef)pixelBuffer {
    cv::Mat gray = grayFromPixelBuffer(pixelBuffer);
    if (gray.empty()) return NO;

    _imageSize = gray.size();

    std::vector<cv::Point2f> corners;
    std::vector<int>         ids;
    std::vector<std::vector<cv::Point2f>> mc;
    std::vector<int> mi;

    if ([self detect:gray corners:corners ids:ids markerCorners:mc markerIds:mi]) {
        _allCorners.push_back(corners);
        _allIds.push_back(ids);
        _detectedFrameCount = (NSInteger)_allCorners.size();
        return YES;
    }
    return NO;
}

- (nullable CameraCalibrationResult *)calibrate {
    if ((int)_allCorners.size() < kMinFrames) return nil;

    // Build per-frame object/image point pairs using the board geometry.
    std::vector<std::vector<cv::Point3f>> objPts;
    std::vector<std::vector<cv::Point2f>> imgPts;

    for (size_t i = 0; i < _allCorners.size(); i++) {
        std::vector<cv::Point3f> obj;
        std::vector<cv::Point2f> img;
        _board.matchImagePoints(_allCorners[i], _allIds[i], obj, img);
        if ((int)obj.size() >= kMinCorners) {
            objPts.push_back(obj);
            imgPts.push_back(img);
        }
    }

    if ((int)objPts.size() < kMinFrames) return nil;

    const int N      = (int)objPts.size();
    const int nParams = 9 + 6 * N;

    // ── Initialise parameter vector ──────────────────────────────────────────
    Eigen::VectorXd params(nParams);

    // Intrinsics: assume square pixels, principal point at image centre.
    const double fw = std::max(_imageSize.width, _imageSize.height);
    params[0] = fw;                            // fx
    params[1] = fw;                            // fy
    params[2] = _imageSize.width  * 0.5;       // cx
    params[3] = _imageSize.height * 0.5;       // cy
    params.segment(4, 5).setZero();            // k1,k2,p1,p2,k3

    // Initialise each frame's pose via solvePnP using the identity-distortion guess.
    cv::Mat K0 = (cv::Mat_<double>(3,3) <<
        params[0], 0.0,       params[2],
        0.0,       params[1], params[3],
        0.0,       0.0,       1.0);
    cv::Mat D0 = cv::Mat::zeros(5, 1, CV_64F);

    for (int i = 0; i < N; ++i) {
        cv::Mat rvec, tvec;
        try {
            cv::solvePnP(objPts[i], imgPts[i], K0, D0,
                         rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
        } catch (const cv::Exception &e) {
            NSLog(@"[CameraCalibrator] solvePnP init failed for frame %d: %s", i, e.what());
            return nil;
        }
        const int off = 9 + 6 * i;
        params[off+0] = rvec.at<double>(0);
        params[off+1] = rvec.at<double>(1);
        params[off+2] = rvec.at<double>(2);
        params[off+3] = tvec.at<double>(0);
        params[off+4] = tvec.at<double>(1);
        params[off+5] = tvec.at<double>(2);
    }

    // ── Levenberg-Marquardt optimisation (GTSAM) ────────────────────────────
    double rms = 0.0;
    try {
        rms = gtsamCalibrateLM(objPts, imgPts, params);
    } catch (const std::exception &e) {
        NSLog(@"[CameraCalibrator] calibration failed: %s", e.what());
        return nil;
    }

    // ── Package result ───────────────────────────────────────────────────────
    CameraCalibrationResult *result = [[CameraCalibrationResult alloc] init];

    const double fx = params[0], fy = params[1], cx = params[2], cy = params[3];
    result.cameraMatrix = @[
        @[@(fx),  @(0.0), @(cx) ],
        @[@(0.0), @(fy),  @(cy) ],
        @[@(0.0), @(0.0), @(1.0)]
    ];
    result.distortionCoeffs = @[
        @(params[4]), @(params[5]), @(params[6]), @(params[7]), @(params[8])
    ];
    result.reprojectionError = rms;
    result.framesUsed        = (NSInteger)objPts.size();

    // ── Per-frame RMS ────────────────────────────────────────────────────────
    {
        cv::Mat K_f = (cv::Mat_<double>(3,3) <<
            fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
        cv::Mat D_f = (cv::Mat_<double>(4,1) <<
            params[4], params[5], params[6], params[7]);
        NSMutableArray<NSNumber *> *perFrame = [NSMutableArray arrayWithCapacity:N];
        for (int i = 0; i < N; ++i) {
            const int off = 9 + 6 * i;
            cv::Mat rvec_i = (cv::Mat_<double>(3,1) << params[off], params[off+1], params[off+2]);
            cv::Mat tvec_i = (cv::Mat_<double>(3,1) << params[off+3], params[off+4], params[off+5]);
            std::vector<cv::Point2f> projected;
            cv::projectPoints(objPts[i], rvec_i, tvec_i, K_f, D_f, projected);
            double sumSq = 0.0;
            for (int j = 0; j < (int)projected.size(); ++j) {
                const double du = projected[j].x - imgPts[i][j].x;
                const double dv = projected[j].y - imgPts[i][j].y;
                sumSq += du*du + dv*dv;
            }
            [perFrame addObject:@(std::sqrt(sumSq / (double)objPts[i].size()))];
        }
        result.perFrameRMS = perFrame;
    }

    return result;
}

- (nullable BoardPose *)estimatePoseInFrame:(CVPixelBufferRef)pixelBuffer
                               cameraMatrix:(NSArray<NSArray<NSNumber *> *> *)K_arr
                                 distCoeffs:(NSArray<NSNumber *> *)d_arr {
    cv::Mat gray = grayFromPixelBuffer(pixelBuffer);
    if (gray.empty()) return nil;

    std::vector<cv::Point2f> corners;
    std::vector<int>         ids;
    std::vector<std::vector<cv::Point2f>> mc;
    std::vector<int> mi;
    if (![self detect:gray corners:corners ids:ids markerCorners:mc markerIds:mi]) return nil;

    std::vector<cv::Point3f> objPts;
    std::vector<cv::Point2f> imgPts;
    _board.matchImagePoints(corners, ids, objPts, imgPts);
    if ((int)objPts.size() < 4) return nil;

    // Build OpenCV K and D from passed-in arrays
    cv::Mat K(3, 3, CV_64F);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            K.at<double>(r, c) = [K_arr[r][c] doubleValue];

    cv::Mat D((int)d_arr.count, 1, CV_64F);
    for (int i = 0; i < (int)d_arr.count; i++)
        D.at<double>(i, 0) = [d_arr[i] doubleValue];

    cv::Mat rvec, tvec;
    try {
        cv::solvePnP(objPts, imgPts, K, D, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
    } catch (const cv::Exception &e) {
        NSLog(@"[CameraCalibrator] solvePnP exception: %s", e.what());
        return nil;
    }

    // Convert rvec → rotation matrix
    cv::Mat R;
    cv::Rodrigues(rvec, R);

    BoardPose *pose = [[BoardPose alloc] init];

    NSMutableArray<NSNumber *> *rv = [NSMutableArray array];
    for (int i = 0; i < 3; i++) [rv addObject:@(rvec.at<double>(i, 0))];
    pose.rvec = rv;

    NSMutableArray<NSNumber *> *tv = [NSMutableArray array];
    for (int i = 0; i < 3; i++) [tv addObject:@(tvec.at<double>(i, 0))];
    pose.tvec = tv;

    NSMutableArray<NSArray<NSNumber *> *> *rotMat = [NSMutableArray array];
    for (int r = 0; r < 3; r++) {
        NSMutableArray<NSNumber *> *row = [NSMutableArray array];
        for (int c = 0; c < 3; c++) [row addObject:@(R.at<double>(r, c))];
        [rotMat addObject:row];
    }
    pose.rotationMatrix = rotMat;
    return pose;
}

- (nullable UIImage *)annotatedPreviewFromFrame:(CVPixelBufferRef)pixelBuffer {
    cv::Mat gray = grayFromPixelBuffer(pixelBuffer);
    if (gray.empty()) return nil;

    // Draw on a blank 3-channel image and later convert black pixels to transparent.
    // This prevents a second full-frame image from being composited over the live preview.
    cv::Mat color = cv::Mat::zeros(gray.size(), CV_8UC3);

    std::vector<cv::Point2f> corners;
    std::vector<int>         ids;
    std::vector<std::vector<cv::Point2f>> mc;
    std::vector<int> mi;
    _detector->detectBoard(gray, corners, ids, mc, mi);

    if (!mi.empty())
        cv::aruco::drawDetectedMarkers(color, mc, mi);
    if (!ids.empty())
        cv::aruco::drawDetectedCornersCharuco(color, corners, ids,
                                              cv::Scalar(0, 255, 0));

    // BGR -> RGBA
    cv::Mat rgba;
    cv::cvtColor(color, rgba, cv::COLOR_BGR2RGBA);

    // Make only drawn pixels opaque; keep everything else fully transparent.
    cv::Mat grayMask;
    cv::cvtColor(color, grayMask, cv::COLOR_BGR2GRAY);
    cv::Mat alphaMask;
    cv::threshold(grayMask, alphaMask, 1, 255, cv::THRESH_BINARY);
    std::vector<cv::Mat> rgbaChannels;
    cv::split(rgba, rgbaChannels);
    rgbaChannels[3] = alphaMask;
    cv::merge(rgbaChannels, rgba);

    NSData *data = [NSData dataWithBytes:rgba.data
                                  length:rgba.total() * rgba.elemSize()];
    CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
    CGDataProviderRef dp = CGDataProviderCreateWithCFData((__bridge CFDataRef)data);
    CGImageRef cg = CGImageCreate(
        rgba.cols, rgba.rows, 8, 32, rgba.step[0], cs,
        kCGBitmapByteOrderDefault | kCGImageAlphaLast,
        dp, nil, false, kCGRenderingIntentDefault);

    // The AVCapture preview layer is already set to portrait. Returning .up here
    // avoids applying an extra 90-degree rotation to the overlay image.
    UIImage *img = [UIImage imageWithCGImage:cg scale:1.0
                                 orientation:UIImageOrientationUp];
    CGImageRelease(cg);
    CGDataProviderRelease(dp);
    CGColorSpaceRelease(cs);
    return img;
}

- (NSArray<NSValue *> *)detectedNormalizedPointsFromFrame:(CVPixelBufferRef)pixelBuffer {
    cv::Mat gray = grayFromPixelBuffer(pixelBuffer);
    if (gray.empty()) return @[];

    std::vector<cv::Point2f> corners;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> mc;
    std::vector<int> mi;
    _detector->detectBoard(gray, corners, ids, mc, mi);

    if (corners.empty()) return @[];

    const float invW = 1.0f / (float)gray.cols;
    const float invH = 1.0f / (float)gray.rows;

    NSMutableArray<NSValue *> *points = [NSMutableArray arrayWithCapacity:corners.size()];
    for (const cv::Point2f &p : corners) {
        const CGFloat nx = (CGFloat)(p.x * invW);
        const CGFloat ny = (CGFloat)(p.y * invH);
        [points addObject:[NSValue valueWithCGPoint:CGPointMake(nx, ny)]];
    }
    return points;
}

- (void)reset {
    _allCorners.clear();
    _allIds.clear();
    _detectedFrameCount = 0;
}

@end
