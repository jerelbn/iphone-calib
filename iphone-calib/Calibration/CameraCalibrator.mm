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

// Eigen is used for the nonlinear least-squares (Levenberg-Marquardt) solver
// that replaces cv::calibrateCamera.
#include <Eigen/Dense>
#include <cmath>

// ---------------------------------------------------------------------------
// MARK: - Nonlinear least-squares camera calibration (Levenberg-Marquardt)
//
// Parameter vector layout
//   [0]     fx
//   [1]     fy
//   [2]     cx
//   [3]     cy
//   [4..8]  k1, k2, p1, p2, k3  (Brown-Conrady distortion)
//   [9+6i .. 9+6i+5]  rx,ry,rz, tx,ty,tz  for frame i  (Rodrigues angle-axis)
//
// Residuals: for every observed 2-D corner j in frame i
//   r[2*(base+j)+0] = u_proj - u_obs
//   r[2*(base+j)+1] = v_proj - v_obs
// ---------------------------------------------------------------------------

/// Rodrigues angle-axis → 3×3 rotation matrix.
static Eigen::Matrix3d nlsRodrigues(const Eigen::Vector3d &r)
{
    const double theta = r.norm();
    if (theta < 1e-9) return Eigen::Matrix3d::Identity();
    const Eigen::Vector3d n = r / theta;
    Eigen::Matrix3d K;
    K <<      0.0, -n[2],  n[1],
           n[2],   0.0, -n[0],
          -n[1],  n[0],   0.0;
    return std::cos(theta) * Eigen::Matrix3d::Identity()
         + (1.0 - std::cos(theta)) * n * n.transpose()
         + std::sin(theta) * K;
}

/// Project a single world point through the camera model.
/// R and t must already be computed for this frame.
static inline Eigen::Vector2d nlsProjectInner(
        const Eigen::Vector3d &Xw,
        const Eigen::Matrix3d &R,
        const Eigen::Vector3d &t,
        double fx, double fy, double cx, double cy,
        double k1, double k2, double p1, double p2, double k3)
{
    const Eigen::Vector3d Xc = R * Xw + t;
    const double inv_z = 1.0 / Xc[2];
    const double xn = Xc[0] * inv_z;
    const double yn = Xc[1] * inv_z;
    const double r2  = xn*xn + yn*yn;
    const double r4  = r2*r2;
    const double r6  = r4*r2;
    const double rad = 1.0 + k1*r2 + k2*r4 + k3*r6;
    const double xd  = xn*rad + 2.0*p1*xn*yn    + p2*(r2 + 2.0*xn*xn);
    const double yd  = yn*rad + p1*(r2 + 2.0*yn*yn) + 2.0*p2*xn*yn;
    return { fx*xd + cx, fy*yd + cy };
}

/// Compute the full residual vector from the current parameter vector.
static void nlsResiduals(
        const Eigen::VectorXd                       &params,
        const std::vector<std::vector<cv::Point3f>> &objPts,
        const std::vector<std::vector<cv::Point2f>> &imgPts,
        Eigen::VectorXd                             &r)
{
    const double fx = params[0], fy = params[1], cx = params[2], cy = params[3];
    const double k1 = params[4], k2 = params[5], p1 = params[6], p2 = params[7], k3 = params[8];
    int idx = 0;
    const int N = (int)objPts.size();
    for (int i = 0; i < N; ++i) {
        const int off = 9 + 6 * i;
        const Eigen::Matrix3d R = nlsRodrigues({params[off], params[off+1], params[off+2]});
        const Eigen::Vector3d t(params[off+3], params[off+4], params[off+5]);
        for (int j = 0; j < (int)objPts[i].size(); ++j) {
            const Eigen::Vector3d Xw(objPts[i][j].x, objPts[i][j].y, objPts[i][j].z);
            const Eigen::Vector2d uv = nlsProjectInner(Xw, R, t, fx, fy, cx, cy, k1, k2, p1, p2, k3);
            r[idx++] = uv[0] - imgPts[i][j].x;
            r[idx++] = uv[1] - imgPts[i][j].y;
        }
    }
}

/// Levenberg-Marquardt solver.  Optimises params in-place.
/// Returns final RMS reprojection error (pixels, per 2-D point).
static double nlsCalibrateLM(
        const std::vector<std::vector<cv::Point3f>> &objPts,
        const std::vector<std::vector<cv::Point2f>> &imgPts,
        Eigen::VectorXd                             &params)
{
    const int N   = (int)objPts.size();
    const int nP  = (int)params.size();

    int totalObs = 0;
    for (const auto &v : imgPts) totalObs += (int)v.size();
    const int nR = 2 * totalObs;

    Eigen::VectorXd residuals(nR);
    nlsResiduals(params, objPts, imgPts, residuals);
    double cost = residuals.squaredNorm();

    const double eps = 1e-5;   // central-difference step
    double lambda    = -1.0;   // initialised on first iteration

    for (int iter = 0; iter < 200; ++iter) {
        // --- Jacobian via central differences ---
        Eigen::MatrixXd J(nR, nP);
        Eigen::VectorXd rp(nR), rm(nR);
        for (int j = 0; j < nP; ++j) {
            Eigen::VectorXd pp = params, pm = params;
            pp[j] += eps;
            pm[j] -= eps;
            nlsResiduals(pp, objPts, imgPts, rp);
            nlsResiduals(pm, objPts, imgPts, rm);
            J.col(j) = (rp - rm) / (2.0 * eps);
        }

        const Eigen::MatrixXd JtJ = J.transpose() * J;
        const Eigen::VectorXd Jtr = J.transpose() * residuals;

        // Initialise lambda from the diagonal of J^T J (Marquardt scaling).
        if (lambda < 0.0)
            lambda = 1e-3 * JtJ.diagonal().maxCoeff();

        // Solve (J^T J + λ·diag(J^T J) + ε·I) δ = −J^T r
        Eigen::MatrixXd A = JtJ;
        A.diagonal() += lambda * JtJ.diagonal().cwiseMax(1e-10)
                      + 1e-12 * Eigen::VectorXd::Ones(nP);
        const Eigen::VectorXd delta = A.ldlt().solve(-Jtr);

        Eigen::VectorXd tryParams = params + delta;
        Eigen::VectorXd tryResiduals(nR);
        nlsResiduals(tryParams, objPts, imgPts, tryResiduals);
        const double tryCost = tryResiduals.squaredNorm();

        if (tryCost < cost) {
            params    = tryParams;
            residuals = tryResiduals;
            cost      = tryCost;
            lambda   *= 0.1;
        } else {
            lambda   *= 10.0;
        }

        if (delta.norm() < 1e-9) break;
    }

    return std::sqrt(cost / (double)totalObs);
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

    // ── Levenberg-Marquardt optimisation ────────────────────────────────────
    double rms = 0.0;
    try {
        rms = nlsCalibrateLM(objPts, imgPts, params);
    } catch (const std::exception &e) {
        NSLog(@"[CameraCalibrator] NLS calibration failed: %s", e.what());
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

    // ── Per-frame RMS (reproject with final params) ──────────────────────────
    {
        const double k1_f = params[4], k2_f = params[5];
        const double p1_f = params[6], p2_f = params[7], k3_f = params[8];
        NSMutableArray<NSNumber *> *perFrame = [NSMutableArray arrayWithCapacity:N];
        for (int i = 0; i < N; ++i) {
            const int off = 9 + 6 * i;
            const Eigen::Matrix3d Ri = nlsRodrigues({params[off], params[off+1], params[off+2]});
            const Eigen::Vector3d ti(params[off+3], params[off+4], params[off+5]);
            double sumSq = 0.0;
            for (int j = 0; j < (int)objPts[i].size(); ++j) {
                const Eigen::Vector3d Xw(objPts[i][j].x, objPts[i][j].y, objPts[i][j].z);
                const Eigen::Vector2d uv = nlsProjectInner(Xw, Ri, ti,
                    fx, fy, cx, cy, k1_f, k2_f, p1_f, p2_f, k3_f);
                const double du = uv[0] - imgPts[i][j].x;
                const double dv = uv[1] - imgPts[i][j].y;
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
