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

// ---------------------------------------------------------------------------
// Board constants — must match the printed calibration target.
// ---------------------------------------------------------------------------
static const int   kSquaresX      = 5;
static const int   kSquaresY      = 7;
static const float kSquareLength  = 0.035f;   // metres  (35 mm → 5×7 board fits US Letter)
static const float kMarkerLength  = 0.025f;   // metres  (25 mm ≈ 71 % of square)
static const int   kMinFrames     = 15;       // rational model needs ≥15 diverse views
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

    cv::Mat K  = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat D  = cv::Mat::zeros(5, 1, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;

    double rms = 0.0;
    try {
        rms = cv::calibrateCamera(
            objPts, imgPts, _imageSize, K, D, rvecs, tvecs
        );
    } catch (const cv::Exception &e) {
        NSLog(@"[CameraCalibrator] calibrateCamera exception: %s", e.what());
        return nil;
    }

    // Package result
    CameraCalibrationResult *result = [[CameraCalibrationResult alloc] init];

    NSMutableArray<NSArray<NSNumber *> *> *mat = [NSMutableArray array];
    for (int r = 0; r < 3; r++) {
        NSMutableArray<NSNumber *> *row = [NSMutableArray array];
        for (int c = 0; c < 3; c++) [row addObject:@(K.at<double>(r, c))];
        [mat addObject:row];
    }
    result.cameraMatrix = mat;

    NSMutableArray<NSNumber *> *dist = [NSMutableArray array];
    for (int i = 0; i < D.rows; i++) [dist addObject:@(D.at<double>(i, 0))];
    result.distortionCoeffs  = dist;
    result.reprojectionError = rms;
    result.framesUsed        = (NSInteger)objPts.size();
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
