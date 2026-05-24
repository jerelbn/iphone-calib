#import "HomographyTracker.h"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>

// ---------------------------------------------------------------------------
// MARK: - Helpers
// ---------------------------------------------------------------------------

/// Extract the Y-plane (luma / grayscale) from a kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
/// pixel buffer and return a cloned cv::Mat so the lock can be released.
static cv::Mat pixelBufferToGray(CVPixelBufferRef pixelBuffer) {
    CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
    const uint8_t *base = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0);
    const size_t w   = CVPixelBufferGetWidthOfPlane(pixelBuffer, 0);
    const size_t h   = CVPixelBufferGetHeightOfPlane(pixelBuffer, 0);
    const size_t row = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0);
    cv::Mat gray((int)h, (int)w, CV_8UC1, (void *)base, row);
    cv::Mat copy = gray.clone();
    CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);
    return copy;
}

// ---------------------------------------------------------------------------
// MARK: - HomographyMatchResult
// ---------------------------------------------------------------------------

@implementation HomographyMatchResult
@end

// ---------------------------------------------------------------------------
// MARK: - HomographyTracker
// ---------------------------------------------------------------------------

@implementation HomographyTracker {
    /// Grayscale image of the keyframe.
    cv::Mat _kfGray;
    /// Keyframe pixel positions (fixed; never mutated after setKeyframe:).
    std::vector<cv::Point2f> _kfPts;
}

@synthesize hasKeyframe  = _hasKeyframe;
@synthesize keypointCount = _keypointCount;

// ---------------------------------------------------------------------------
// MARK: - Public interface
// ---------------------------------------------------------------------------

- (void)setKeyframe:(CVPixelBufferRef)pixelBuffer {
    cv::Mat gray = pixelBufferToGray(pixelBuffer);

    // Detect up to 500 GFTT corners.
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(
        gray,
        corners,
        500,    // maxCorners
        0.01,   // qualityLevel
        10.0,   // minDistance (pixels)
        cv::noArray(),
        3,      // blockSize
        false,  // useHarrisDetector
        0.04    // Harris k (unused when useHarrisDetector=false)
    );

    if (corners.empty()) { return; }

    // Sub-pixel refinement for better tracking accuracy.
    const cv::TermCriteria subPix(
        cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 40, 0.001);
    cv::cornerSubPix(gray, corners, cv::Size(5, 5), cv::Size(-1, -1), subPix);

    _kfGray        = gray.clone();
    _kfPts         = corners;
    _hasKeyframe   = YES;
    _keypointCount = (NSInteger)corners.size();
}

- (nullable HomographyMatchResult *)trackFrame:(CVPixelBufferRef)pixelBuffer {
    if (!_hasKeyframe || _kfPts.empty()) { return nil; }

    cv::Mat gray = pixelBufferToGray(pixelBuffer);

    // KLT sparse optical flow: track directly from the keyframe to the current frame.
    std::vector<cv::Point2f> currPts;
    std::vector<uchar>       status;
    std::vector<float>       err;

    cv::calcOpticalFlowPyrLK(
        _kfGray, gray,
        _kfPts, currPts,
        status, err,
        cv::Size(21, 21),   // search window
        3,                  // pyramid levels
        cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 30, 0.01)
    );

    // Keep only successfully tracked correspondences.
    std::vector<cv::Point2f> validKf, validCurr;
    validKf.reserve(status.size());
    validCurr.reserve(status.size());
    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i]) {
            validKf.push_back(_kfPts[i]);
            validCurr.push_back(currPts[i]);
        }
    }

    if (validKf.size() < 4) { return nil; }

    // RANSAC homography estimation.
    std::vector<uchar> inlierMask;
    cv::Mat H = cv::findHomography(validKf, validCurr, cv::RANSAC, 3.0, inlierMask);

    if (H.empty()) { return nil; }

    // Normalise pixel coordinates to [0..1] for display-independent output.
    const float imgW = (float)gray.cols;
    const float imgH = (float)gray.rows;

    NSMutableArray<NSValue *>  *kfArr   = [NSMutableArray arrayWithCapacity:validKf.size()];
    NSMutableArray<NSValue *>  *currArr = [NSMutableArray arrayWithCapacity:validCurr.size()];
    NSMutableArray<NSNumber *> *maskArr = [NSMutableArray arrayWithCapacity:inlierMask.size()];

    NSInteger inlierCount = 0;
    for (size_t i = 0; i < validKf.size(); ++i) {
        CGPoint kp  = CGPointMake(validKf[i].x   / imgW, validKf[i].y   / imgH);
        CGPoint cp  = CGPointMake(validCurr[i].x / imgW, validCurr[i].y / imgH);
        [kfArr   addObject:[NSValue valueWithCGPoint:kp]];
        [currArr addObject:[NSValue valueWithCGPoint:cp]];
        const BOOL inlier = (i < inlierMask.size()) ? (inlierMask[i] != 0) : NO;
        [maskArr addObject:@(inlier)];
        if (inlier) { ++inlierCount; }
    }

    HomographyMatchResult *result = [[HomographyMatchResult alloc] init];
    result.keyframePoints = [kfArr copy];
    result.currentPoints  = [currArr copy];
    result.inlierMask     = [maskArr copy];
    result.inlierCount    = inlierCount;
    return result;
}

- (void)reset {
    _kfGray = cv::Mat();
    _kfPts.clear();
    _hasKeyframe   = NO;
    _keypointCount = 0;
}

@end
