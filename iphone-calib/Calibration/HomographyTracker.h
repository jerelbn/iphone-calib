#import <Foundation/Foundation.h>
#import <UIKit/UIKit.h>
#import <AVFoundation/AVFoundation.h>

NS_ASSUME_NONNULL_BEGIN

// ---------------------------------------------------------------------------
// Result object returned by -trackFrame:
// ---------------------------------------------------------------------------

/// Keyframe-to-current-frame point correspondence result.
@interface HomographyMatchResult : NSObject

/// Keyframe positions in normalised sensor coordinates [0..1] (CGPoint-wrapped NSValue).
/// Index matches currentPoints.
@property (nonatomic, strong) NSArray<NSValue *> *keyframePoints;

/// Current-frame positions in normalised sensor coordinates [0..1] (CGPoint-wrapped NSValue).
@property (nonatomic, strong) NSArray<NSValue *> *currentPoints;

/// Per-match RANSAC inlier flag.  NSNumber wrapping a BOOL, parallel to keyframePoints.
@property (nonatomic, strong) NSArray<NSNumber *> *inlierMask;

/// Number of RANSAC inlier correspondences.
@property (nonatomic, assign) NSInteger inlierCount;

@end

// ---------------------------------------------------------------------------
// Tracker
// ---------------------------------------------------------------------------

/// Tracks sparse keypoints between a stored keyframe and subsequent live frames
/// using GFTT detection, KLT optical-flow tracking, and RANSAC homography
/// estimation.
///
/// Typical usage:
///   1. Call -setKeyframe: once to establish the reference (detects GFTT corners).
///   2. Call -trackFrame: every camera frame to get updated correspondences and
///      the estimated homography.
///   3. Call -reset to clear state and allow a new keyframe to be set.
@interface HomographyTracker : NSObject

/// YES once a keyframe has been successfully established via -setKeyframe:.
@property (nonatomic, assign, readonly) BOOL hasKeyframe;

/// Number of GFTT keypoints initially detected in the keyframe.
@property (nonatomic, assign, readonly) NSInteger keypointCount;

/// Detect GFTT keypoints in the pixel buffer and store them as the reference
/// frame.  Resets any previously stored keyframe.
- (void)setKeyframe:(CVPixelBufferRef)pixelBuffer;

/// Track the active keypoints into the supplied frame using KLT optical flow,
/// then estimate a homography from the keyframe-to-current correspondences via
/// RANSAC.
///
/// @return A HomographyMatchResult, or nil when fewer than 4 KLT matches
///         survive (too few for homography estimation) or when the pixel
///         buffer cannot be processed.
- (nullable HomographyMatchResult *)trackFrame:(CVPixelBufferRef)pixelBuffer;

/// Clear all stored state.  -hasKeyframe becomes NO.
- (void)reset;

@end

NS_ASSUME_NONNULL_END
