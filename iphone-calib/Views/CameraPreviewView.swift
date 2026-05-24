import SwiftUI
import AVFoundation
import UIKit

/// A plain UIView whose layer hosts an AVCaptureVideoPreviewLayer.
final class CameraPreviewHostView: UIView {

    private(set) var previewLayer: AVCaptureVideoPreviewLayer?
    private let pointsLayer = CAShapeLayer()

    // Two layers for the Homographies mode overlay: connecting lines and
    // green dots for RANSAC inliers.
    private let homographyLineLayer   = CAShapeLayer()
    private let homographyInlierLayer = CAShapeLayer()

    override init(frame: CGRect) {
        super.init(frame: frame)
        configurePointsLayer()
        configureHomographyLayers()
    }

    required init?(coder: NSCoder) {
        super.init(coder: coder)
        configurePointsLayer()
        configureHomographyLayers()
    }

    private func configurePointsLayer() {
        pointsLayer.fillColor = UIColor.systemGreen.withAlphaComponent(0.95).cgColor
        pointsLayer.strokeColor = UIColor.systemGreen.withAlphaComponent(0.95).cgColor
        pointsLayer.lineWidth = 1.0
        layer.addSublayer(pointsLayer)
    }

    private func configureHomographyLayers() {
        homographyLineLayer.fillColor   = UIColor.clear.cgColor
        homographyLineLayer.strokeColor = UIColor.white.withAlphaComponent(0.55).cgColor
        homographyLineLayer.lineWidth   = 1.0
        layer.addSublayer(homographyLineLayer)

        homographyInlierLayer.fillColor   = UIColor.systemGreen.cgColor
        homographyInlierLayer.strokeColor = UIColor.clear.cgColor
        layer.addSublayer(homographyInlierLayer)
    }

    func setPreviewLayer(_ layer: AVCaptureVideoPreviewLayer) {
        previewLayer?.removeFromSuperlayer()
        previewLayer = layer
        layer.frame = bounds
        self.layer.addSublayer(layer)
        self.layer.addSublayer(pointsLayer)
        self.layer.addSublayer(homographyLineLayer)
        self.layer.addSublayer(homographyInlierLayer)
    }

    func updateDetectedPoints(_ normalizedPoints: [CGPoint]) {
        guard let previewLayer else {
            pointsLayer.path = nil
            return
        }
        guard !normalizedPoints.isEmpty else {
            pointsLayer.path = nil
            return
        }

        let path = UIBezierPath()
        let orientation = previewLayer.connection?.videoOrientation ?? .portrait
        for p in normalizedPoints {
            // Convert sensor-native normalized coordinates into the active
            // preview orientation before mapping into layer space.
            let orientedPoint = orientedMetadataPoint(from: p, orientation: orientation)
            let mappedRect = previewLayer.layerRectConverted(
                fromMetadataOutputRect: CGRect(
                    x: orientedPoint.x,
                    y: orientedPoint.y,
                    width: 0,
                    height: 0
                )
            )
            let center = mappedRect.origin
            path.append(UIBezierPath(
                arcCenter: center,
                radius: 3.0,
                startAngle: 0,
                endAngle: 2 * .pi,
                clockwise: true
            ))
        }
        pointsLayer.path = path.cgPath
    }

    private func orientedMetadataPoint(
        from point: CGPoint,
        orientation: AVCaptureVideoOrientation
    ) -> CGPoint {
        switch orientation {
        case .portrait:
            return CGPoint(x: point.y, y: 1.0 - point.x)
        case .portraitUpsideDown:
            return CGPoint(x: 1.0 - point.y, y: point.x)
        case .landscapeRight:
            return point
        case .landscapeLeft:
            return CGPoint(x: 1.0 - point.x, y: 1.0 - point.y)
        @unknown default:
            return CGPoint(x: point.y, y: 1.0 - point.x)
        }
    }

    // MARK: - Homography match overlay

    /// Draw connecting lines from keyframe positions to current tracked positions
    /// (white, semi-transparent), green dots for RANSAC inliers, and red dots
    /// for outliers.  Pass empty arrays to clear.
    func updateHomographyMatches(
        keyframePoints: [CGPoint],
        currentPoints:  [CGPoint],
        inlierMask:     [Bool]
    ) {
        guard let previewLayer else {
            homographyLineLayer.path   = nil
            homographyInlierLayer.path = nil
            return
        }
        guard !keyframePoints.isEmpty else {
            homographyLineLayer.path   = nil
            homographyInlierLayer.path = nil
            return
        }

        let linePath   = UIBezierPath()
        let inlierPath = UIBezierPath()
        let orientation = previewLayer.connection?.videoOrientation ?? .portrait
        let count = min(keyframePoints.count, currentPoints.count)

        for i in 0..<count {
            let kfLayer  = layerPoint(from: keyframePoints[i], orientation: orientation)
            let curLayer = layerPoint(from: currentPoints[i],  orientation: orientation)

            guard inlierMask.indices.contains(i), inlierMask[i] else { continue }

            linePath.move(to: kfLayer)
            linePath.addLine(to: curLayer)

            inlierPath.append(UIBezierPath(
                arcCenter: curLayer, radius: 1.75,
                startAngle: 0, endAngle: 2 * .pi, clockwise: true
            ))
        }

        CATransaction.begin()
        CATransaction.setDisableActions(true)
        homographyLineLayer.path   = linePath.cgPath
        homographyInlierLayer.path = inlierPath.cgPath
        CATransaction.commit()
    }

    func clearHomographyMatches() {
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        homographyLineLayer.path   = nil
        homographyInlierLayer.path = nil
        CATransaction.commit()
    }

    /// Convert a normalised sensor-space point to layer coordinates via the
    /// AVMetadataOutput coordinate system (which accounts for preview orientation
    /// and video gravity).
    private func layerPoint(
        from normalizedPoint: CGPoint,
        orientation: AVCaptureVideoOrientation
    ) -> CGPoint {
        guard let previewLayer else { return .zero }
        let oriented = orientedMetadataPoint(from: normalizedPoint, orientation: orientation)
        let rect = previewLayer.layerRectConverted(
            fromMetadataOutputRect: CGRect(x: oriented.x, y: oriented.y, width: 0, height: 0)
        )
        return rect.origin
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        previewLayer?.frame = bounds
        pointsLayer.frame = bounds
        homographyLineLayer.frame   = bounds
        homographyInlierLayer.frame = bounds
    }
}

/// Wraps `CameraPreviewHostView` for use in SwiftUI.
struct CameraPreviewView: UIViewRepresentable {
    let previewView: CameraPreviewHostView

    func makeUIView(context: Context) -> CameraPreviewHostView { previewView }
    func updateUIView(_ uiView: CameraPreviewHostView, context: Context) {}
}
