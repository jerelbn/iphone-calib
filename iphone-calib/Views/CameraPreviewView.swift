import SwiftUI
import AVFoundation
import UIKit

/// A plain UIView whose layer hosts an AVCaptureVideoPreviewLayer.
final class CameraPreviewHostView: UIView {

    private(set) var previewLayer: AVCaptureVideoPreviewLayer?
    private let pointsLayer = CAShapeLayer()

    override init(frame: CGRect) {
        super.init(frame: frame)
        configurePointsLayer()
    }

    required init?(coder: NSCoder) {
        super.init(coder: coder)
        configurePointsLayer()
    }

    private func configurePointsLayer() {
        pointsLayer.fillColor = UIColor.systemGreen.withAlphaComponent(0.95).cgColor
        pointsLayer.strokeColor = UIColor.systemGreen.withAlphaComponent(0.95).cgColor
        pointsLayer.lineWidth = 1.0
        layer.addSublayer(pointsLayer)
    }

    func setPreviewLayer(_ layer: AVCaptureVideoPreviewLayer) {
        previewLayer?.removeFromSuperlayer()
        previewLayer = layer
        layer.frame = bounds
        self.layer.addSublayer(layer)
        self.layer.addSublayer(pointsLayer)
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
        for p in normalizedPoints {
            // Raw CVPixelBuffer coordinates are sensor-native; rotate into
            // portrait metadata space and invert both axes so translation
            // direction matches the displayed preview.
            let portraitPoint = CGPoint(x: p.y, y: 1.0 - p.x)
            let mappedRect = previewLayer.layerRectConverted(
                fromMetadataOutputRect: CGRect(
                    x: portraitPoint.x,
                    y: portraitPoint.y,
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

    override func layoutSubviews() {
        super.layoutSubviews()
        previewLayer?.frame = bounds
        pointsLayer.frame = bounds
    }
}

/// Wraps `CameraPreviewHostView` for use in SwiftUI.
struct CameraPreviewView: UIViewRepresentable {
    let previewView: CameraPreviewHostView

    func makeUIView(context: Context) -> CameraPreviewHostView { previewView }
    func updateUIView(_ uiView: CameraPreviewHostView, context: Context) {}
}
