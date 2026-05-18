import SwiftUI

/// Displays calibration results in a compact scrollable panel.
struct ResultsView: View {
    @ObservedObject var coordinator: CalibrationCoordinator

    var body: some View {
        ScrollView(.vertical, showsIndicators: false) {
            VStack(alignment: .leading, spacing: 14) {
                if let r = coordinator.cameraResult {
                    CameraResultSection(result: r)
                }

                // Save / Load buttons for camera intrinsics
                HStack(spacing: 10) {
                    Button {
                        coordinator.saveCameraResult()
                    } label: {
                        Label("Save", systemImage: "square.and.arrow.down")
                            .font(.caption.weight(.medium))
                    }
                    .buttonStyle(.bordered)
                    .disabled(coordinator.cameraResult == nil)

                    Button {
                        coordinator.loadCameraResult()
                    } label: {
                        Label("Load", systemImage: "square.and.arrow.up")
                            .font(.caption.weight(.medium))
                    }
                    .buttonStyle(.bordered)

                    if let msg = coordinator.saveLoadMessage {
                        Text(msg)
                            .font(.caption2)
                            .foregroundStyle(.secondary)
                            .lineLimit(2)
                    }
                }

                if let r = coordinator.imuResult {
                    IMUResultSection(result: r)
                }
            }
            .padding(4)
        }
        .frame(maxHeight: 260)
    }
}

// MARK: - Camera intrinsics

private struct CameraResultSection: View {
    let result: CameraCalibResultSwift

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            // Header with quality badge
            HStack(alignment: .firstTextBaseline) {
                Label("Camera Intrinsics", systemImage: "camera.aperture")
                    .font(.headline)
                Spacer()
                qualityBadge
            }

            Grid(alignment: .leading, horizontalSpacing: 20, verticalSpacing: 3) {
                gridRow("fx",          value: result.fx,               unit: "px")
                gridRow("fy",          value: result.fy,               unit: "px")
                gridRow("cx",          value: result.cx,               unit: "px")
                gridRow("cy",          value: result.cy,               unit: "px")
                gridRow("RMS error",   value: result.reprojectionError, unit: "px")
                gridRow("Frames used", value: Double(result.framesUsed), unit: "")
            }

            Text("Distortion  k₁ k₂ p₁ p₂ k₃")
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(result.distortionCoeffs.prefix(5)
                .map { String(format: "%+.5f", $0) }
                .joined(separator: "  "))
                .font(.caption2.monospaced())

            // Per-frame residual chart (only when more than one frame exists)
            if result.perFrameRMS.count > 0 {
                perFrameChart
            }
        }
    }

    // MARK: Quality badge

    private var qualityBadge: some View {
        let (label, color) = Self.qualityInfo(rms: result.reprojectionError)
        return Text(label)
            .font(.caption2.weight(.semibold))
            .foregroundStyle(color)
            .padding(.horizontal, 7)
            .padding(.vertical, 3)
            .background(color.opacity(0.18), in: Capsule())
    }

    // MARK: Per-frame bar chart

    private var perFrameChart: some View {
        let vals   = result.perFrameRMS
        let maxRMS = max(vals.max() ?? 1.0, 0.1)

        return VStack(alignment: .leading, spacing: 3) {
            HStack {
                Text("Per-frame residuals (\(vals.count) frames)")
                    .font(.caption2)
                    .foregroundStyle(.secondary)
                Spacer()
                Text(String(format: "max %.2f px", maxRMS))
                    .font(.caption2.monospaced())
                    .foregroundStyle(.secondary)
            }

            Canvas { ctx, size in
                let barW = size.width / CGFloat(vals.count)
                let drawH = size.height - 2

                // Bars
                for (i, rms) in vals.enumerated() {
                    let barH = CGFloat(rms / maxRMS) * drawH
                    let rect = CGRect(
                        x: CGFloat(i) * barW + 0.5,
                        y: size.height - barH,
                        width: max(barW - 1.0, 1.0),
                        height: barH
                    )
                    let c = Self.qualityColor(rms: rms)
                    ctx.fill(Path(roundedRect: rect, cornerRadius: 1), with: .color(c))
                }

                // Dashed reference line at 1.0 px (when visible)
                if maxRMS > 1.0 {
                    let y = size.height - CGFloat(1.0 / maxRMS) * drawH
                    var line = Path()
                    line.move(to:    CGPoint(x: 0,          y: y))
                    line.addLine(to: CGPoint(x: size.width, y: y))
                    ctx.stroke(line, with: .color(.white.opacity(0.35)),
                               style: StrokeStyle(lineWidth: 0.5, dash: [3, 2]))
                }
            }
            .frame(height: 44)
            .background(.white.opacity(0.05), in: RoundedRectangle(cornerRadius: 4))
        }
    }

    // MARK: Helpers

    private static func qualityInfo(rms: Double) -> (String, Color) {
        switch rms {
        case ..<0.5: return ("Excellent", .green)
        case ..<1.0: return ("Good",      .teal)
        case ..<2.0: return ("Fair",      .yellow)
        default:     return ("Poor",      .red)
        }
    }

    private static func qualityColor(rms: Double) -> Color {
        qualityInfo(rms: rms).1
    }

    private func gridRow(_ label: String, value: Double, unit: String) -> some View {
        GridRow {
            Text(label)
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(String(format: "%.4f", value) + (unit.isEmpty ? "" : " \(unit)"))
                .font(.caption2.monospaced())
                .gridColumnAlignment(.trailing)
        }
    }
}

// MARK: - IMU extrinsics

private struct IMUResultSection: View {
    let result: IMUExtrinsicsResultSwift

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            // Header with quality badge
            HStack(alignment: .firstTextBaseline) {
                Label("IMU Extrinsics  [\(result.method)]", systemImage: "gyroscope")
                    .font(.headline)
                Spacer()
                qualityBadge
            }

            Grid(alignment: .leading, horizontalSpacing: 20, verticalSpacing: 3) {
                gridRow("Rot. residual", value: result.meanRotationResidualDeg, unit: "°")
                gridRow("Pairs used",   value: Double(result.pairsUsed),        unit: "")
            }

            Text("R  (camera → IMU frame)")
                .font(.caption)
                .foregroundStyle(.secondary)

            ForEach(0..<3, id: \.self) { i in
                HStack(spacing: 0) {
                    ForEach(0..<3, id: \.self) { j in
                        Text(String(format: "%+.5f", result.rotation[i][j]))
                            .font(.caption2.monospaced())
                            .frame(maxWidth: .infinity)
                    }
                }
            }

            Text("t  (camera origin in IMU frame, m)")
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(result.translation
                .map { String(format: "%+.5f", $0) }
                .joined(separator: "   "))
                .font(.caption2.monospaced())
        }
    }

    // MARK: Quality badge

    private var qualityBadge: some View {
        let (label, color) = Self.qualityInfo(residualDeg: result.meanRotationResidualDeg)
        return Text(label)
            .font(.caption2.weight(.semibold))
            .foregroundStyle(color)
            .padding(.horizontal, 7)
            .padding(.vertical, 3)
            .background(color.opacity(0.18), in: Capsule())
    }

    private static func qualityInfo(residualDeg: Double) -> (String, Color) {
        switch residualDeg {
        case ..<2.0:  return ("Excellent", .green)
        case ..<5.0:  return ("Good",      .teal)
        case ..<10.0: return ("Fair",      .yellow)
        default:      return ("Poor",      .red)
        }
    }

    private func gridRow(_ label: String, value: Double, unit: String) -> some View {
        GridRow {
            Text(label)
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(String(format: "%.2f", value) + (unit.isEmpty ? "" : " \(unit)"))
                .font(.caption2.monospaced())
                .gridColumnAlignment(.trailing)
        }
    }
}
