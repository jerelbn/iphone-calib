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
            Label("Camera Intrinsics", systemImage: "camera.aperture")
                .font(.headline)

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
        }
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
            Label("IMU Extrinsics  [\(result.method)]", systemImage: "gyroscope")
                .font(.headline)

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
}
