import SwiftUI

/// Floating panel that displays live gyroscope and accelerometer readings with
/// a bidirectional bar indicator per axis.  Shown during IMU extrinsics collection.
struct IMUReadingsView: View {
    let sample: IMUSample

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            sensorBlock(
                icon:  "gyroscope",
                label: "Gyroscope",
                unit:  "rad/s",
                x: sample.gyroscope.x,
                y: sample.gyroscope.y,
                z: sample.gyroscope.z,
                range: 5.0
            )

            Divider().opacity(0.4)

            sensorBlock(
                icon:  "move.3d",
                label: "Accelerometer",
                unit:  "m/s²",
                x: sample.accelerometer.x,
                y: sample.accelerometer.y,
                z: sample.accelerometer.z,
                range: 40.0
            )
        }
        .padding(.horizontal, 10)
        .padding(.vertical, 8)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 10))
    }

    // MARK: - Sensor block

    private func sensorBlock(
        icon: String, label: String, unit: String,
        x: Double, y: Double, z: Double,
        range: Double
    ) -> some View {
        VStack(alignment: .leading, spacing: 3) {
            Label("\(label)  \(unit)", systemImage: icon)
                .font(.caption2.weight(.semibold))
                .foregroundStyle(.secondary)
            axisRow("x", value: x, range: range)
            axisRow("y", value: y, range: range)
            axisRow("z", value: z, range: range)
        }
    }

    // MARK: - Single axis row

    private func axisRow(_ axis: String, value: Double, range: Double) -> some View {
        HStack(spacing: 6) {
            // Axis label
            Text(axis)
                .font(.caption2.monospaced())
                .foregroundStyle(.secondary)
                .frame(width: 8, alignment: .leading)

            // Numeric value
            Text(String(format: "%+6.2f", value))
                .font(.caption2.monospaced())
                .frame(width: 46, alignment: .trailing)
                .foregroundStyle(.primary)

            // Bidirectional bar
            BiBar(value: value, range: range)
                .frame(height: 5)
        }
    }
}

// MARK: - Bidirectional bar

private struct BiBar: View {
    let value: Double
    let range: Double

    var body: some View {
        Canvas { ctx, size in
            let mid  = size.width / 2
            let norm = max(-1.0, min(1.0, value / range))
            let barW = CGFloat(abs(norm)) * mid
            let barX = norm >= 0 ? mid : mid - barW

            // Track
            ctx.fill(
                Path(roundedRect: CGRect(x: 0, y: 1, width: size.width, height: 4),
                     cornerRadius: 2),
                with: .color(.white.opacity(0.12)))

            // Filled bar
            if barW > 0.5 {
                ctx.fill(
                    Path(roundedRect: CGRect(x: barX, y: 1, width: barW, height: 4),
                         cornerRadius: 2),
                    with: .color(barColor(abs(norm))))
            }

            // Centre tick
            ctx.fill(
                Path(CGRect(x: mid - 0.5, y: 0, width: 1, height: 6)),
                with: .color(.white.opacity(0.45)))
        }
    }

    private func barColor(_ absNorm: Double) -> Color {
        switch absNorm {
        case ..<0.5: return .green
        case ..<0.8: return .yellow
        default:     return .red
        }
    }
}
