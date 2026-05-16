import SwiftUI

struct StatusOverlayView: View {
    @ObservedObject var coordinator: CalibrationCoordinator

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            // Status row
            HStack(spacing: 6) {
                Circle()
                    .fill(statusColor)
                    .frame(width: 9, height: 9)
                Text(coordinator.statusMessage)
                    .font(.caption)
                    .foregroundStyle(.primary)
                    .lineLimit(2)
            }

            // Counters row
            HStack(spacing: 14) {
                Label("\(coordinator.totalFrameCount) frames", systemImage: "camera")
                    .font(.caption2)
                    .foregroundStyle(.secondary)

                Label(
                    "\(coordinator.detectedCount) / \(coordinator.requiredCount) detected",
                    systemImage: "checkmark.seal"
                )
                .font(.caption2)
                .foregroundStyle(coordinator.canCalibrate ? .green : .secondary)

                if coordinator.lidarAvailable {
                    Label("LiDAR", systemImage: "sensor.tag.radiowaves.forward.fill")
                        .font(.caption2)
                        .foregroundStyle(.cyan)
                }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    private var statusColor: Color {
        if coordinator.isCalibrating { return .yellow }
        if coordinator.isCollecting  { return .green  }
        return .gray
    }
}
