import SwiftUI
import CoreMedia

struct CameraControlPanel: View {
    @ObservedObject var arManager: ARSessionManager
    @ObservedObject var coordinator: CalibrationCoordinator
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section("Lens") {
                    segmentRow(
                        options: arManager.availableLenses,
                        selected: arManager.activeLens,
                        label: \.rawValue
                    ) { arManager.switchLens(to: $0) }
                }

                Section("Frame Rate") {
                    segmentRow(
                        options: CameraFPS.allCases,
                        selected: arManager.selectedFPS,
                        label: \.rawValue
                    ) { arManager.selectedFPS = $0 }
                }

                Section("Resolution") {
                    segmentRow(
                        options: CameraResolution.allCases,
                        selected: arManager.selectedResolution,
                        label: \.rawValue
                    ) { arManager.selectedResolution = $0 }
                }

                Section("Exposure") {
                    Toggle("Auto", isOn: $arManager.isAutoExposure)

                    if !arManager.isAutoExposure {
                        // Shutter speed
                        VStack(alignment: .leading, spacing: 6) {
                            HStack {
                                Text("Shutter")
                                Spacer()
                                Text(formattedDuration)
                                    .foregroundStyle(.secondary)
                                    .monospacedDigit()
                            }
                            Slider(value: $arManager.exposureDurationNorm, in: 0...1)
                                .tint(.accentColor)
                        }
                        .padding(.vertical, 2)

                        // ISO
                        VStack(alignment: .leading, spacing: 6) {
                            HStack {
                                Text("ISO")
                                Spacer()
                                Text("ISO \(Int(currentISO))")
                                    .foregroundStyle(.secondary)
                                    .monospacedDigit()
                            }
                            Slider(value: $arManager.isoNorm, in: 0...1)
                                .tint(.orange)
                        }
                        .padding(.vertical, 2)
                    }
                }

                if !arManager.isAutoExposure {
                    Section {
                        LabeledContent("Min shutter", value: formattedSeconds(arManager.minExposureDuration))
                        LabeledContent("Max shutter", value: formattedSeconds(arManager.maxExposureDuration))
                        LabeledContent("ISO range", value: "ISO \(Int(arManager.minISO)) – \(Int(arManager.maxISO))")
                    } header: {
                        Text("Device limits")
                    }
                    .foregroundStyle(.secondary)
                }

                Section("IMU") {
                    Toggle("Show IMU Readings", isOn: $coordinator.showIMUDisplay)
                }
            }
            .navigationTitle("Camera Controls")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Done") { dismiss() }
                }
            }
        }
    }

    // MARK: - Segment toggle row

    /// Renders an HStack of tappable buttons that mimic a segmented control.
    /// Using Buttons (not Picker) avoids the SwiftUI Form/List tap-interception
    /// bug that prevents segmented Pickers from registering touches.
    @ViewBuilder
    private func segmentRow<T: Identifiable & Equatable>(
        options: [T],
        selected: T,
        label: KeyPath<T, String>,
        onSelect: @escaping (T) -> Void
    ) -> some View {
        HStack(spacing: 3) {
            ForEach(options) { option in
                let isSelected = option == selected
                Button {
                    onSelect(option)
                } label: {
                    Text(option[keyPath: label])
                        .font(.subheadline.weight(isSelected ? .semibold : .regular))
                        .frame(maxWidth: .infinity)
                        .padding(.vertical, 7)
                        .background(
                            isSelected
                                ? Color.accentColor.opacity(0.18)
                                : Color(uiColor: .tertiarySystemFill)
                        )
                        .foregroundStyle(isSelected ? Color.accentColor : Color.primary)
                        .clipShape(RoundedRectangle(cornerRadius: 7))
                }
                .buttonStyle(.plain)
            }
        }
        .padding(.vertical, 2)
    }

    // MARK: - Helpers

    private var currentDurationSeconds: Double {
        let logMin = log(max(arManager.minExposureDuration, 1e-9))
        let logMax = log(max(arManager.maxExposureDuration, 1e-9))
        return exp(logMin + arManager.exposureDurationNorm * (logMax - logMin))
    }

    private var currentISO: Double {
        arManager.minISO + arManager.isoNorm * (arManager.maxISO - arManager.minISO)
    }

    private var formattedDuration: String {
        formattedSeconds(currentDurationSeconds)
    }

    private func formattedSeconds(_ dur: Double) -> String {
        let frac = 1.0 / dur
        if frac >= 2 {
            return "1/\(Int(frac.rounded())) s"
        } else {
            return String(format: "%.0f ms", dur * 1000)
        }
    }
}
