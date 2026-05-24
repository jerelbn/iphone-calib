import SwiftUI
import CoreMedia

struct CameraControlPanel: View {
    @ObservedObject var arManager: ARSessionManager
    @ObservedObject var coordinator: CalibrationCoordinator
    @Environment(\..dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section("Camera") {
                    Picker("Lens", selection: Binding(
                        get: { arManager.activeLens },
                        set: { arManager.switchLens(to: $0) }
                    )) {
                        ForEach(arManager.availableLenses) { lens in
                            Text(lens.rawValue).tag(lens)
                        }
                    }

                    Picker("FPS", selection: $arManager.selectedFPS) {
                        ForEach(CameraFPS.allCases) { fps in
                            Text(fps.rawValue).tag(fps)
                        }
                    }

                    Picker("Resolution", selection: $arManager.selectedResolution) {
                        ForEach(CameraResolution.allCases) { res in
                            Text(res.rawValue).tag(res)
                        }
                    }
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
