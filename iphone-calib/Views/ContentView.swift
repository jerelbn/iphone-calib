import SwiftUI

struct ContentView: View {
    @StateObject private var coordinator = CalibrationCoordinator()

    var body: some View {
        ZStack(alignment: .top) {

            // ── Live camera feed ──────────────────────────────────────────
            CameraPreviewView(sceneView: coordinator.arManager.sceneView)
                .ignoresSafeArea()

            // ── ChArUco detection overlay (refreshed at ~10 fps) ──────────
            if let overlay = coordinator.detectionOverlay {
                Image(uiImage: overlay)
                    .resizable()
                    .aspectRatio(contentMode: .fill)
                    .ignoresSafeArea()
                    .allowsHitTesting(false)
                    .opacity(0.65)
            }

            // ── HUD ───────────────────────────────────────────────────────
            VStack(spacing: 0) {

                // Top bar: mode picker + status
                VStack(spacing: 8) {
                    Picker("Mode", selection: $coordinator.calibrationMode) {
                        ForEach(CalibrationMode.allCases, id: \.self) { mode in
                            Text(mode.rawValue).tag(mode)
                        }
                    }
                    .pickerStyle(.segmented)
                    .disabled(coordinator.isCollecting || coordinator.isCalibrating)

                    StatusOverlayView(coordinator: coordinator)
                }
                .padding(.horizontal)
                .padding(.vertical, 10)
                .background(.ultraThinMaterial)

                Spacer()

                // Results panel
                if coordinator.hasResults {
                    ResultsView(coordinator: coordinator)
                        .padding()
                        .background(.ultraThinMaterial)
                        .clipShape(RoundedRectangle(cornerRadius: 14))
                        .padding(.horizontal)
                        .padding(.bottom, 8)
                }

                // Control buttons bar
                HStack(spacing: 0) {
                    // Reset
                    Button {
                        coordinator.reset()
                    } label: {
                        Label("Reset", systemImage: "arrow.counterclockwise")
                            .frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.borderedProminent)
                    .tint(.orange)
                    .disabled(coordinator.isCalibrating)
                    .padding(.horizontal, 6)

                    // Start / Stop
                    if coordinator.isCollecting {
                        Button {
                            coordinator.stopCollection()
                        } label: {
                            Label("Stop", systemImage: "stop.circle.fill")
                                .frame(maxWidth: .infinity)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(.red)
                        .padding(.horizontal, 6)
                    } else {
                        Button {
                            coordinator.startCollection()
                        } label: {
                            Label("Start", systemImage: "record.circle")
                                .frame(maxWidth: .infinity)
                        }
                        .buttonStyle(.borderedProminent)
                        .tint(.green)
                        .disabled(coordinator.isCalibrating)
                        .padding(.horizontal, 6)
                    }

                    // Calibrate
                    Button {
                        coordinator.runCalibration()
                    } label: {
                        Label("Calibrate", systemImage: "waveform.path.ecg")
                            .frame(maxWidth: .infinity)
                    }
                    .buttonStyle(.borderedProminent)
                    .tint(.blue)
                    .disabled(!coordinator.canCalibrate || coordinator.isCalibrating)
                    .padding(.horizontal, 6)
                }
                .padding()
                .background(.ultraThinMaterial)
            }

            // Calibrating spinner
            if coordinator.isCalibrating {
                ProgressView("Calibrating…")
                    .padding(20)
                    .background(.ultraThinMaterial)
                    .clipShape(RoundedRectangle(cornerRadius: 12))
            }
        }
        .onAppear {
            // Start AR session immediately so the camera preview is live
            coordinator.arManager.start()
        }
    }
}
