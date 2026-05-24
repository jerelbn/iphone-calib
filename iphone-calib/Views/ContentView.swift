import SwiftUI

struct ContentView: View {
    @StateObject private var coordinator = CalibrationCoordinator()
    @State private var showResults = true
    @State private var showCameraControls = false
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.verticalSizeClass) private var verticalSizeClass

    private var isLandscape: Bool { verticalSizeClass == .compact }
    private var isCompactPortraitWidth: Bool {
        UIScreen.main.bounds.width <= 375
    }

    var body: some View {
        ZStack {

            // ── Live camera feed ──────────────────────────────────────────
            CameraPreviewView(previewView: coordinator.arManager.previewView)
                .ignoresSafeArea()

            // ── ChArUco detection overlay (refreshed at ~10 fps) ──────────
            if let overlay = coordinator.detectionOverlay {
                Image(uiImage: overlay)
                    .resizable()
                    .aspectRatio(contentMode: .fit)
                    .ignoresSafeArea()
                    .allowsHitTesting(false)
                    .opacity(1.0)
            }

            // ── IMU live readings (shown while collecting in IMU mode) ─────
            if coordinator.calibrationMode == .imuExtrinsics,
               let sample = coordinator.latestIMUSample {
                VStack {
                    Spacer()
                    HStack {
                        Spacer()
                        IMUReadingsView(sample: sample, history: coordinator.imuHistory)
                            .frame(maxWidth: 280)
                            .padding(.trailing, 14)
                            .padding(.bottom, isLandscape ? 14 : 200)
                    }
                }
                .ignoresSafeArea()
                .allowsHitTesting(false)
            }

            // ── HUD — portrait vs landscape ───────────────────────────────
            if isLandscape {
                landscapeHUD
            } else {
                portraitHUD
            }

            // ── Calibrating spinner (centred) ─────────────────────────────
            if coordinator.isCalibrating {
                ProgressView("Calibrating…")
                    .padding(20)
                    .background(.ultraThinMaterial)
                    .clipShape(RoundedRectangle(cornerRadius: 12))
            }
        }
        .onAppear {
            coordinator.arManager.start()
        }
        .onChange(of: scenePhase) { phase in
            switch phase {
            case .active:     coordinator.arManager.start()
            case .background: coordinator.arManager.stop()
            default:          break
            }
        }
        .sheet(isPresented: $showCameraControls) {
            CameraControlPanel(arManager: coordinator.arManager)
                .presentationDetents([.medium])
        }
    }

    // MARK: - Portrait layout (top bar + bottom button bar)

    private var portraitHUD: some View {
        VStack(spacing: 0) {
            pickerAndStatus
                .padding(.horizontal)
                .padding(.vertical, 10)
                .background(.ultraThinMaterial)

            Spacer()

            if coordinator.hasResults {
                VStack(spacing: 0) {
                    Button {
                        withAnimation(.easeInOut(duration: 0.2)) { showResults.toggle() }
                    } label: {
                        HStack {
                            Text("Results")
                                .font(.caption.weight(.semibold))
                            Spacer()
                            Image(systemName: showResults ? "chevron.down" : "chevron.up")
                                .font(.caption2)
                        }
                        .foregroundStyle(.primary)
                        .padding(.horizontal, 12)
                        .padding(.vertical, 8)
                    }

                    if showResults {
                        Divider()
                        ResultsView(coordinator: coordinator)
                            .padding()
                    }
                }
                .background(.ultraThinMaterial)
                .clipShape(RoundedRectangle(cornerRadius: 14))
                .padding(.horizontal)
                .padding(.bottom, 8)
            }

            // Stacked icon + caption label (tab-bar style): reliably fits
            // three buttons across any iPhone width or Dynamic Type size.
            HStack(spacing: 0) {
                resetButton(compact: isCompactPortraitWidth)
                middleButton(compact: isCompactPortraitWidth)
                calibrateButton(compact: isCompactPortraitWidth)
            }
            .padding(.horizontal, 8)
            .padding(.vertical, 6)
            .background(.ultraThinMaterial)
        }
    }

    // MARK: - Landscape layout (leading sidebar)

    private var landscapeHUD: some View {
        GeometryReader { proxy in
            let compactHeight = proxy.size.height < 390

            HStack(spacing: 0) {
                VStack(spacing: 0) {
                    pickerAndStatus
                        .padding(.horizontal, 8)
                        .padding(.vertical, 8)

                    if coordinator.hasResults {
                        VStack(spacing: 0) {
                            Button {
                                withAnimation(.easeInOut(duration: 0.2)) { showResults.toggle() }
                            } label: {
                                HStack {
                                    Text("Results")
                                        .font(.caption.weight(.semibold))
                                    Spacer()
                                    Image(systemName: showResults ? "chevron.down" : "chevron.up")
                                        .font(.caption2)
                                }
                                .foregroundStyle(.primary)
                                .padding(.horizontal, 8)
                                .padding(.vertical, 6)
                            }

                            if showResults {
                                Divider()
                                ResultsView(coordinator: coordinator)
                                    .frame(maxHeight: compactHeight ? 60 : 100)
                                    .padding(8)
                            }
                        }
                        .background(.regularMaterial)
                        .clipShape(RoundedRectangle(cornerRadius: 10))
                        .padding(.horizontal, 8)
                        .padding(.bottom, 6)
                    }

                    Spacer(minLength: 0)

                    if compactHeight {
                        HStack(spacing: 6) {
                            resetButton(compact: true)
                            middleButton(compact: true)
                            calibrateButton(compact: true)
                        }
                        .padding(8)
                    } else {
                        VStack(spacing: 4) {
                            resetButton(compact: false)
                            middleButton(compact: false)
                            calibrateButton(compact: false)
                        }
                        .padding(8)
                        .layoutPriority(1)
                    }
                }
                .frame(width: compactHeight ? 250 : 220)
                .background(.ultraThinMaterial)

                Spacer()
            }
        }
    }

    // MARK: - Shared header (background applied at call site)

    private var pickerAndStatus: some View {
        VStack(spacing: 8) {
            HStack(spacing: 8) {
                Picker("Mode", selection: $coordinator.calibrationMode) {
                    ForEach(CalibrationMode.allCases, id: \.self) { mode in
                        Text(mode.rawValue).tag(mode)
                    }
                }
                .pickerStyle(.segmented)
                .disabled(coordinator.isCollecting || coordinator.isCalibrating)

                Button {
                    showCameraControls = true
                } label: {
                    Image(systemName: "camera.filters")
                        .font(.system(size: 15, weight: .medium))
                }
                .buttonStyle(.bordered)
                .tint(coordinator.arManager.isAutoExposure ? .secondary : .yellow)
            }

            StatusOverlayView(coordinator: coordinator)
        }
    }

    // MARK: - Individual buttons

    private func resetButton(compact: Bool) -> some View {
        controlButton("Reset", icon: "arrow.counterclockwise", tint: .orange,
                      disabled: coordinator.isCalibrating, compact: compact) { coordinator.reset() }
    }

    @ViewBuilder
    private func middleButton(compact: Bool) -> some View {
        if coordinator.calibrationMode == .cameraIntrinsics {
            controlButton("Capture", icon: "camera.circle.fill", tint: .green,
                          disabled: coordinator.isCalibrating, compact: compact) { coordinator.captureIntrinsicsFrame() }
        } else if coordinator.calibrationMode == .homographies {
            controlButton("Set KF", icon: "viewfinder", tint: .yellow,
                          disabled: false, compact: compact) { coordinator.setKeyframe() }
        } else if coordinator.isCollecting {
            controlButton("Stop", icon: "stop.circle.fill", tint: .red,
                          disabled: false, compact: compact) { coordinator.stopCollection() }
        } else {
            controlButton("Start", icon: "record.circle", tint: .green,
                          disabled: coordinator.isCalibrating, compact: compact) { coordinator.startCollection() }
        }
    }

    private func calibrateButton(compact: Bool) -> some View {
        controlButton("Calibrate", icon: "waveform.path.ecg", tint: .blue,
                      disabled: !coordinator.canCalibrate || coordinator.isCalibrating, compact: compact) { coordinator.runCalibration() }
    }

    /// Portrait: icon stacked above caption text (tab-bar style) — always fits
    ///           in the ~90 pt content width per button on the narrowest iPhone.
    /// Landscape: standard side-by-side label — the 220 pt sidebar has plenty of room.
    private func controlButton(
        _ title: String,
        icon: String,
        tint: Color,
        disabled: Bool,
        compact: Bool,
        action: @escaping () -> Void
    ) -> some View {
        Button(action: action) {
            if compact {
                Image(systemName: icon)
                    .font(.system(size: 18, weight: .semibold))
                    .frame(maxWidth: .infinity)
            } else {
                if isLandscape {
                    Label(title, systemImage: icon)
                        .lineLimit(1)
                        .minimumScaleFactor(0.75)
                        .frame(maxWidth: .infinity)
                } else {
                    VStack(spacing: 2) {
                        Image(systemName: icon)
                            .font(.system(size: 20))
                        Text(title)
                            .font(.caption2)
                            .lineLimit(1)
                            .minimumScaleFactor(0.75)
                    }
                    .frame(maxWidth: .infinity)
                }
            }
        }
        .buttonStyle(.borderedProminent)
        .tint(tint)
        .disabled(disabled)
        .padding(.horizontal, compact ? 2 : 4)
    }
}

