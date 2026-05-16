import Foundation

/// Joins ARKit camera frames with the IMU ring buffer to produce `SyncedFrame`
/// values that carry the IMU samples collected since the previous frame.
///
/// Thread safety: `onSyncedFrame` is called from whatever queue ARKit uses to
/// deliver frames (typically a serial background queue).
final class SensorSyncManager {

    var onSyncedFrame: ((SyncedFrame) -> Void)?

    private let imuManager: IMUManager
    private var prevFrameTimestamp: Timestamp = 0

    init(arSessionManager: ARSessionManager, imuManager: IMUManager) {
        self.imuManager = imuManager
        arSessionManager.onNewFrame = { [weak self] frame in
            self?.handle(frame)
        }
    }

    func reset() {
        prevFrameTimestamp = 0
    }

    // MARK: - Private

    private func handle(_ frame: SyncedFrame) {
        // Collect all IMU samples between the last frame and this one.
        let windowStart = prevFrameTimestamp > 0
            ? prevFrameTimestamp
            : frame.timestamp - IMUManager.updateInterval * 2
        let windowEnd = frame.timestamp

        let imuWindow = imuManager.samples(from: windowStart, to: windowEnd)
        prevFrameTimestamp = frame.timestamp

        let synced = SyncedFrame(
            timestamp:      frame.timestamp,
            cameraImage:    frame.cameraImage,
            intrinsics:     frame.intrinsics,
            depthSample:    frame.depthSample,
            imuSamplesWindow: imuWindow
        )
        onSyncedFrame?(synced)
    }
}
