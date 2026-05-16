import CoreMotion
import Foundation

/// Reads raw device-motion data at 200 Hz and maintains a ring buffer of
/// timestamped IMU samples. The timestamps are on the same monotonic clock as
/// ARKit (`CACurrentMediaTime` / mach absolute time), so they can be compared
/// directly to `ARFrame.timestamp`.
final class IMUManager: ObservableObject {

    @Published private(set) var isRunning = false

    // 200 Hz gives ~10 IMU samples per 60 fps camera frame.
    static let updateInterval: TimeInterval = 1.0 / 200.0
    private static let bufferCapacity = 4000 // ~20 s at 200 Hz

    private let motionManager = CMMotionManager()
    private let queue: OperationQueue = {
        let q = OperationQueue()
        q.name = "com.calibration.imu"
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInteractive
        return q
    }()

    private var _samples: [IMUSample] = []
    private let lock = NSLock()

    // Called on the IMU queue for each new sample.
    var onNewSample: ((IMUSample) -> Void)?

    // MARK: - Control

    func start() {
        guard motionManager.isDeviceMotionAvailable else {
            print("[IMUManager] Device motion not available")
            return
        }
        motionManager.deviceMotionUpdateInterval = Self.updateInterval
        motionManager.startDeviceMotionUpdates(
            using: .xArbitraryZVertical,
            to: queue
        ) { [weak self] motion, error in
            guard let self, let motion, error == nil else { return }
            let sample = IMUSample(
                timestamp: motion.timestamp,
                gyroscope: SIMD3(
                    motion.rotationRate.x,
                    motion.rotationRate.y,
                    motion.rotationRate.z),
                accelerometer: SIMD3(
                    // userAcceleration is in g; gravity is in g; combine and convert to m/s²
                    (motion.userAcceleration.x + motion.gravity.x) * 9.80665,
                    (motion.userAcceleration.y + motion.gravity.y) * 9.80665,
                    (motion.userAcceleration.z + motion.gravity.z) * 9.80665)
            )
            self.lock.lock()
            self._samples.append(sample)
            if self._samples.count > Self.bufferCapacity {
                self._samples.removeFirst()
            }
            self.lock.unlock()
            self.onNewSample?(sample)
        }
        DispatchQueue.main.async { self.isRunning = true }
    }

    func stop() {
        motionManager.stopDeviceMotionUpdates()
        DispatchQueue.main.async { self.isRunning = false }
    }

    func reset() {
        lock.lock()
        _samples.removeAll(keepingCapacity: true)
        lock.unlock()
    }

    // MARK: - Query

    /// Returns all samples with timestamps in the half-open interval [startTime, endTime].
    func samples(from startTime: Timestamp, to endTime: Timestamp) -> [IMUSample] {
        lock.lock()
        defer { lock.unlock() }
        return _samples.filter { $0.timestamp >= startTime && $0.timestamp <= endTime }
    }
}
