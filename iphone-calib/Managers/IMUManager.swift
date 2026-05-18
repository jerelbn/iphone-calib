import CoreMotion
import Foundation

/// Reads raw gyroscope and accelerometer data at 200 Hz and maintains a ring
/// buffer of timestamped IMU samples. The timestamps are on the same monotonic
/// clock as ARKit (`CACurrentMediaTime` / mach absolute time), so they can be
/// compared directly to `ARFrame.timestamp`.
final class IMUManager: ObservableObject {

    @Published private(set) var isRunning = false

    // 200 Hz gives ~6 IMU samples per 30 fps camera frame.
    static let updateInterval: TimeInterval = 1.0 / 200.0
    private static let bufferCapacity = 4000 // ~20 s at 200 Hz

    private let motionManager = CMMotionManager()
    private let queue: OperationQueue = {
        let q = OperationQueue()
        q.name = "com.calibration.imu"
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInitiated
        return q
    }()

    private var _samples: [IMUSample] = []
    private var _head = 0   // index of the oldest element once the buffer is full
    private let lock = NSLock()

    // Latest raw accelerometer reading (g), updated by the accel callback.
    // Accessed only on `queue`, so no additional lock needed.
    private var _latestAccel: SIMD3<Double> = .zero

    // Called on the IMU queue for each new sample.
    var onNewSample: ((IMUSample) -> Void)?

    // MARK: - Control

    func start() {
        guard motionManager.isAccelerometerAvailable, motionManager.isGyroAvailable else {
            print("[IMUManager] Raw accelerometer/gyro not available")
            return
        }

        motionManager.accelerometerUpdateInterval = Self.updateInterval
        motionManager.startAccelerometerUpdates(to: queue) { [weak self] data, error in
            guard let self, let data, error == nil else { return }
            // CMAccelerometerData reports in the direction of the gravitational
            // field (z ≈ -1 g when face-up). Negate to obtain specific force
            // (z ≈ +1 g when face-up), matching the ROS/Kalibr IMU convention.
            self._latestAccel = SIMD3(
                -data.acceleration.x,
                -data.acceleration.y,
                -data.acceleration.z)
        }

        motionManager.gyroUpdateInterval = Self.updateInterval
        motionManager.startGyroUpdates(to: queue) { [weak self] data, error in
            guard let self, let data, error == nil else { return }
            // Convert accelerometer from g → m/s²
            let accelMs2 = self._latestAccel * 9.80665
            let sample = IMUSample(
                timestamp: data.timestamp,
                gyroscope: SIMD3(
                    data.rotationRate.x,
                    data.rotationRate.y,
                    data.rotationRate.z),
                accelerometer: accelMs2
            )
            self.lock.lock()
            if self._samples.count < Self.bufferCapacity {
                self._samples.append(sample)
            } else {
                // O(1) circular overwrite — no element shifting.
                self._samples[self._head] = sample
                self._head = (self._head + 1) % Self.bufferCapacity
            }
            self.lock.unlock()
            self.onNewSample?(sample)
        }

        DispatchQueue.main.async { self.isRunning = true }
    }

    func stop() {
        motionManager.stopAccelerometerUpdates()
        motionManager.stopGyroUpdates()
        DispatchQueue.main.async { self.isRunning = false }
    }

    func reset() {
        lock.lock()
        _samples.removeAll(keepingCapacity: true)
        _head = 0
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
