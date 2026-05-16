import ARKit
import SceneKit

/// Drives an ARKit world-tracking session and exposes raw camera frames and
/// LiDAR depth maps. The `ARSCNView` is used as the render target so that the
/// standard ARKit camera background is displayed automatically.
final class ARSessionManager: NSObject, ObservableObject, ARSessionDelegate {

    @Published private(set) var isRunning      = false
    @Published private(set) var supportsLiDAR  = false

    /// The underlying ARKit session shared with the preview view.
    let arSession = ARSession()

    /// SwiftUI embeds this view to show the live camera feed.
    let sceneView: ARSCNView = {
        let v = ARSCNView()
        v.automaticallyUpdatesLighting = false
        v.showsStatistics = false
        v.scene = SCNScene()
        return v
    }()

    /// Delivers every new frame on an arbitrary background queue.
    /// Consumers must dispatch to the main actor themselves if needed.
    var onNewFrame: ((SyncedFrame) -> Void)?

    private var lastFrameTimestamp: Timestamp = 0

    override init() {
        super.init()
        supportsLiDAR = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        sceneView.session = arSession
        arSession.delegate = self
    }

    // MARK: - Lifecycle

    func start() {
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity

        // Enable LiDAR depth if the device supports it
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }

        // Pick highest-resolution video format for sub-pixel calibration accuracy
        if let bestFormat = ARWorldTrackingConfiguration.supportedVideoFormats.max(
            by: { $0.imageResolution.width < $1.imageResolution.width }
        ) {
            config.videoFormat = bestFormat
        }

        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
        DispatchQueue.main.async { self.isRunning = true }
    }

    func stop() {
        arSession.pause()
        DispatchQueue.main.async { self.isRunning = false }
    }

    func reset() {
        stop()
        lastFrameTimestamp = 0
    }

    // MARK: - ARSessionDelegate

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let ts = frame.timestamp

        // --- ARKit intrinsics (column-major simd_float3x3) ---
        // col 0: (fx,  0,  0)
        // col 1: ( 0, fy,  0)
        // col 2: (cx, cy,  1)
        let K = frame.camera.intrinsics
        let w = Int(frame.camera.imageResolution.width)
        let h = Int(frame.camera.imageResolution.height)
        let intrinsics = CameraIntrinsics(
            fx: K[0][0], fy: K[1][1],
            cx: K[2][0], cy: K[2][1],
            imageWidth: w, imageHeight: h
        )

        // --- LiDAR depth ---
        var depthSample: DepthSample?
        if let sd = frame.sceneDepth {
            depthSample = DepthSample(
                timestamp: ts,
                depthMap: sd.depthMap,
                confidenceMap: sd.confidenceMap
            )
        }

        let syncedFrame = SyncedFrame(
            timestamp: ts,
            cameraImage: frame.capturedImage,
            intrinsics: intrinsics,
            depthSample: depthSample,
            imuSamplesWindow: []   // filled by SensorSyncManager
        )

        lastFrameTimestamp = ts
        onNewFrame?(syncedFrame)
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        print("[ARSessionManager] Session error: \(error.localizedDescription)")
    }
}
