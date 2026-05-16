import SwiftUI
import ARKit
import SceneKit

/// Embeds the `ARSCNView` from `ARSessionManager` so SwiftUI can display the
/// live camera feed with ARKit's built-in rendering.
struct CameraPreviewView: UIViewRepresentable {
    let sceneView: ARSCNView

    func makeUIView(context: Context) -> ARSCNView { sceneView }
    func updateUIView(_ uiView: ARSCNView, context: Context) {}
}
