# iphone-calib

An iOS app for camera intrinsic calibration using a ChArUco board, OpenCV detection, and GTSAM nonlinear optimization. Runs entirely on-device with live preview and IMU data collection.

## Features

- **Camera intrinsics** — detect ChArUco corners across multiple frames and solve for fx, fy, cx, cy, k1, k2, p1, p2, k3 via Levenberg-Marquardt
- **Live overlay** — ChArUco corner detections drawn at hardware-limited rate (background serial queue, skip-if-busy)
- **IMU live view** — real-time gyroscope and accelerometer readings with a 5-second scrolling history chart
- **Manual/auto exposure** — shutter and ISO sliders with 30 ms debounce
- **Lens selection** — ultrawide (default), wide-angle, telephoto
- **Persistence** — calibration results saved to `Documents/camera_calibration.json`

## Requirements

- macOS with Xcode 15+
- Homebrew
- Physical iPhone running iOS 17+ (simulator not supported — no camera/IMU)

## Setup

```bash
brew install xcodegen eigen
./setup.sh
open iphone-calib.xcodeproj
```

`setup.sh` will:
1. Verify Homebrew dependencies
2. Create an `Eigen` symlink to the Homebrew-managed headers
3. Download the OpenCV 4.9.0 iOS framework (~200 MB) into `Frameworks/`
4. Flatten it to a shallow iOS bundle layout
5. Run `xcodegen generate` to produce the Xcode project

After opening in Xcode, set your **Team** under *Target → Signing & Capabilities*.

## ChArUco Board

Print at physical size (fits US Letter 8½" × 11"):

| Parameter     | Value                  |
|---------------|------------------------|
| Dictionary    | `DICT_4X4_50`          |
| Squares       | 5 × 7                  |
| Square length | 35 mm (board: 175×245 mm) |
| Marker length | 25 mm                  |

Generate the board image:

```bash
python3 -c "
import cv2, cv2.aruco as aruco
board = aruco.CharucoBoard((5,7), 0.035, 0.025, aruco.getPredefinedDictionary(aruco.DICT_4X4_50))
img = board.generateImage((2065, 2891))
cv2.imwrite('charuco_board.png', img)
"
```

## Usage

1. Point the camera at the printed ChArUco board — detected corners appear as green circles
2. Tap **Capture** to accumulate frames (≥ 15 required)
3. Tap **Calibrate** to run the solver
4. Results are displayed in the collapsible panel and auto-saved to `Documents/camera_calibration.json`

Tap **Reset** to clear all data and start over.

## IMU Coordinate Frame

The app reads raw gyroscope and accelerometer data at 200 Hz via `CMMotionManager`. The axes follow the CoreMotion **device reference frame** (portrait orientation as the reference):

```
        Y (+up, toward top button)
        ↑
        │
        │   Z (+out of screen, toward viewer)
        │  ↗
        └──────→ X (+right)
```

- **Gyroscope** — angular velocity in rad/s, right-hand rule, raw device frame (no attitude applied)
- **Accelerometer** — `CMAccelerometerData` reports in the direction of the gravitational field; the app **negates** it to obtain **specific force** (ROS/Kalibr convention). When the phone lies flat face-up, z ≈ +9.81 m/s²

The **rear cameras** point out the back of the phone, so their optical axis is **−Z** in the device frame. Any camera-to-IMU extrinsic will reflect this: expect a rotation of ~180° around X between the rear camera and the IMU frame.

## Project Structure

```
iphone-calib/
  Calibration/
    CameraCalibrator.{h,mm}   # ChArUco detection + GTSAM intrinsics solver (ObjC++)
  Managers/
    ARSessionManager.swift     # AVCaptureSession, preview layer, camera config
    IMUManager.swift           # CMMotionManager at 200 Hz
    SensorSyncManager.swift    # Associates IMU windows to camera frames
  Models/
    CalibrationCoordinator.swift  # @MainActor state manager
    SensorModels.swift            # IMUSample, SyncedFrame, result types
  Views/
    CameraPreviewView.swift    # UIViewRepresentable + CAShapeLayer overlays
    ContentView.swift          # Root SwiftUI layout (portrait + landscape)
    CameraControlPanel.swift   # Lens, FPS, resolution, exposure controls
    StatusOverlayView.swift    # Frame/detection counters
    IMUReadingsView.swift      # Live gyro/accel + 5 s history chart
    ResultsView.swift          # Calibration result display
Frameworks/                    # Downloaded by setup.sh (.gitignored)
  opencv2.framework            # OpenCV 4.9.0 iOS arm64
  gtsam/                       # GTSAM prebuilt static libs + headers
  boost/                       # Boost prebuilt static libs + headers
project.yml                    # XcodeGen project spec
setup.sh                       # One-shot environment setup
```

## Dependencies

| Library  | Version | How obtained              |
|----------|---------|---------------------------|
| OpenCV   | 4.9.0   | Downloaded by `setup.sh`  |
| GTSAM    | 4.x     | Prebuilt in `Frameworks/` |
| Boost    | 1.x     | Prebuilt in `Frameworks/` |
| Eigen    | 3.x     | Homebrew symlink          |
| Charts   | (Swift) | CocoaPods                 |

## Notes

- Only the ultrawide lens is used by default; it can be changed at runtime from the camera control panel
- IMU accelerometer sign is negated (ROS/Kalibr convention: specific force, not gravity field)
- The app targets physical hardware only; `arm64` is excluded from simulator builds