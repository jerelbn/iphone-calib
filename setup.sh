#!/usr/bin/env bash
set -e

echo "=== iphone-calib setup ==="

# ---------------------------------------------------------------------------
# 1. Require Homebrew — all dependencies are managed through it.
# ---------------------------------------------------------------------------
if ! command -v brew &>/dev/null; then
  echo ""
  echo "ERROR: Homebrew is not installed."
  echo "Install it first:"
  echo ""
  echo "  /bin/bash -c \"\$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)\""
  echo ""
  exit 1
fi

# ---------------------------------------------------------------------------
# 2. Check each required Homebrew package and collect any that are missing.
#    Required formulae:
#      brew install xcodegen eigen
# ---------------------------------------------------------------------------
MISSING=()

if ! brew list xcodegen &>/dev/null; then
  MISSING+=("xcodegen")
fi

if ! brew list eigen &>/dev/null; then
  MISSING+=("eigen")
fi

if [ ${#MISSING[@]} -gt 0 ]; then
  echo ""
  echo "ERROR: The following Homebrew packages are required but not installed:"
  for pkg in "${MISSING[@]}"; do
    echo "  - $pkg"
  done
  echo ""
  echo "Install them with:"
  echo ""
  echo "  brew install ${MISSING[*]}"
  echo ""
  exit 1
fi

echo "All Homebrew dependencies found."

# ---------------------------------------------------------------------------
# 3. Create an 'Eigen' symlink pointing at the Homebrew-managed headers.
#    $(brew --prefix eigen)/include/eigen3 contains the Eigen/ header tree.
#    The symlink is named 'Eigen' to match the #include <Eigen/Dense> style.
# ---------------------------------------------------------------------------
EIGEN_HEADERS="$(brew --prefix eigen)/include/eigen3"

if [ -L "Eigen" ]; then
  CURRENT_TARGET="$(readlink Eigen)"
  if [ "$CURRENT_TARGET" != "$EIGEN_HEADERS" ]; then
    echo "Updating Eigen symlink: $CURRENT_TARGET -> $EIGEN_HEADERS"
    ln -sfn "$EIGEN_HEADERS" Eigen
  else
    echo "Eigen symlink already up to date."
  fi
elif [ -d "Eigen" ]; then
  echo "WARNING: 'Eigen/' is a real directory (not a symlink). Remove it and"
  echo "re-run this script to switch to the Homebrew-managed version."
else
  echo "Creating Eigen symlink -> $EIGEN_HEADERS"
  ln -s "$EIGEN_HEADERS" Eigen
fi

# ---------------------------------------------------------------------------
# 4. Download the official OpenCV prebuilt iOS framework from GitHub releases.
#    opencv2.framework contains arm64 device slices and all public headers.
#    It is placed in Frameworks/ which is .gitignored (~200 MB binary).
# ---------------------------------------------------------------------------
OPENCV_VERSION="4.9.0"
FRAMEWORKS_DIR="Frameworks"
OPENCV_FRAMEWORK="${FRAMEWORKS_DIR}/opencv2.framework"
OPENCV_ZIP="opencv-${OPENCV_VERSION}-ios-framework.zip"
OPENCV_URL="https://github.com/opencv/opencv/releases/download/${OPENCV_VERSION}/${OPENCV_ZIP}"

# OpenCV ships the iOS framework as a macOS-style *versioned* bundle
# (Versions/A/…) but iOS requires a *shallow* bundle (flat files at the
# framework root).  This function resolves all symlinks and removes the
# Versions/ directory so Xcode stops complaining:
#   "expected Info.plist at the root level since the platform uses shallow bundles"
flatten_opencv_framework() {
  local fw="$1"
  [[ -d "${fw}/Versions" ]] || return 0   # already flat, nothing to do

  echo "Flattening opencv2.framework to iOS shallow bundle layout..."
  local src="${fw}/Versions/Current"

  # Remove each root-level symlink first, then ditto the real content.
  # (plain cp -f refuses to overwrite when src and dst are the same inode.)

  # Binary
  rm -f "${fw}/opencv2"
  ditto "${src}/opencv2" "${fw}/opencv2"

  # Headers directory
  rm -rf "${fw}/Headers"
  ditto "${src}/Headers" "${fw}/Headers"

  # Info.plist (lives in Resources/ inside the versioned bundle)
  rm -f "${fw}/Info.plist"
  cp -f "${src}/Resources/Info.plist" "${fw}/Info.plist"

  # Modules (module map, optional)
  if [[ -d "${src}/Modules" ]]; then
    rm -rf "${fw}/Modules"
    ditto "${src}/Modules" "${fw}/Modules"
  fi

  # Remove the versioned tree; then clean up any remaining dangling symlinks.
  rm -rf "${fw}/Versions"
  find "${fw}" -maxdepth 1 -type l -delete

  # The OpenCV iOS Info.plist ships without CFBundleExecutable — iOS installd
  # requires it.  Insert it if absent.
  if ! plutil -extract CFBundleExecutable raw "${fw}/Info.plist" &>/dev/null; then
    plutil -insert CFBundleExecutable -string opencv2 "${fw}/Info.plist"
    echo "Inserted missing CFBundleExecutable into Info.plist."
  fi

  echo "Framework flattened."
}

if [ ! -d "${OPENCV_FRAMEWORK}" ]; then
  echo "Downloading OpenCV ${OPENCV_VERSION} iOS framework (~200 MB)..."
  mkdir -p "${FRAMEWORKS_DIR}"
  curl -L --progress-bar "${OPENCV_URL}" -o "${FRAMEWORKS_DIR}/${OPENCV_ZIP}"
  echo "Extracting..."
  unzip -q "${FRAMEWORKS_DIR}/${OPENCV_ZIP}" -d "${FRAMEWORKS_DIR}"
  rm "${FRAMEWORKS_DIR}/${OPENCV_ZIP}"
  flatten_opencv_framework "${OPENCV_FRAMEWORK}"
  echo "OpenCV framework ready at ./${OPENCV_FRAMEWORK}"
else
  echo "OpenCV framework already present at ./${OPENCV_FRAMEWORK}"
  flatten_opencv_framework "${OPENCV_FRAMEWORK}"
fi

# ---------------------------------------------------------------------------
# 5. Generate the Xcode project from project.yml.
# ---------------------------------------------------------------------------
echo "Generating Xcode project..."
xcodegen generate

echo ""
echo "=== Setup complete! ==="
echo "Open the project with:"
echo "  open iphone-calib.xcodeproj"
echo ""
echo "IMPORTANT: In Xcode, set your Team in:"
echo "  Target → Signing & Capabilities → Team"
echo ""
echo "ChArUco board for calibration (fits US Letter 8.5\"x11\" paper):"
echo "  Dict:          DICT_4X4_50"
echo "  Squares:       5 x 7"
echo "  Square length: 0.035 m  (35 mm)  →  board footprint 175 x 245 mm"
echo "  Marker length: 0.025 m  (25 mm)"
echo "  Generate with: python3 -c \\"
echo "    \"import cv2, cv2.aruco as aruco; board=aruco.CharucoBoard((5,7),0.035,0.025,aruco.getPredefinedDictionary(aruco.DICT_4X4_50)); img=board.generateImage((2065,2891)); cv2.imwrite('charuco_board.png', img)\""
