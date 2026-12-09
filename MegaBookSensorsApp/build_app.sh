#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
OUT_DIR="${HERE}/out"
OUT_APP="${OUT_DIR}/MegaBookSensors.app"
INSTALL_APP="/Applications/MegaBookSensors.app"
DO_INSTALL=0
if [[ "${1:-}" == "--install" ]]; then
  DO_INSTALL=1
fi

rm -rf "${OUT_APP}"
mkdir -p "${OUT_APP}/Contents/MacOS" "${OUT_APP}/Contents/Resources"

echo "== Building rotate_display helper =="
xcrun clang -O2 -Wall -Wextra \
  -framework CoreGraphics -framework CoreFoundation -framework IOKit -framework ApplicationServices \
  "${HERE}/rotate_display.c" -o "${OUT_APP}/Contents/MacOS/rotate_display"

echo "== Building MegaBookSensors.app =="
xcrun clang -O2 -Wall -Wextra -fobjc-arc \
  -framework Cocoa -framework CoreGraphics -lm \
  "${HERE}/MegaBookSensors.m" -o "${OUT_APP}/Contents/MacOS/MegaBookSensors"

chmod +x "${OUT_APP}/Contents/MacOS/MegaBookSensors" "${OUT_APP}/Contents/MacOS/rotate_display"
if [[ -f "${HERE}/AppIcon.icns" ]]; then
  cp "${HERE}/AppIcon.icns" "${OUT_APP}/Contents/Resources/AppIcon.icns"
fi

cat > "${OUT_APP}/Contents/Info.plist" <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleDevelopmentRegion</key>
  <string>zh_CN</string>
  <key>CFBundleExecutable</key>
  <string>MegaBookSensors</string>
  <key>CFBundleIconFile</key>
  <string>AppIcon</string>
  <key>CFBundleIdentifier</key>
  <string>io.github.megabook.sensors</string>
  <key>CFBundleInfoDictionaryVersion</key>
  <string>6.0</string>
  <key>CFBundleName</key>
  <string>MegaBookSensors</string>
  <key>CFBundleDisplayName</key>
  <string>MegaBook Sensors</string>
  <key>CFBundlePackageType</key>
  <string>APPL</string>
  <key>CFBundleShortVersionString</key>
  <string>1.0</string>
  <key>CFBundleVersion</key>
  <string>1</string>
  <key>LSMinimumSystemVersion</key>
  <string>13.0</string>
  <key>LSUIElement</key>
  <true/>
  <key>NSHighResolutionCapable</key>
  <true/>
</dict>
</plist>
EOF

plutil -lint "${OUT_APP}/Contents/Info.plist"
codesign --force --deep --sign - "${OUT_APP}"
echo "Built: ${OUT_APP}"

if [[ "${DO_INSTALL}" == "1" ]]; then
  pkill -x MegaBookSensors 2>/dev/null || true
  sleep 0.3
  rm -rf "${INSTALL_APP}"
  cp -R "${OUT_APP}" "${INSTALL_APP}"
  touch "${INSTALL_APP}"
  /System/Library/Frameworks/CoreServices.framework/Frameworks/LaunchServices.framework/Support/lsregister -f "${INSTALL_APP}" >/dev/null 2>&1 || true
  open "${INSTALL_APP}"
  echo "Installed & launched: ${INSTALL_APP}"
fi
