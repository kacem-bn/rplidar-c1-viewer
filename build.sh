#!/usr/bin/env bash
# Builds "RPLIDAR C1 Viewer.app" in this folder. macOS only.
# Uses only Apple's command-line tools and the Slamtec SDK in third_party (not modified).
set -euo pipefail
[ "$(uname -s)" = Darwin ] || { echo "RPLIDAR C1 Viewer only works on macOS." >&2; exit 1; }
xcode-select -p >/dev/null 2>&1 || { echo "Apple's command-line tools are missing. Run: xcode-select --install" >&2; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"
SDK="$HERE/third_party/rplidar_sdk"
APP="$HERE/RPLIDAR C1 Viewer.app"
OBJ="$(mktemp -d)"; trap 'rm -rf "$OBJ"' EXIT
INC=(-D_MACOS -I"$SDK/include" -I"$SDK/src" -I"$SDK/src/dataunpacker" -I"$SDK/src/dataunpacker/unpacker")

find "$SDK/src" -name '*.cpp' -print0 |
  xargs -0 -P 4 -I{} sh -c 'src="$1"; obj="$2/$(echo "$src" | shasum | cut -c1-12).o"; shift 2; exec clang++ -std=c++11 -O2 -w "$@" -c "$src" -o "$obj"' _ {} "$OBJ" "${INC[@]}"

mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
clang++ -std=c++14 -fobjc-arc -O2 -Wall "$HERE/src/make_icon.mm" -framework Cocoa -o "$OBJ/make_icon"
"$OBJ/make_icon" "$OBJ/icon.iconset"
iconutil -c icns "$OBJ/icon.iconset" -o "$APP/Contents/Resources/AppIcon.icns"
clang++ -std=c++14 -fobjc-arc -O2 -Wall -Wextra -Wno-unused-parameter "${INC[@]/-I/-isystem}" "$HERE/src/c1_viewer.mm" "$OBJ"/*.o \
  -framework Cocoa -framework IOKit -o "$APP/Contents/MacOS/c1_viewer"

cat > "$APP/Contents/Info.plist" <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleName</key><string>RPLIDAR C1 Viewer</string>
<key>CFBundleIdentifier</key><string>local.rplidar-c1-viewer</string>
<key>CFBundleExecutable</key><string>c1_viewer</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>1.0.1</string>
<key>CFBundleVersion</key><string>4</string>
<key>CFBundleIconFile</key><string>AppIcon</string>
<key>LSApplicationCategoryType</key><string>public.app-category.utilities</string>
<key>NSHighResolutionCapable</key><true/>
<key>LSMultipleInstancesProhibited</key><true/>
</dict></plist>
PL
codesign --force -s - "$APP" 2>/dev/null
echo "Built: $APP"
