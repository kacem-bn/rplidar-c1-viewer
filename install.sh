#!/usr/bin/env bash
# Builds the viewer, copies it to ~/Applications and puts an alias on the Desktop.
# No administrator password needed. Safe to run again after changing the source.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
NAME="RPLIDAR C1 Viewer"; ID="local.rplidar-c1-viewer"
DEST="$HOME/Applications/$NAME.app"; LINK="$HOME/Desktop/$NAME"

if pgrep -x c1_viewer >/dev/null; then echo "Close $NAME first, then run this again." >&2; exit 1; fi
if [ -e "$DEST" ] && [ "$(/usr/libexec/PlistBuddy -c 'Print CFBundleIdentifier' "$DEST/Contents/Info.plist" 2>/dev/null)" != "$ID" ]; then
    echo "$DEST exists and is a different app. Not replaced." >&2; exit 1; fi
if [ -e "$LINK" ] && [ "$(mdls -raw -name kMDItemContentType "$LINK" 2>/dev/null)" != "com.apple.alias-file" ] \
   && ! head -c 4 "$LINK" 2>/dev/null | grep -q book; then
    echo "$LINK exists and is not an alias. Not replaced." >&2; exit 1; fi

"$HERE/build.sh"
mkdir -p "$HOME/Applications"
rm -rf "$DEST"
ditto "$HERE/$NAME.app" "$DEST"
codesign --verify --strict "$DEST"

# A real Finder alias: it shows the app icon and keeps working if the app is moved.
osascript -l JavaScript - "$DEST" "$LINK" <<'JS'
ObjC.import('Cocoa');
function run(argv) {
    const app = $.NSURL.fileURLWithPath(argv[0]), link = $.NSURL.fileURLWithPath(argv[1]);
    const data = app.bookmarkDataWithOptionsIncludingResourceValuesForKeysRelativeToURLError(1 << 10, $(), $(), null);
    if (data.isNil()) throw new Error('could not create alias data');
    if (!$.NSURL.writeBookmarkDataToURLOptionsError(data, link, 0, null)) throw new Error('could not write the alias');
    return 'Alias: ' + argv[1];
}
JS
/System/Library/Frameworks/CoreServices.framework/Frameworks/LaunchServices.framework/Support/lsregister -f "$DEST"
echo "Installed: $DEST"
