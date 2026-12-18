#!/usr/bin/env bash
# Instala a compilação local sobre uma cópia privada do runtime oficial.
set -euo pipefail
plans=$(cd -- "$(dirname -- "$0")" && pwd)
binary=$(realpath "${1:?Uso: instalar_qgc.sh executavel-compilado [AppImage-5.1.5]}")
image=$(realpath "${2:-$HOME/Desktop/QGroundControl-x86_64.AppImage}")
[[ -x "$binary" && -x "$image" && $(uname -m) == x86_64 ]]
printf '%s  %s\n' 9a47e4cf269d9e4f897f582f6b19aa7ebf1e9e67c9d68a532a45b541354bc344 "$image" | sha256sum -c -
base="$HOME/.local/opt"
dest="$base/qgroundcontrol-rover-5.1.5"
entries="$HOME/.local/share/applications"
mkdir -p "$base" "$entries"
temp=$(mktemp -d "$base/.qgc.XXXXXXXX")
trap 'rm -rf -- "$temp"' EXIT
(cd "$temp" && "$image" --appimage-extract >/dev/null)
app="$temp/squashfs-root"
exe="$app/usr/bin/QGroundControl"
test -f "$app/usr/lib/libQt6Core.so.6.11.1"
install -m755 "$binary" "$exe"
strip "$exe"
patchelf --remove-rpath "$exe"
# O teste não deve disputar UDP ou porta serial com o QGC em uso.
timeout 90 env -i PATH=/usr/bin:/bin HOME=/tmp/test QGC_ROVER_TEST_PLANS=/tmp/planos QT_QPA_PLATFORM=offscreen QT_QUICK_BACKEND=software \
    bwrap --unshare-net --ro-bind / / --dev /dev --proc /proc --tmpfs /run \
    --tmpfs /home --tmpfs /tmp --dir /tmp/test --ro-bind "$app" /tmp/app --ro-bind "$plans" /tmp/planos \
    --chdir /tmp /tmp/app/AppRun --simple-boot-test
if [[ -e "$dest" ]]; then
    mv -T "$dest" "$dest.bak-$(date +%Y%m%d-%H%M%S)"
fi
mv -T "$app" "$dest"
launcher="$entries/qgroundcontrol-rover.desktop"
cat > "$launcher" <<DESKTOP
[Desktop Entry]
Type=Application
Name=QGroundControl Rover
Comment=Planejamento de DOCK, CHARGE e UNDOCK
Exec=env -u APPDIR -u APPIMAGE -u LD_LIBRARY_PATH -u QT_PLUGIN_PATH -u QML2_IMPORT_PATH -u QML_IMPORT_PATH "$dest/AppRun"
Icon=$dest/QGroundControl.svg
Terminal=false
Categories=Utility;
DESKTOP
desktop-file-validate "$launcher"
echo "Instalado em $dest. Abra QGroundControl Rover no menu de aplicativos."
