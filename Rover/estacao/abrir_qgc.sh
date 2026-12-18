#!/usr/bin/env bash
set -eu
app="$HOME/.local/opt/qgroundcontrol-rover-5.1.5/AppRun"
if [[ ! -x "$app" ]]; then
    echo "Instale o QGroundControl Rover conforme tutoriais/docking/ESTACAO_QGC.md." >&2
    exit 1
fi
unset APPDIR APPIMAGE QT_PLUGIN_PATH QML2_IMPORT_PATH QML_IMPORT_PATH LD_LIBRARY_PATH
exec "$app" "$@"
