#!/usr/bin/env bash
# Linux x86_64. Não instala dependências como root nem altera a AppImage.
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
work=${QGC_BUILD_ROOT:-"$HOME/.cache/rover-qgc-515"}
qt=${QT_ROOT:-"$work/qt/6.11.1/gcc_64"}
mkdir -p "$work"
cd "$work"
if [[ ! -d src ]]; then
    git clone --depth 1 --branch v5.1.5 https://github.com/mavlink/qgroundcontrol.git src
fi
test "$(git -C src rev-parse HEAD)" = 3a67d31f0c36bf3fe38ec52970d250a89d0aaf67
if ! git -C src apply --reverse --check "$root/qgc-5.1.5.patch" 2>/dev/null; then
    git -C src apply "$root/qgc-5.1.5.patch"
fi
if [[ ! -x env/bin/python ]]; then python3 -m venv env; fi
source env/bin/activate
python -m pip install aqtinstall 'cmake<4'
if [[ ! -x "$qt/bin/qt-cmake" ]]; then
    read -ra modules <<< "$(python -c 'import json; print(json.load(open("src/.github/build-config.json"))["qt"]["modules"])')"
    aqt install-qt linux desktop 6.11.1 linux_gcc_64 -O "$work/qt" -m "${modules[@]}"
fi
"$qt/bin/qt-cmake" -S src -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DQGC_BUILD_TESTING=OFF -DQGC_APP_NAME=QGroundControl-Rover \
    -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DQGC_ENABLE_GST_VIDEOSTREAMING=ON
cmake --build build --parallel "${JOBS:-3}"
"$root/instalar_qgc.sh" "$work/build/Release/QGroundControl-Rover" "$@"
