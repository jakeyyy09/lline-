#!/bin/bash
# replay80 빌드: drive_node.cpp 의 load_config() 를 추출해 노드와 같은 파라미터 해석 사용
# 사용: bash build_replay.sh <tt02_core 빌드 디렉터리(libtt02_core.a)> [출력 디렉터리]
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"; LIB="$1"; OUT="${2:-$HERE}"
# 소스 위치: 저장소(lline-/tools/replay -> lline-/tt02_run80_ws/src) 또는 설치본(~/tt02_run80_ws/tools/replay -> ~/tt02_run80_ws/src)
if [ -d "$HERE/../../tt02_run80_ws/src/tt02_core" ]; then WS="$HERE/../../tt02_run80_ws/src"; else WS="$HERE/../../src"; fi
[ -d "$WS/tt02_core" ] || { echo "tt02_core 소스 없음: $WS"; exit 1; }
[ -f "$LIB/libtt02_core.a" ] || { echo "libtt02_core.a 없음: $LIB"; exit 1; }
mkdir -p "$OUT"
awk '/^  DriveConfig load_config\(\) \{/{f=1} f{print} f&&/^  \}$/{exit}' "$WS/tt02_drive/src/drive_node.cpp" > "$OUT/load_config.inc"
[ -s "$OUT/load_config.inc" ] || { echo "load_config 추출 실패"; exit 1; }
g++ -std=c++17 -O2 -I"$OUT" -I"$WS/tt02_core/include" -I/usr/include/opencv4 "$HERE/replay80.cpp" "$LIB/libtt02_core.a" \
    -lopencv_core -lopencv_imgproc -lpthread -o "$OUT/replay80"
echo "빌드: $OUT/replay80"
