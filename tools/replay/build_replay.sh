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
awk '/^  DriveConfig load_config\(\) \{/{f=1} f{print} f&&/^  \}$/{exit}' "$WS/tt02_drive/src/drive_node.cpp" > "$OUT/load_config.inc.new"
[ -s "$OUT/load_config.inc.new" ] || { rm -f "$OUT/load_config.inc.new"; echo "load_config 추출 실패"; exit 1; }
# 내용이 같으면 기존 파일 유지 (수정 시각 보존 -> 불필요한 재컴파일 방지)
if cmp -s "$OUT/load_config.inc.new" "$OUT/load_config.inc"; then rm -f "$OUT/load_config.inc.new"; else mv -f "$OUT/load_config.inc.new" "$OUT/load_config.inc"; fi
CXX="g++"; command -v ccache >/dev/null && [ "${RUN80_CCACHE:-1}" != 0 ] && CXX="ccache g++"
O="$OUT/replay80.o"; need=0; [ -f "$O" ] || need=1
for f in "$HERE/replay80.cpp" "$OUT/load_config.inc" "$WS"/tt02_core/include/tt02_core/*.hpp; do [ "$f" -nt "$O" ] && need=1; done
if [ $need = 1 ]; then
  $CXX -std=c++17 -O2 -I"$OUT" -I"$WS/tt02_core/include" -I/usr/include/opencv4 -c "$HERE/replay80.cpp" -o "$O.tmp" && mv -f "$O.tmp" "$O"
  echo "컴파일: replay80.cpp (재생 코드·코어 헤더·load_config 변경)"
fi
if [ ! -f "$OUT/replay80" ] || [ "$O" -nt "$OUT/replay80" ] || [ "$LIB/libtt02_core.a" -nt "$OUT/replay80" ]; then
  g++ "$O" "$LIB/libtt02_core.a" -lopencv_core -lopencv_imgproc -lpthread -o "$OUT/replay80.tmp" && mv -f "$OUT/replay80.tmp" "$OUT/replay80"
  echo "빌드: $OUT/replay80"
else echo "최신: $OUT/replay80 (재빌드 없음)"; fi
