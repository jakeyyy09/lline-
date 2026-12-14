#!/bin/bash
# =====================================================================================
# TT-02 Run80 증분 업데이트 (Jetson). 최초 설치·복구는 install_run80.sh 를 사용.
#   bash ~/lline-/tt02_run80_ws/update_run80.sh             업데이트
#   bash ~/lline-/tt02_run80_ws/update_run80.sh --check     변경 목록·빌드 계획만 표시 (아무것도 바꾸지 않음)
#   bash ~/lline-/tt02_run80_ws/update_run80.sh --rollback  가장 최근 성공 업데이트를 되돌림 (반복하면 한 단계씩 이전으로)
#   bash ~/lline-/tt02_run80_ws/update_run80.sh --selftest  실행파일 설치 검증 자체시험 (임시 폴더에서 실제 CMake ELF 빌드·설치, 워크스페이스 무관)
# 전제: install_run80.sh 로 ~/tt02_run80_ws 설치 완료, 새 소스가 ~/lline- 에 있음 (다른 위치면 RUN80_SRC_ROOT)
# 하는 일: 1 소스 무결성·버전 / 2 변경 목록·계획 / 3 백업(변경 파일·영향 패키지 설치본만) / 4 변경 파일만 교체
#          5 코어 증분 빌드·시험 / 6 colcon 증분 빌드(변경 패키지+의존 패키지) / 7 새 코드 반영 검증 / 8 마무리
# 유지: build, install, build_core_check, log, 컴파일 캐시, 변경 없는 파일의 수정 시각, YOLO 엔진, BEV yml,
#       run80/start/stop/status80/log80 명령. 이전 워크스페이스(Run73~78) 는 읽지도 백업하지도 않음.
# 하지 않는 일: 노드·모터 실행, sudo. 빌드·시험·검증이 실패하면 자동으로 이전 버전으로 복구.
# 선택: RUN80_MODEL_DIR=폴더 를 주면 그 폴더의 엔진이 설치본과 다를 때만 교체 (주지 않으면 엔진 그대로)
# =====================================================================================
set -o pipefail
SRC_ROOT="${RUN80_SRC_ROOT:-$HOME/lline-}"
SRC_WS="$SRC_ROOT/tt02_run80_ws"
WS="$HOME/tt02_run80_ws"
CB="$WS/build_core_check"
BKROOT="$HOME/tt02_backup"
STAMP="$(date +%Y%m%d_%H%M%S)"
BK="$BKROOT/run80_update_$STAMP"
NPZ="${RUN80_BEV_NPZ:-$HOME/.ros/tt02_bev_20261208.npz}"
YML="${NPZ%.npz}.yml"
PY="${RUN80_PYTHON:-/usr/bin/python3}"
ROS_SETUP="${RUN80_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
KEEP="${RUN80_UPDATE_KEEP:-10}"          # 보관할 업데이트 백업 수 (run80_update_* 만 정리)
# 병렬 작업 수 (R3.1b-u2): CPU 수와 가용 메모리(작업당 1.5 GB 가정, rclcpp·OpenCV 노드 컴파일 기준) 중 작은 값. RUN80_JOBS 로 지정 가능
auto_jobs() {
  local n m; n=$(nproc 2>/dev/null || echo 2)
  m=$(awk '/^MemAvailable:/{print int($2/1572864)}' /proc/meminfo 2>/dev/null)
  [ -n "$m" ] && [ "$m" -lt "$n" ] && n=$m; [ "$n" -ge 1 ] 2>/dev/null || n=1; echo "$n"
}
JOBS="${RUN80_JOBS:-$(auto_jobs)}"
# ccache (R3.1b-u2): 있으면 컴파일러 앞에 붙임. build_core_check 와 colcon tt02_core 의 같은 소스 중복 컴파일을 캐시로 제거
#   (실험: 런처만 바꾸는 CMake 재구성은 재컴파일을 일으키지 않음). 없으면 그대로 진행. RUN80_CCACHE=0 으로 끔
LAUNCH=()
if [ "${RUN80_CCACHE:-1}" != 0 ] && command -v ccache >/dev/null; then
  LAUNCH=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  export CCACHE_BASEDIR="$WS" CCACHE_NOHASHDIR=1 CCACHE_MAXSIZE="${CCACHE_MAXSIZE:-2G}"   # 워크스페이스 안 경로를 상대경로로 해시 -> 빌드 폴더가 달라도 적중
else LAUNCH=(-DCMAKE_C_COMPILER_LAUNCHER= -DCMAKE_CXX_COMPILER_LAUNCHER=); fi
# CMAKE_BUILD_TYPE·TT02_CORE_TESTS 는 install_run80.sh 5단계와 같게 유지 (다르면 전체 재빌드). 패키지 병렬: 코어 이후 노드 패키지들은 서로 독립(각 1개 소스)
COLCON_ARGS=(--base-paths src --parallel-workers "$JOBS" --cmake-args -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=OFF "${LAUNCH[@]}")
declare -A EXE=([tt02_hw]=hw_driver_node [tt02_perception]=perception_node [tt02_drive]=drive_node [tt02_recorder]=recorder_node)
CORE_USERS=(tt02_hw tt02_perception tt02_drive)      # tt02_core 정적 라이브러리를 링크하는 패키지
MSG_USERS=(tt02_perception tt02_drive tt02_recorder) # tt02_msgs 를 쓰는 패키지
WARN=()

MODE=update; RB_DIR=""
case "${1:-}" in
  "") ;;
  --check) MODE=check ;;
  --rollback) MODE=rollback; RB_DIR="${2:-}" ;;
  --selftest) MODE=selftest ;;
  -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
  *) echo "알 수 없는 인자: $1  (--check | --rollback [백업폴더] | --selftest)"; exit 2 ;;
esac

die()  { echo; echo "[실패] $*"; [ -n "${LOGF:-}" ] && echo "로그: $LOGF"; exit 1; }
T_LAST=$(date +%s); T_START=$T_LAST; STEP_LOG=(); STEP_CUR=""
step_end() { local now; now=$(date +%s); [ -n "$STEP_CUR" ] && STEP_LOG+=("$STEP_CUR $((now - T_LAST))s"); T_LAST=$now; }
step() { step_end; STEP_CUR="[$1]"; echo; echo "================ [$1/8] $2 ================"; }
# ROS2 환경 자동 적용 (R3.1b-u2): ROS2 -> ~/ros2_ws(rplidar 등) -> 기존 Run80 설치본. 사용자가 미리 source 하지 않아도 됨
ros_env() {
  [ -f "$ROS_SETUP" ] || return 1
  # shellcheck disable=SC1090
  source "$ROS_SETUP" >/dev/null 2>&1 || return 1
  [ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash" >/dev/null 2>&1
  [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash" >/dev/null 2>&1
  return 0
}
warn() { echo "[경고] $*"; WARN+=("$*"); }
info() { echo "  $*"; }

# ------------------------------------------------------------------ 실행파일 설치 검증 (R3.1b-u1)
# CMake 설치는 실행파일을 복사한 뒤 RPATH_CHANGE/RPATH_REMOVE 로 RUNPATH 를 고치므로 빌드본·설치본의 SHA256 은 원래 다름.
# 따라서 링크 시점에 정해지는 GNU Build ID 로 "설치본 = 이번 빌드 산출물" 을 판정. Build ID 가 없으면 코드·데이터 섹션 해시로 대신함
# (RUNPATH 는 .dynamic/.dynstr 에만 있어 .text/.rodata/.data 해시에 영향 없음)
is_elf() { [ "$(head -c4 "$1" 2>/dev/null | od -An -c | tr -d ' ')" = '177ELF' ]; }
elf_id() {
  local f="$1" id t s
  id=$(readelf -n "$f" 2>/dev/null | awk '/Build ID:/{print $3; exit}')
  if [ -n "$id" ]; then echo "bid:$id"; return 0; fi
  command -v objcopy >/dev/null || return 1
  t=$(mktemp) || return 1
  s=$(for sec in .text .rodata .data; do objcopy -O binary --only-section="$sec" "$f" "$t" 2>/dev/null && sha256sum < "$t"; done | sha256sum | cut -c1-40)
  rm -f "$t"; [ -n "$s" ] && echo "sec:$s"
}
# verify_installed <빌드 산출물> <설치본> [입력 파일...]
#   1) 설치본이 이번 빌드 산출물과 같은 링크 결과인지 (ELF: Build ID, 그 외: 바이트 비교) -> 다르면 구버전·다른 빌드 설치로 판정
#   2) 빌드 산출물이 입력(바뀐 소스, 링크하는 정적 라이브러리)보다 오래되지 않았는지 -> 오래됐으면 빌드 캐시가 새 소스를 반영하지 못한 것
#   해시가 이전 설치본과 같은 것은 허용 (변경 코드를 쓰지 않는 노드는 재링크해도 같을 수 있음). 결과 문구는 VERIFY_MSG
verify_installed() {
  local bld="$1" inst="$2" d a b; shift 2; VERIFY_MSG=""
  [ -f "$inst" ] || { VERIFY_MSG="설치본 없음: $inst"; return 1; }
  [ -f "$bld" ] || { VERIFY_MSG="빌드 산출물 없음: $bld"; return 1; }
  for d in "$@"; do [ -e "$d" ] && [ "$d" -nt "$bld" ] && { VERIFY_MSG="빌드 산출물이 입력보다 오래됨: $(basename "$d") (빌드 캐시가 새 소스를 반영하지 못함)"; return 1; }; done
  if is_elf "$bld" && is_elf "$inst"; then
    a=$(elf_id "$bld") && b=$(elf_id "$inst") || { VERIFY_MSG="ELF 식별 실패 (readelf/objcopy 확인)"; return 1; }
    [ "$a" = "$b" ] || { VERIFY_MSG="설치본이 이번 빌드 산출물과 다른 링크 결과 (빌드 ${a:0:20} / 설치 ${b:0:20}) -> 구버전 또는 다른 빌드가 설치됨"; return 1; }
    cmp -s "$bld" "$inst" && VERIFY_MSG="일치 ${a:0:20} (바이트 동일)" || VERIFY_MSG="일치 ${a:0:20} (설치 시 RUNPATH 변경으로 바이트만 다름: 정상)"
  else
    cmp -s "$bld" "$inst" || { VERIFY_MSG="설치본이 빌드 산출물과 다름 (ELF 아님, 바이트 비교)"; return 1; }
    VERIFY_MSG="일치 (바이트 동일)"
  fi
  return 0
}

# ------------------------------------------------------------------ 자체시험: 실제 CMake ELF 실행파일로 설치 검증 확인
if [ "$MODE" = selftest ]; then
  for c in cmake c++ readelf; do command -v $c >/dev/null || { echo "[자체시험] $c 없음"; exit 1; }; done
  ST=$(mktemp -d); trap 'rm -rf "$ST"' EXIT; F=0
  ok()  { echo "  PASS  $1  ($2)"; }
  bad() { echo "  FAIL  $1  ($2)"; F=$((F+1)); }
  mkdir -p "$ST/src"
  cat > "$ST/src/CMakeLists.txt" <<'CM'
cmake_minimum_required(VERSION 3.8)
project(st CXX)
add_library(core STATIC core.cpp core2.cpp)  # tt02_core 와 같은 정적 라이브러리 (core.cpp 만 버전마다 바뀜)
add_library(dep SHARED dep.cpp)              # 빌드 트리 RUNPATH 를 만들기 위한 공유 라이브러리
add_executable(node main.cpp)
add_executable(other other.cpp)              # core 를 링크하지만 바뀐 함수를 쓰지 않는 노드
target_link_libraries(node core dep)
target_link_libraries(other core dep)
install(TARGETS node other dep RUNTIME DESTINATION lib/st LIBRARY DESTINATION lib)
CM
  echo 'int dep_f(){return 1;}' > "$ST/src/dep.cpp"
  echo 'const char* ver(); int dep_f(); int main(){ return ver()[0] + dep_f() > 0 ? 0 : 1; }' > "$ST/src/main.cpp"
  echo 'int dep_f(); int other_f(); int main(){ return dep_f() + other_f() > 0 ? 0 : 1; }' > "$ST/src/other.cpp"
  echo 'int other_f(){ return 7; }' > "$ST/src/core2.cpp"
  setver() { printf 'const char* ver(){ return "SELFTEST_VER_%s"; }\n' "$1" > "$ST/src/core.cpp"; }
  bi() { cmake --build "$ST/b" -j2 >/dev/null 2>&1 && cmake --install "$ST/b" --prefix "$ST/i" >/dev/null 2>&1; }
  B="$ST/b/node"; I="$ST/i/lib/st/node"; BO="$ST/b/other"; IO="$ST/i/lib/st/other"
  setver v1; cmake -S "$ST/src" -B "$ST/b" -DCMAKE_BUILD_TYPE=Release >/dev/null 2>&1 && bi || { echo "[자체시험] CMake 빌드 실패"; exit 1; }
  echo "[자체시험] 실제 CMake ELF 빌드·설치 ($(cmake --version | head -1))"
  rp=$(readelf -d "$B" | grep -cE 'RUNPATH|RPATH'); rpi=$(readelf -d "$I" | grep -cE 'RUNPATH|RPATH')
  [ "$rp" -gt 0 ] && [ "$rpi" -eq 0 ] && ! cmp -s "$B" "$I" && ok "T1 설치 시 RUNPATH 제거로 SHA256 다름(재현)" "빌드 RUNPATH $rp개, 설치 $rpi개" \
    || bad "T1 RUNPATH 변경 재현" "빌드 $rp / 설치 $rpi"
  verify_installed "$B" "$I" "$ST/src/core.cpp" "$ST/src/main.cpp" && ok "T2 정상 설치 통과" "$VERIFY_MSG" || bad "T2 정상 설치" "$VERIFY_MSG"
  cp -p "$I" "$ST/node_v1_inst"; cp -p "$B" "$ST/node_v1_build"; o1=$(sha256sum < "$IO")
  sleep 1; setver v2; bi
  verify_installed "$B" "$I" "$ST/src/core.cpp" && grep -aq SELFTEST_VER_v2 "$I" && ! grep -aq SELFTEST_VER_v1 "$I" \
    && ok "T3 코드 변경 -> 새 버전 설치 통과" "$VERIFY_MSG" || bad "T3 코드 변경" "$VERIFY_MSG"
  verify_installed "$BO" "$IO" "$ST/b/libcore.a" && [ "$(sha256sum < "$IO")" = "$o1" ] \
    && ok "T4 정적 라이브러리 재링크 후 해시 동일 노드 허용" "$VERIFY_MSG" || bad "T4 해시 동일 허용" "$VERIFY_MSG / 해시 $( [ "$(sha256sum < "$IO")" = "$o1" ] && echo 동일 || echo 다름)"
  cp -p "$I" "$ST/node_v2_inst"; cp -p "$ST/node_v1_inst" "$I"
  verify_installed "$B" "$I" && bad "T5 구버전 설치본 검출" "검출 못함" || ok "T5 구버전 설치본(v1) 검출" "$VERIFY_MSG"
  cp -p "$ST/node_v1_build" "$I"
  verify_installed "$B" "$I" && bad "T6 RUNPATH 그대로인 구버전 빌드본 설치 검출" "검출 못함" || ok "T6 구버전 빌드본 설치 검출" "$VERIFY_MSG"
  # 롤백 재현: 소스 v1 복원(수정 시각 현재), 설치본 v1 복원, build 캐시는 v2 그대로 -> 불일치 검출
  sleep 1; setver v1; cp -p "$ST/node_v1_inst" "$I"
  verify_installed "$B" "$I" "$ST/src/core.cpp" && bad "T7 롤백 직후 상태(build v2 / 설치 v1 / 소스 v1)" "검출 못함" \
    || ok "T7 롤백 직후 build 캐시·설치본·소스 불일치 검출" "$VERIFY_MSG"
  # 롤백 후 재업데이트: v2 소스를 새로 복사(수정 시각 현재) -> 남은 build 캐시 재사용 증분 빌드 -> v2 설치 확인
  sleep 1; setver v2; bi
  verify_installed "$B" "$I" "$ST/src/core.cpp" && grep -aq SELFTEST_VER_v2 "$I" && ! grep -aq SELFTEST_VER_v1 "$I" \
    && ok "T8 롤백 후 build 캐시 재사용 재업데이트 -> v2 설치" "$VERIFY_MSG" || bad "T8 롤백 후 재업데이트" "$VERIFY_MSG"
  # 빌드 없이 소스만 바뀐 경우(캐시가 새 소스 미반영) 검출
  sleep 1; setver v3
  verify_installed "$B" "$I" "$ST/src/core.cpp" && bad "T9 빌드 누락 검출" "검출 못함" || ok "T9 빌드되지 않은 소스 변경 검출" "$VERIFY_MSG"
  # Build ID 가 없는 경우 섹션 해시 대체 경로
  if command -v objcopy >/dev/null; then
    cp -p "$B" "$ST/nb"; cp -p "$I" "$ST/ni"; objcopy --remove-section .note.gnu.build-id "$ST/nb" 2>/dev/null; objcopy --remove-section .note.gnu.build-id "$ST/ni" 2>/dev/null
    touch "$ST/nb"; verify_installed "$ST/nb" "$ST/ni" && [ "$(elf_id "$ST/ni" | cut -c1-4)" = "sec:" ] && ok "T10 Build ID 없음 -> 섹션 해시로 판정" "$VERIFY_MSG" || bad "T10 섹션 해시 대체" "$VERIFY_MSG"
    cp -p "$ST/node_v1_inst" "$ST/ni1"; objcopy --remove-section .note.gnu.build-id "$ST/ni1" 2>/dev/null
    verify_installed "$ST/nb" "$ST/ni1" && bad "T11 섹션 해시로 구버전 검출" "검출 못함" || ok "T11 Build ID 없이도 구버전 검출" "$VERIFY_MSG"
  fi
  echo "[자체시험] FAIL $F"; exit $F
fi
# MANIFEST 경로 -> 워크스페이스 경로 (tt02_run80_ws/X -> X, tools/X -> tools/X)
map_manifest() { awk '{p=$2; sub(/^tt02_run80_ws\//,"",p); print $1"  "p}' "$1"; }
running() { pgrep -af "launch tt02_bringup run80|/tt02_(hw|perception|drive|recorder)/(hw_driver|perception|drive|recorder)_node|tt02_yolo_worker" 2>/dev/null | awk '$2 !~ /(^|\/)-?(ba|da|z)?sh$/ && $2 !~ /pgrep$/'; }   # 셸(명령줄에 문구만 포함)은 제외
mtime_snap() { ( cd "$WS" && while read -r p; do [ -e "$p" ] && echo "$(stat -c %Y "$p") $p"; done ); }

# ------------------------------------------------------------------ 공통: 복구
# 백업 폴더 구조: files/<경로> (교체·삭제 전 원본, 수정 시각 보존), changed.txt added.txt removed.txt,
#                install/<패키지>.tar (빌드 전 설치본, 모델 제외), new_pkgs.txt, extra/ (MANIFEST, VERSION, commands.sh, yml, 모델)
restore_from() {
  local B="$1" p f
  [ -f "$B/changed.txt" ] || { echo "복구 정보 없음: $B"; return 1; }
  echo "--- 복구: $B"
  while read -r p; do [ -n "$p" ] || continue
    f="$B/files/$p"; [ -f "$f" ] || { echo "  백업 파일 없음: $p"; continue; }
    mkdir -p "$WS/$(dirname "$p")" && cp -p "$f" "$WS/$p" && touch "$WS/$p"   # 수정 시각을 현재로: 다음 빌드에서 확실히 재컴파일
    echo "  복원 $p"
  done < <(cat "$B/changed.txt" "$B/removed.txt" 2>/dev/null)
  while read -r p; do [ -n "$p" ] || continue; rm -f "$WS/$p" && echo "  제거(추가됐던 파일) $p"; done < "$B/added.txt"
  [ -f "$WS/tools/replay/build_replay.sh" ] || { rm -f "$WS/tools/replay/load_config.inc" "$WS/tools/replay/replay80"; rmdir "$WS/tools/replay" 2>/dev/null; }   # 재생 도구가 새로 추가됐던 경우 생성물도 제거
  for t in "$B"/install/*.tar; do
    [ -f "$t" ] || continue
    local pk; pk=$(basename "$t" .tar); local d="$WS/install/$pk"
    if [ -d "$d" ]; then
      find "$d" -mindepth 1 \( -path "$d/share/tt02_perception/models" -prune \) -o \( ! -type d -print0 \) | xargs -0 -r rm -f
    fi
    mkdir -p "$WS/install" && tar -xf "$t" -C "$WS/install" && echo "  설치본 복원 $pk"
  done
  while read -r pk; do [ -n "$pk" ] && rm -rf "$WS/install/$pk" && echo "  설치본 제거(새 패키지) $pk"; done < <(cat "$B/new_pkgs.txt" 2>/dev/null)
  [ -f "$B/extra/MANIFEST.sha256" ] && cp -p "$B/extra/MANIFEST.sha256" "$WS/MANIFEST.sha256"
  [ -f "$B/extra/commands.sh" ] && cp -p "$B/extra/commands.sh" "$HOME/.tt02_run80/commands.sh" && echo "  명령 파일 복원"
  [ -f "$B/extra/bev.yml" ] && cp -p "$B/extra/bev.yml" "$YML" && echo "  BEV yml 복원"
  if [ -d "$B/extra/models" ]; then
    for f in "$B"/extra/models/*; do [ -f "$f" ] && cp -p "$f" "$WS/src/tt02_perception/models/" && echo "  모델 복원 $(basename "$f")"; done
    [ -f "$B/extra/models/SHA256SUMS" ] && cp -p "$B/extra/models/SHA256SUMS" "$WS/src/tt02_perception/models/SHA256SUMS"
  fi
  # 코어 검사 빌드·재생 도구를 복원된 소스로 다시 맞춤 (증분)
  if [ -f "$CB/CMakeCache.txt" ] && grep -q "core" "$B/plan.txt" 2>/dev/null; then
    cmake --build "$CB" -j"$JOBS" >/dev/null 2>&1 && echo "  코어 검사 빌드 복원(증분 재빌드)" || echo "  [주의] 코어 검사 빌드 재빌드 실패: 다음 업데이트에서 다시 빌드됨"
    [ -f "$WS/tools/replay/build_replay.sh" ] && bash "$WS/tools/replay/build_replay.sh" "$CB" "$WS/tools/replay" >/dev/null 2>&1
  fi
  echo "rolled_back $(date +%Y%m%d_%H%M%S)" > "$B/STATUS"
  echo "--- 복구 완료. 소스·설치본·명령은 업데이트 전 상태 (build 폴더는 다음 빌드에서 증분 갱신)"
}

# ------------------------------------------------------------------ 수동 복구 모드
if [ "$MODE" = rollback ]; then
  [ -d "$WS" ] || die "워크스페이스 없음: $WS"
  if [ -z "$RB_DIR" ]; then   # 가장 최근의 '성공' 업데이트 (되돌린 것 제외)
    for d in $(ls -1d "$BKROOT"/run80_update_* 2>/dev/null | sort -r); do
      grep -q '^success' "$d/STATUS" 2>/dev/null && { RB_DIR="$d"; break; }
    done
    [ -n "$RB_DIR" ] || die "되돌릴 성공 업데이트 없음 ($BKROOT/run80_update_*)"
  else
    for d in $(ls -1d "$BKROOT"/run80_update_* 2>/dev/null | sort -r); do
      [ "$d" = "${RB_DIR%/}" ] && break
      grep -q '^success' "$d/STATUS" 2>/dev/null && die "더 최근 업데이트가 있음: $d  (최근 것부터 차례로 되돌려야 함)"
    done
  fi
  grep -q '^success' "$RB_DIR/STATUS" 2>/dev/null || die "성공 상태의 업데이트 백업이 아님: $RB_DIR"
  r=$(running); [ -z "$r" ] || die "Run80 이 실행 중 (먼저 run80 창에서 Ctrl+C): $r"
  restore_from "$RB_DIR" || die "복구 실패"
  echo "$(date +%Y%m%d_%H%M%S) rollback $(basename "$RB_DIR") -> $(cat "$WS/VERSION" 2>/dev/null || echo '버전파일 없음')" >> "$HOME/.tt02_run80/update_history.log"
  echo "현재 버전: $(cat "$WS/VERSION" 2>/dev/null || echo '(VERSION 없음: R3.1 이전 설치본)')"
  exit 0
fi

LOGF=""
if [ "$MODE" = update ]; then
  mkdir -p "$BK" || die "백업 폴더 생성 실패: $BK"
  LOGF="$BK/update.log"
  exec > >(tee -a "$LOGF") 2>&1
  exec 9>"$HOME/.tt02_run80/update.lock" 2>/dev/null || { mkdir -p "$HOME/.tt02_run80"; exec 9>"$HOME/.tt02_run80/update.lock"; }
  flock -n 9 || die "다른 업데이트가 진행 중"
fi

# ------------------------------------------------------------------ 1. 소스 무결성·버전
step 1 "소스 무결성·버전"
[ -f "$SRC_WS/MANIFEST.sha256" ] || die "MANIFEST.sha256 없음: $SRC_WS"
( cd "$SRC_ROOT" && sha256sum --quiet -c tt02_run80_ws/MANIFEST.sha256 ) || die "새 소스가 MANIFEST 와 다름 (전달본 손상 또는 임의 수정)"
[ -d "$WS/src" ] && [ -d "$WS/install" ] || die "설치본 없음: $WS (먼저 install_run80.sh 로 최초 설치)"
for p in tt02_core tt02_msgs tt02_hw tt02_perception tt02_drive tt02_recorder tt02_bringup; do
  [ -f "$SRC_WS/src/$p/package.xml" ] || die "새 소스에 패키지 누락: $p"; done
NEW_VER=$(head -1 "$SRC_WS/VERSION" 2>/dev/null); OLD_VER=$(head -1 "$WS/VERSION" 2>/dev/null)
info "설치본 버전: ${OLD_VER:-(VERSION 없음: R3.1 이전 설치본)}   MANIFEST $( [ -f "$WS/MANIFEST.sha256" ] && sha256sum "$WS/MANIFEST.sha256" | cut -c1-12 || echo 없음)"
info "새 소스 버전: ${NEW_VER:-(VERSION 없음)}   MANIFEST $(sha256sum "$SRC_WS/MANIFEST.sha256" | cut -c1-12)"
if ros_env; then info "ROS2 환경 자동 적용: ${ROS_DISTRO:-?} + $( [ -f "$HOME/ros2_ws/install/setup.bash" ] && echo '~/ros2_ws + ')~/tt02_run80_ws/install"
elif [ "$MODE" = update ]; then die "ROS2 설정 없음: $ROS_SETUP (RUN80_ROS_SETUP 로 지정 가능)"
else warn "ROS2 설정 없음: $ROS_SETUP"; fi
info "병렬 작업 $JOBS (CPU $(nproc 2>/dev/null), 가용 메모리 $(awk '/^MemAvailable:/{printf "%.1f GB", $2/1048576}' /proc/meminfo))  ccache $( [ "${LAUNCH[1]}" = "-DCMAKE_CXX_COMPILER_LAUNCHER=ccache" ] && echo 사용 || echo '없음(설치 시 중복 컴파일 제거: sudo apt install ccache)')"
[ "$MODE" = update ] && [ "${LAUNCH[1]}" = "-DCMAKE_CXX_COMPILER_LAUNCHER=ccache" ] && ccache -z >/dev/null 2>&1   # 이번 업데이트 적중률만 집계
command -v colcon >/dev/null || die "colcon 없음"
command -v cmake >/dev/null || die "cmake 없음"
R=$(running)
if [ -n "$R" ]; then [ "$MODE" = check ] && warn "Run80 실행 중 (업데이트 전 종료 필요)" || die "Run80 이 실행 중 (실행 중 실행파일 교체 금지. run80 창에서 Ctrl+C 후 재실행): $R"; fi
echo "소스 무결성 OK"

# ------------------------------------------------------------------ 2. 변경 목록·계획
step 2 "변경 목록·빌드 계획"
TMPD=$(mktemp -d); trap 'rm -rf "$TMPD"' EXIT
map_manifest "$SRC_WS/MANIFEST.sha256" > "$TMPD/new.map"
[ -f "$WS/MANIFEST.sha256" ] && map_manifest "$WS/MANIFEST.sha256" > "$TMPD/old.map" || : > "$TMPD/old.map"
: > "$TMPD/changed"; : > "$TMPD/added"; : > "$TMPD/removed"; : > "$TMPD/unchanged"
declare -A NEWSRC
while read -r h orig; do p="${orig#tt02_run80_ws/}"; NEWSRC[$p]="$orig"; done < "$SRC_WS/MANIFEST.sha256"
while read -r h p; do
  f="$WS/$p"
  if [ ! -f "$f" ]; then echo "$p" >> "$TMPD/added"
  elif [ "$(sha256sum "$f" | cut -d' ' -f1)" != "$h" ]; then
    echo "$p" >> "$TMPD/changed"
    o=$(awk -v p="$p" '$2==p{print $1}' "$TMPD/old.map")
    [ -n "$o" ] && [ "$o" != "$(sha256sum "$f" | cut -d' ' -f1)" ] && warn "설치본에서 직접 수정된 파일을 덮어씀 (원본은 백업): $p"
  else echo "$p" >> "$TMPD/unchanged"; fi
done < "$TMPD/new.map"
awk 'NR==FNR{n[$2]=1;next} !($2 in n){print $2}' "$TMPD/new.map" "$TMPD/old.map" | while read -r p; do [ -f "$WS/$p" ] && echo "$p"; done > "$TMPD/removed"
grep -q '^src/[^/]*/package.xml$' "$TMPD/removed" && die "패키지 삭제가 포함됨: install_run80.sh 로 재설치 필요"

# 분류
declare -A PK NEED; CORE_LIB=0; CORE_TEST=0; MSGS=0; REPLAY=0; BEV=0; CMDS=0; PYCHK=(); YAMLCHK=(); LAUNCHCHK=(); CMPCHK=()
while read -r p; do [ -n "$p" ] || continue
  case "$p" in
    src/tt02_core/test/*) CORE_TEST=1 ;;
    src/*/*)
      pk=$(echo "$p" | cut -d/ -f2); rest="${p#src/$pk/}"; PK[$pk]=1
      [ "$pk" = tt02_core ] && CORE_LIB=1
      [ "$pk" = tt02_msgs ] && MSGS=1
      case "$rest" in
        *.cpp|*.c|*.hpp|*.h) [ -n "${EXE[$pk]:-}" ] && NEED[$pk]=1 ;;
      esac
      case "$p" in
        src/tt02_core/include/*) [ -f "$SRC_WS/$p" ] && CMPCHK+=("$p|install/tt02_core/include/${p#src/tt02_core/include/}") ;;
        src/tt02_msgs/msg/*) [ -f "$SRC_WS/$p" ] && CMPCHK+=("$p|install/tt02_msgs/share/tt02_msgs/msg/$(basename "$p")") ;;
        src/tt02_bringup/config/*|src/tt02_bringup/launch/*) [ -f "$SRC_WS/$p" ] && CMPCHK+=("$p|install/tt02_bringup/share/tt02_bringup/${p#src/tt02_bringup/}") ;;
        src/tt02_perception/scripts/*) [ -f "$SRC_WS/$p" ] && CMPCHK+=("$p|install/tt02_perception/lib/tt02_perception/$(basename "$p")") ;;
      esac
      case "$p" in *.py) [ -f "$SRC_WS/$p" ] && { case "$p" in */launch/*) LAUNCHCHK+=("$p");; *) PYCHK+=("$p");; esac; } ;; esac
      case "$p" in *.yaml|*.yml) [ -f "$SRC_WS/$p" ] && YAMLCHK+=("$p") ;; esac
      [ "$p" = src/tt02_drive/src/drive_node.cpp ] && REPLAY=1 ;;
    tools/replay/*) REPLAY=1 ;;
    tools/install/bev_npz_to_yaml.py) BEV=1 ;;
    install_run80.sh) CMDS=1 ;;
  esac
done < <(cat "$TMPD/changed" "$TMPD/added" "$TMPD/removed")
case "$(cat "$TMPD/changed" "$TMPD/added" "$TMPD/removed")" in *src/tt02_core/src/*|*src/tt02_core/include/*) CORE_SRC=1;; *) CORE_SRC=0;; esac
[ $CORE_SRC = 1 ] && { REPLAY=1; for u in "${CORE_USERS[@]}"; do NEED[$u]=1; done; }
[ $MSGS = 1 ] && for u in "${MSG_USERS[@]}"; do NEED[$u]=1; done
[ $CORE_LIB = 0 ] && [ $CORE_TEST = 1 ] && :   # 시험 파일만 바뀜: colcon 빌드 대상 아님 (colcon 은 TT02_CORE_TESTS=OFF)

# 모델 (명시한 경우만)
MODEL_NEW=()
if [ -n "${RUN80_MODEL_DIR:-}" ]; then
  for m in lane_v2.engine sign_best_v5.engine; do
    [ -f "$RUN80_MODEL_DIR/$m" ] || die "RUN80_MODEL_DIR 에 $m 없음"
    a=$(sha256sum "$RUN80_MODEL_DIR/$m" | cut -d' ' -f1); b=$(sha256sum "$WS/src/tt02_perception/models/$m" 2>/dev/null | cut -d' ' -f1)
    [ "$a" != "$b" ] && MODEL_NEW+=("$m")
  done
  [ ${#MODEL_NEW[@]} -gt 0 ] && PK[tt02_perception]=1
fi

NCH=$(wc -l < "$TMPD/changed"); NAD=$(wc -l < "$TMPD/added"); NRM=$(wc -l < "$TMPD/removed"); NUN=$(wc -l < "$TMPD/unchanged")
echo "변경 $NCH / 추가 $NAD / 삭제 $NRM / 유지 $NUN (유지 파일은 건드리지 않음 = 수정 시각 유지)"
for k in changed added removed; do while read -r p; do [ -n "$p" ] && info "$k  $p"; done < "$TMPD/$k"; done
PKGS=("${!PK[@]}")
BUILD_SET=()
if [ ${#PKGS[@]} -gt 0 ]; then
  mapfile -t BUILD_SET < <(colcon list --base-paths "$SRC_WS/src" --names-only --packages-above "${PKGS[@]}" 2>/dev/null)
  [ ${#BUILD_SET[@]} -gt 0 ] || die "colcon list 실패 (패키지 의존성 확인)"
fi
echo "--- 계획"
info "colcon 증분 빌드: ${BUILD_SET[*]:-(없음)}   (변경 패키지: ${PKGS[*]:-없음} + 이를 의존하는 패키지)"
NEEDL="${!NEED[*]}"; info "새 실행파일이어야 하는 노드: ${NEEDL:-(없음)}"
[ $CORE_SRC = 1 ] && info "tt02_core 라이브러리 변경 -> ${CORE_USERS[*]} 재링크"
[ $MSGS = 1 ] && info "ROS2 메시지 변경 -> ${MSG_USERS[*]} 재생성 헤더로 재컴파일"
# 시험 선택 (R3.1b-u2): 코어 라이브러리·빌드설정·공용 시험 헤더 변경 -> 전체 / 시험 파일만 -> 그 시험 + 안전 회귀 / 그 외 빌드 -> 안전 회귀
ALL_TESTS=(); for f in "$SRC_WS"/src/tt02_core/test/test_*.cpp; do [ -f "$f" ] && ALL_TESTS+=("$(basename "$f" .cpp)"); done
SAFETY_TESTS=(test_safety_core test_drive)
TESTSEL=(); TOOLSEL=(); TEST_ALL=0
[ $CORE_LIB = 1 ] || [ ! -f "$CB/CMakeCache.txt" ] && TEST_ALL=1
while read -r p; do case "$p" in
  src/tt02_core/test/test_*.cpp) [ -f "$SRC_WS/$p" ] && TESTSEL+=("$(basename "$p" .cpp)") ;;
  src/tt02_core/test/tool_*.cpp) [ -f "$SRC_WS/$p" ] && TOOLSEL+=("$(basename "$p" .cpp)") ;;
  src/tt02_core/test/*) TEST_ALL=1 ;;          # sim_world.hpp 등 공용 시험 코드
esac; done < <(cat "$TMPD/changed" "$TMPD/added" "$TMPD/removed")
if [ $TEST_ALL = 1 ]; then TESTSEL=("${ALL_TESTS[@]}"); TESTPLAN=full
elif [ ${#TESTSEL[@]} -gt 0 ] || [ ${#BUILD_SET[@]} -gt 0 ] || [ ${#TOOLSEL[@]} -gt 0 ]; then TESTSEL+=("${SAFETY_TESTS[@]}"); TESTPLAN=part
else TESTPLAN=none; fi
mapfile -t TESTSEL < <(printf '%s\n' "${TESTSEL[@]}" | awk 'NF && !s[$0]++')
case $TESTPLAN in
  full) info "코어 시험: 전체 ${#TESTSEL[@]}종 (코어 라이브러리·공용 시험 코드 변경), 병렬 $JOBS" ;;
  part) info "코어 시험: ${TESTSEL[*]} (변경 범위 기준, 안전 회귀 포함), 병렬 $JOBS" ;;
  none) info "코어 시험: 없음 (빌드 대상 없음)" ;;
esac
[ ${#TOOLSEL[@]} -gt 0 ] && info "분석 도구 컴파일 확인: ${TOOLSEL[*]}"
[ $CORE_LIB = 1 ] && info "분석 도구 tool_* 는 업데이트에서 빌드하지 않음 (필요 시: cmake --build ~/tt02_run80_ws/build_core_check --target <tool_이름>)"
[ $REPLAY = 1 ] && info "기록 재생 도구 갱신 (재생 코드·코어 헤더·load_config 변경 시만 컴파일, 그 외 재링크만)"
[ $BEV = 1 ] && info "BEV 변환기 변경 -> yml 재생성 후 내용이 다를 때만 교체"
[ $CMDS = 1 ] && info "install_run80.sh 변경 -> 명령 파일 재생성 후 내용이 다를 때만 교체"
[ ${#MODEL_NEW[@]} -gt 0 ] && info "YOLO 엔진 교체: ${MODEL_NEW[*]}" || info "YOLO 엔진·BEV 캘리브레이션: 유지"

if [ "$MODE" = check ]; then echo; echo "--check: 변경하지 않음"; [ ${#WARN[@]} -gt 0 ] && printf '경고: %s\n' "${WARN[@]}"; exit 0; fi
if [ $((NCH+NAD+NRM)) -eq 0 ] && [ ${#MODEL_NEW[@]} -eq 0 ]; then
  echo; echo "변경 없음: 설치본이 새 소스와 같음 (${NEW_VER:-})"; echo "noop" > "$BK/STATUS"; exit 0
fi

# ------------------------------------------------------------------ 3. 백업
step 3 "백업 -> $BK (변경 파일·영향 패키지 설치본만. 이전 워크스페이스 백업 안 함)"
cp "$TMPD/changed" "$BK/changed.txt"; cp "$TMPD/added" "$BK/added.txt"; cp "$TMPD/removed" "$BK/removed.txt"; : > "$BK/new_pkgs.txt"
{ echo "core_src=$CORE_SRC core_lib=$CORE_LIB core_test=$CORE_TEST msgs=$MSGS"; [ $CORE_LIB = 1 ] || [ $CORE_TEST = 1 ] && echo core; echo "build: ${BUILD_SET[*]}"; } > "$BK/plan.txt"
while read -r p; do [ -n "$p" ] || continue; mkdir -p "$BK/files/$(dirname "$p")" && cp -p "$WS/$p" "$BK/files/$p" || die "백업 실패: $p"; done < <(cat "$TMPD/changed" "$TMPD/removed")
mkdir -p "$BK/install" "$BK/extra"
for pk in "${BUILD_SET[@]}"; do
  if [ -d "$WS/install/$pk" ]; then
    tar -cf "$BK/install/$pk.tar" --exclude="$pk/share/tt02_perception/models" -C "$WS/install" "$pk" || die "설치본 백업 실패: $pk"
  else echo "$pk" >> "$BK/new_pkgs.txt"; fi
done
[ -f "$WS/MANIFEST.sha256" ] && cp -p "$WS/MANIFEST.sha256" "$BK/extra/"
echo "started $STAMP ${OLD_VER:-unknown} -> ${NEW_VER:-unknown}" > "$BK/STATUS"
du -sh "$BK" | awk '{print "백업 크기 "$1}'
# 오래된 업데이트 백업 정리 (run80_update_* 중 최근 $KEEP 개만 보관. install 백업·다른 폴더는 건드리지 않음)
ls -1d "$BKROOT"/run80_update_* 2>/dev/null | sort -r | tail -n +$((KEEP+1)) | while read -r d; do rm -rf "$d" && echo "오래된 업데이트 백업 삭제: $(basename "$d")"; done

# 실패 시 자동 복구
fail() { echo; echo "[실패] $*"; echo "--- 자동 복구 시작"; restore_from "$BK"; echo "failed: $*" >> "$BK/STATUS"
         echo "$(date +%Y%m%d_%H%M%S) FAILED ${OLD_VER:-?} -> ${NEW_VER:-?}: $*" >> "$HOME/.tt02_run80/update_history.log"
         echo "로그: $LOGF"; exit 1; }

# 검증용 기준값 (업데이트 전)
declare -A OLD_EXE_SHA
for pk in "${!NEED[@]}"; do f="$WS/install/$pk/lib/$pk/${EXE[$pk]}"; [ -f "$f" ] && OLD_EXE_SHA[$pk]=$(sha256sum "$f" | cut -d' ' -f1); done
mtime_snap < "$TMPD/unchanged" > "$TMPD/mt_before"
MSUM_BEFORE=$(cat "$WS/src/tt02_perception/models/SHA256SUMS" 2>/dev/null)
YML_BEFORE=$(sha256sum "$YML" 2>/dev/null | cut -d' ' -f1)

# ------------------------------------------------------------------ 4. 변경 파일만 교체
step 4 "변경 파일 교체"
touch "$BK/.t0"; sleep 1   # 이 시각 이후 생성된 빌드 산출물 = 새 코드
while read -r p; do [ -n "$p" ] || continue
  src="$SRC_ROOT/${NEWSRC[$p]}"; dst="$WS/$p"
  mkdir -p "$(dirname "$dst")" || fail "폴더 생성 실패: $p"
  cp --preserve=mode "$src" "$dst.upd$$" && mv -f "$dst.upd$$" "$dst" || fail "교체 실패: $p"   # 수정 시각 = 현재 (make 가 재빌드)
done < <(cat "$TMPD/changed" "$TMPD/added")
while read -r p; do [ -n "$p" ] && { rm -f "$WS/$p" || fail "삭제 실패: $p"; info "삭제 $p"; }; done < "$TMPD/removed"
( cd "$WS" && sha256sum --quiet -c "$TMPD/new.map" ) || fail "교체 후 워크스페이스가 MANIFEST 와 다름"
cp -p "$SRC_WS/MANIFEST.sha256" "$WS/MANIFEST.sha256"
if [ ${#MODEL_NEW[@]} -gt 0 ]; then
  mkdir -p "$BK/extra/models"; DM="$WS/src/tt02_perception/models"
  cp -p "$DM/SHA256SUMS" "$BK/extra/models/" 2>/dev/null
  for m in "${MODEL_NEW[@]}"; do
    [ -f "$DM/$m" ] && mv "$DM/$m" "$BK/extra/models/$m"
    cp -p "$RUN80_MODEL_DIR/$m" "$DM/$m" || fail "모델 복사 실패 $m"; touch "$DM/$m"
  done
  ( cd "$DM" && sha256sum lane_v2.engine sign_best_v5.engine > SHA256SUMS ) || fail "모델 해시 기록 실패"
  MSUM_BEFORE=$(cat "$DM/SHA256SUMS")
fi
echo "교체 $((NCH+NAD)) / 삭제 $NRM, 워크스페이스 MANIFEST 일치"
for p in "${PYCHK[@]}"; do "$PY" -I -c "import sys; compile(open(sys.argv[1]).read(), sys.argv[1], 'exec')" "$WS/$p" || fail "Python 문법 오류: $p"; done
for p in "${LAUNCHCHK[@]}"; do "$PY" -I -c "import ast,sys; ast.parse(open(sys.argv[1]).read())" "$WS/$p" || fail "launch 문법 오류: $p"; done
for p in "${YAMLCHK[@]}"; do "$PY" -I -c "import yaml,sys; yaml.safe_load(open(sys.argv[1]))" "$WS/$p" || fail "YAML 오류: $p"; done

# ------------------------------------------------------------------ 5. 코어 증분 빌드·시험
step 5 "C++ 코어 증분 빌드·시험 (합성 시험: 실주행 검증 아님)"
if [ "$TESTPLAN" != none ] || [ ${#TOOLSEL[@]} -gt 0 ]; then
  if [ -f "$CB/CMakeCache.txt" ] && ! grep -q "^CMAKE_CXX_COMPILER_LAUNCHER:[A-Z]*=${LAUNCH[1]#-DCMAKE_CXX_COMPILER_LAUNCHER=}\$" "$CB/CMakeCache.txt"; then
    # ccache 사용 여부만 바뀜 (재컴파일 없음). 재구성이 안 되는 검사 빌드(폴더 이동 등)는 새로 구성 (주행 설치본과 무관한 시험 전용 폴더)
    cmake "${LAUNCH[@]}" "$CB" >/dev/null 2>&1 || { warn "코어 검사 빌드 재구성 실패 -> 새로 구성: $CB"; rm -rf "$CB"; }
  fi
  # make는 시작할 때 읽은 대상 목록을 사용한다. CONFIGURE_DEPENDS가 빌드 도중
  # Makefile을 갱신해도 새 시험은 그 호출에서 누락될 수 있어 먼저 재구성한다.
  cmake -S "$WS/src/tt02_core" -B "$CB" -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=ON "${LAUNCH[@]}" || fail "코어 cmake 실패"
  # 필요한 시험·도구 대상만 빌드 (분석 도구 tool_* 는 바뀐 경우만). 라이브러리는 의존성으로 함께 빌드
  cmake --build "$CB" -j"$JOBS" --target "${TESTSEL[@]}" "${TOOLSEL[@]}" || fail "코어 빌드 실패"
  if [ ${#TESTSEL[@]} -gt 0 ]; then
    RX="^($(IFS='|'; echo "${TESTSEL[*]}"))\$"
    ( cd "$CB" && ctest --output-on-failure -j"$JOBS" -R "$RX" ) || fail "코어 단위시험 실패"
    n=$(cd "$CB" && ctest -N -R "$RX" | awk '/Total Tests:/{print $3}')
    [ "${n:-0}" -eq ${#TESTSEL[@]} ] || fail "선택한 시험 ${#TESTSEL[@]}종 중 ${n:-0}종만 등록됨"
  fi
else echo "건너뜀 (빌드 대상 없음)"; fi
if [ $REPLAY = 1 ] && [ -f "$WS/tools/replay/build_replay.sh" ]; then
  { [ -f "$CB/libtt02_core.a" ] || cmake --build "$CB" -j"$JOBS" --target tt02_core >/dev/null; } &&
  RP=$(bash "$WS/tools/replay/build_replay.sh" "$CB" "$WS/tools/replay" 2>&1) \
    && echo "기록 재생 도구: $(echo "$RP" | tr '\n' ' ')" || warn "기록 재생 도구 빌드 실패 (주행과 무관)"
fi

# ------------------------------------------------------------------ 6. colcon 증분 빌드
step 6 "ROS2 colcon 증분 빌드"
if [ ${#BUILD_SET[@]} -gt 0 ]; then
  [ -n "${ROS_DISTRO:-}" ] || ros_env || fail "ROS2 환경 적용 실패: $ROS_SETUP"
  cd "$WS" || fail "cd $WS"
  echo "대상: ${BUILD_SET[*]}  (build/ 재사용, 바뀐 대상만 컴파일·링크)"
  MAKEFLAGS="-j$JOBS" colcon build "${COLCON_ARGS[@]}" --packages-above "${PKGS[@]}" || fail "colcon 빌드 실패 (로그: $WS/log/latest_build)"
else echo "건너뜀 (빌드 대상 패키지 없음)"; fi

# ------------------------------------------------------------------ 7. 새 코드 반영 검증
step 7 "설치본이 새 코드인지 검증"
command -v readelf >/dev/null || command -v objcopy >/dev/null || fail "readelf/objcopy 없음 (binutils): 실행파일 검증 불가"
LIBA="$WS/build/tt02_core/libtt02_core.a"
if [ $CORE_SRC = 1 ]; then   # 정적 라이브러리는 설치 시 수정되지 않음 -> 바이트 비교, 바뀐 코어 .cpp 보다 새로워야 함
  a="$WS/install/tt02_core/lib/libtt02_core.a"
  cmp -s "$a" "$LIBA" || fail "설치본 libtt02_core.a 가 빌드 산출물과 다름"
  while read -r p; do case "$p" in src/tt02_core/src/*.cpp) [ "$WS/$p" -nt "$LIBA" ] && fail "libtt02_core.a 가 바뀐 소스보다 오래됨: $p";; esac; done < <(cat "$TMPD/changed" "$TMPD/added")
  info "libtt02_core.a 설치본 = 빌드 산출물, 바뀐 코어 소스 반영"
fi
for pk in "${!NEED[@]}"; do
  e="${EXE[$pk]}"; inst="$WS/install/$pk/lib/$pk/$e"; bld="$WS/build/$pk/$e"
  [ -x "$inst" ] || fail "실행파일 없음: $inst"
  deps=()   # 이 노드의 입력: 패키지의 바뀐 소스, 링크하는 정적 라이브러리(코어 변경 시), 바뀐 메시지 정의
  while read -r p; do case "$p" in src/$pk/*.cpp|src/$pk/*.c|src/$pk/*.hpp|src/$pk/*.h) deps+=("$WS/$p");; src/tt02_msgs/msg/*) [ $MSGS = 1 ] && deps+=("$WS/$p");; esac; done < <(cat "$TMPD/changed" "$TMPD/added")
  [ $CORE_SRC = 1 ] && [[ " ${CORE_USERS[*]} " == *" $pk "* ]] && deps+=("$LIBA")
  verify_installed "$bld" "$inst" "${deps[@]}" || fail "$e: $VERIFY_MSG"
  ldd "$inst" | grep -q "not found" && fail "공유 라이브러리 누락: $e"
  s=$(sha256sum "$inst" | cut -d' ' -f1)
  if [ "$s" = "${OLD_EXE_SHA[$pk]:-}" ]; then info "$e: $VERIFY_MSG, 이전 설치본과 해시 동일 (변경 코드를 쓰지 않는 노드면 정상)"
  else info "$e: $VERIFY_MSG, 설치본 갱신 ${OLD_EXE_SHA[$pk]:0:12} -> ${s:0:12}"; fi
done
for c in "${CMPCHK[@]}"; do
  s="${c%%|*}"; d="${c#*|}"
  cmp -s "$WS/$s" "$WS/$d" || fail "설치본이 새 소스와 다름: $d"
  info "설치본 일치 $d"
done
for e in tt02_hw/hw_driver_node tt02_perception/perception_node tt02_drive/drive_node tt02_recorder/recorder_node; do
  [ -x "$WS/install/${e%%/*}/lib/$e" ] || fail "실행파일 없음: $e"; done
mtime_snap < "$TMPD/unchanged" > "$TMPD/mt_after"
cmp -s "$TMPD/mt_before" "$TMPD/mt_after" && info "변경 없는 소스 $NUN 개 수정 시각 유지" || fail "변경 없는 파일의 수정 시각이 바뀜"
[ "$(cat "$WS/src/tt02_perception/models/SHA256SUMS" 2>/dev/null)" = "$MSUM_BEFORE" ] || fail "모델 해시 목록이 의도치 않게 바뀜"
if [ -f "$WS/src/tt02_perception/models/SHA256SUMS" ] && [ -d "$WS/install/tt02_perception/share/tt02_perception/models" ]; then
  ( cd "$WS/install/tt02_perception/share/tt02_perception/models" && sha256sum --quiet -c "$WS/src/tt02_perception/models/SHA256SUMS" ) || fail "설치본 YOLO 엔진 해시 불일치"
  info "YOLO 엔진 해시 일치 ($( [ ${#MODEL_NEW[@]} -gt 0 ] && echo "교체: ${MODEL_NEW[*]}" || echo 유지))"
fi

# ------------------------------------------------------------------ 8. 마무리 (BEV yml·명령)
step 8 "마무리"
if [ $BEV = 1 ]; then
  if [ -f "$NPZ" ]; then
    "$PY" -I "$WS/tools/install/bev_npz_to_yaml.py" "$NPZ" "$TMPD/bev.yml" || fail "BEV 변환 실패"
    if cmp -s "$TMPD/bev.yml" "$YML"; then info "BEV yml 내용 같음 -> 유지"
    else [ -f "$YML" ] && cp -p "$YML" "$BK/extra/bev.yml"; cp "$TMPD/bev.yml" "$YML" && warn "BEV yml 이 새 변환기로 바뀜 (이전 것: $BK/extra/bev.yml)"; fi
  else warn "BEV npz 없음: $NPZ (yml 유지)"; fi
else
  [ "$(sha256sum "$YML" 2>/dev/null | cut -d' ' -f1)" = "$YML_BEFORE" ] && info "BEV yml 유지"
fi
CMDF="$HOME/.tt02_run80/commands.sh"
if [ $CMDS = 1 ]; then
  P0=$(sed -n 's/^export TT02_PYTHON="\(.*\)"$/\1/p' "$CMDF" 2>/dev/null); P0="${P0:-$PY}"
  awk '/^cat > "\$HOME\/.tt02_run80\/commands.sh" <<CMDS$/{f=1} f{print} f&&/^CMDS$/{exit}' "$WS/install_run80.sh" \
    | sed '1s|.*|cat > "$OUTF" <<CMDS|' > "$TMPD/mkcmd.sh"
  if [ -s "$TMPD/mkcmd.sh" ] && OUTF="$TMPD/commands.sh" STAMP="$STAMP" PY="$P0" bash "$TMPD/mkcmd.sh" && [ -s "$TMPD/commands.sh" ]; then
    if [ -f "$CMDF" ] && cmp -s <(tail -n +2 "$CMDF") <(tail -n +2 "$TMPD/commands.sh"); then info "명령 정의 같음 -> 유지"
    else mkdir -p "$HOME/.tt02_run80"; [ -f "$CMDF" ] && cp -p "$CMDF" "$BK/extra/commands.sh"; cp "$TMPD/commands.sh" "$CMDF" && info "명령 파일 갱신 (이전 것 백업)"; fi
  else warn "install_run80.sh 에서 명령 정의를 추출하지 못함 -> 기존 명령 유지"; fi
fi
[ -f "$CMDF" ] || fail "명령 파일 없음: $CMDF (install_run80.sh 7단계 필요)"
bash -c 'unset -f run80 start stop status80 log80; source "$1" >/dev/null 2>&1; for c in run80 start stop status80 log80 run80_start run80_stop; do [ "$(type -t $c)" = function ] || { echo "명령 없음: $c"; exit 1; }; done' _ "$CMDF" \
  || fail "run80/start/stop/status80/log80 명령 확인 실패"
info "명령 확인: run80 start stop status80 log80 (run80_start run80_stop)"
grep -qF "# tt02_run80 commands" "$HOME/.bashrc" 2>/dev/null || warn "~/.bashrc 에 명령 로드 줄 없음 (install_run80.sh 7단계 필요)"

echo "success $STAMP ${OLD_VER:-unknown} -> ${NEW_VER:-unknown}" > "$BK/STATUS"
echo "$STAMP ok ${OLD_VER:-?} -> ${NEW_VER:-?} manifest $(sha256sum "$WS/MANIFEST.sha256" | cut -c1-12) changed=$NCH added=$NAD removed=$NRM build=[${BUILD_SET[*]}]" >> "$HOME/.tt02_run80/update_history.log"
echo; echo "================ 업데이트 완료 ================"
echo "버전        : ${OLD_VER:-(이전 VERSION 없음)} -> ${NEW_VER:-?}"
echo "빌드 패키지 : ${BUILD_SET[*]:-(없음)}"
echo "백업        : $BK   (되돌리기: bash $SRC_WS/update_run80.sh --rollback)"
if [ ${#WARN[@]} -gt 0 ]; then echo "경고 ${#WARN[@]}건:"; for w in "${WARN[@]}"; do echo "  - $w"; done; fi
step_end; echo "소요 시간  : 총 $(( $(date +%s) - T_START ))s  (${STEP_LOG[*]})"
command -v ccache >/dev/null && [ "${RUN80_CCACHE:-1}" != 0 ] && echo "ccache     : $(ccache -s 2>/dev/null | awk '/Hits:/{print "적중 "$2"/"$4; exit}')"
echo "실행 방법은 그대로: run80 (다른 창) -> status80 / start / stop / log80"
