#!/bin/bash
# =====================================================================================
# TT-02 Run80 증분 업데이트 (Jetson). 최초 설치·복구는 install_run80.sh 를 사용.
#   bash ~/lline-/tt02_run80_ws/update_run80.sh             업데이트
#   bash ~/lline-/tt02_run80_ws/update_run80.sh --check     변경 목록·빌드 계획만 표시 (아무것도 바꾸지 않음)
#   bash ~/lline-/tt02_run80_ws/update_run80.sh --rollback  가장 최근 성공 업데이트를 되돌림 (반복하면 한 단계씩 이전으로)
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
JOBS="${RUN80_JOBS:-2}"
ROS_SETUP="${RUN80_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
KEEP="${RUN80_UPDATE_KEEP:-10}"          # 보관할 업데이트 백업 수 (run80_update_* 만 정리)
# install_run80.sh 5단계와 같은 인자 (다르면 CMake 재구성·전체 재빌드가 일어나므로 바꾸지 말 것)
COLCON_ARGS=(--base-paths src --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=OFF)
declare -A EXE=([tt02_hw]=hw_driver_node [tt02_perception]=perception_node [tt02_drive]=drive_node [tt02_recorder]=recorder_node)
CORE_USERS=(tt02_hw tt02_perception tt02_drive)      # tt02_core 정적 라이브러리를 링크하는 패키지
MSG_USERS=(tt02_perception tt02_drive tt02_recorder) # tt02_msgs 를 쓰는 패키지
WARN=()

MODE=update; RB_DIR=""
case "${1:-}" in
  "") ;;
  --check) MODE=check ;;
  --rollback) MODE=rollback; RB_DIR="${2:-}" ;;
  -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
  *) echo "알 수 없는 인자: $1  (--check | --rollback [백업폴더])"; exit 2 ;;
esac

die()  { echo; echo "[실패] $*"; [ -n "${LOGF:-}" ] && echo "로그: $LOGF"; exit 1; }
step() { echo; echo "================ [$1/8] $2 ================"; }
warn() { echo "[경고] $*"; WARN+=("$*"); }
info() { echo "  $*"; }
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
if [ $CORE_LIB = 1 ] || [ $CORE_TEST = 1 ] || [ ! -f "$CB/CMakeCache.txt" ]; then TESTPLAN=full; info "코어 시험: 증분 빌드 + 단위시험 전체"
elif [ ${#BUILD_SET[@]} -gt 0 ]; then TESTPLAN=safety; info "코어 시험: 안전 회귀(test_safety_core, test_drive)"
else TESTPLAN=none; info "코어 시험: 없음 (빌드 대상 없음)"; fi
[ $REPLAY = 1 ] && info "기록 재생 도구 재빌드"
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
if [ "$TESTPLAN" != none ]; then
  if [ ! -f "$CB/CMakeCache.txt" ]; then
    cmake -S "$WS/src/tt02_core" -B "$CB" -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=ON >/dev/null || fail "코어 cmake 실패"
  fi
  if [ "$TESTPLAN" = full ]; then
    cmake --build "$CB" -j"$JOBS" || fail "코어 빌드 실패"
    ( cd "$CB" && ctest --output-on-failure ) || fail "코어 단위시험 실패"
  else
    cmake --build "$CB" -j"$JOBS" --target test_safety_core test_drive || fail "안전 회귀시험 빌드 실패"
    ( cd "$CB" && ctest --output-on-failure -R '^(test_safety_core|test_drive)$' ) || fail "안전 회귀시험 실패"
  fi
else echo "건너뜀 (빌드 대상 없음)"; fi
if [ $REPLAY = 1 ] && [ -f "$WS/tools/replay/build_replay.sh" ]; then
  { [ -f "$CB/libtt02_core.a" ] || cmake --build "$CB" -j"$JOBS" --target tt02_core >/dev/null; } &&
  bash "$WS/tools/replay/build_replay.sh" "$CB" "$WS/tools/replay" >/dev/null 2>&1 \
    && echo "기록 재생 도구 재빌드: $WS/tools/replay/replay80" || warn "기록 재생 도구 빌드 실패 (주행과 무관)"
fi

# ------------------------------------------------------------------ 6. colcon 증분 빌드
step 6 "ROS2 colcon 증분 빌드"
if [ ${#BUILD_SET[@]} -gt 0 ]; then
  set +u
  [ -f "$ROS_SETUP" ] || fail "ROS2 설정 없음: $ROS_SETUP"
  source "$ROS_SETUP"
  [ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
  cd "$WS" || fail "cd $WS"
  echo "대상: ${BUILD_SET[*]}  (build/ 재사용, 바뀐 대상만 컴파일·링크)"
  MAKEFLAGS="-j$JOBS" colcon build "${COLCON_ARGS[@]}" --packages-above "${PKGS[@]}" || fail "colcon 빌드 실패 (로그: $WS/log/latest_build)"
else echo "건너뜀 (빌드 대상 패키지 없음)"; fi

# ------------------------------------------------------------------ 7. 새 코드 반영 검증
step 7 "설치본이 새 코드인지 검증"
for pk in "${!NEED[@]}"; do
  e="${EXE[$pk]}"; inst="$WS/install/$pk/lib/$pk/$e"; bld="$WS/build/$pk/$e"
  [ -x "$inst" ] || fail "실행파일 없음: $inst"
  [ -f "$bld" ] && [ "$bld" -nt "$BK/.t0" ] || fail "$e 가 이번 빌드에서 다시 만들어지지 않음 (변경이 반영되지 않았을 수 있음)"
  cmp -s "$bld" "$inst" || fail "설치본 $e 가 방금 빌드한 파일과 다름"
  ldd "$inst" | grep -q "not found" && fail "공유 라이브러리 누락: $e"
  s=$(sha256sum "$inst" | cut -d' ' -f1)
  if [ "$s" = "${OLD_EXE_SHA[$pk]:-}" ]; then warn "$e: 다시 빌드됐으나 내용이 이전과 같음 (주석 등 동작 무관 변경이면 정상)"
  else info "새 실행파일 $e  ${OLD_EXE_SHA[$pk]:0:12} -> ${s:0:12}  ($(date -r "$inst" +%H:%M:%S))"; fi
done
if [ $CORE_SRC = 1 ]; then
  a="$WS/install/tt02_core/lib/libtt02_core.a"
  [ "$a" -nt "$BK/.t0" ] && cmp -s "$a" "$WS/build/tt02_core/libtt02_core.a" || fail "설치본 libtt02_core.a 가 새로 빌드된 것이 아님"
  for u in "${CORE_USERS[@]}"; do [ "$WS/install/$u/lib/$u/${EXE[$u]}" -nt "$a" ] || [ "$WS/install/$u/lib/$u/${EXE[$u]}" -nt "$BK/.t0" ] || fail "${EXE[$u]} 가 새 libtt02_core.a 로 재링크되지 않음"; done
  info "libtt02_core.a 새로 설치, 의존 실행파일 재링크 확인"
fi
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
echo "실행 방법은 그대로: run80 (다른 창) -> status80 / start / stop / log80"
