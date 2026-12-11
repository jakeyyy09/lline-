RUN80_TMP="$(mktemp /tmp/run80_install.XXXXXX.sh)"; cat > "$RUN80_TMP" <<'RUN80_INSTALL'
# =====================================================================================
# TT-02 Run80 설치 스크립트 (Jetson). VS Code 에서 전체 복사 -> Jetson 터미널에 한 번에 붙여넣기.
#   또는: bash ~/lline-/tt02_run80_ws/install_run80.sh
# 전제: 저장소가 ~/lline- 에 있음 (다른 위치면 먼저  export RUN80_SRC_ROOT=/경로/lline-)
# 하는 일: 1 소스 검증 / 2 백업 / 3 모델·BEV 캘리브레이션 / 4 C++ 코어 빌드·단위시험
#          5 ROS2 빌드 / 6 무결성 검사 / 7 명령 등록(run80, start, stop, status80, log80; ROS_DOMAIN_ID=77)
# 하지 않는 일: 모터·하드웨어 노드 실행, sudo, 기존 Run78A 등 이전 워크스페이스 변경(압축 백업만)
# =====================================================================================
set -o pipefail
SRC_ROOT="${RUN80_SRC_ROOT:-$HOME/lline-}"
SRC_WS="$SRC_ROOT/tt02_run80_ws"
WS="$HOME/tt02_run80_ws"
STAMP="$(date +%Y%m%d_%H%M%S)"
BK="$HOME/tt02_backup/run80_install_$STAMP"
NPZ="${RUN80_BEV_NPZ:-$HOME/.ros/tt02_bev_20261208.npz}"
YML="${NPZ%.npz}.yml"
PY="${RUN80_PYTHON:-/usr/bin/python3}"
JOBS="${RUN80_JOBS:-2}"
WARN=()
mkdir -p "$BK" || { echo "백업 폴더 생성 실패: $BK"; exit 1; }
exec > >(tee -a "$BK/install.log") 2>&1
die()  { echo; echo "[실패] $*"; echo "설치 로그: $BK/install.log"; exit 1; }
step() { echo; echo "================ [$1/7] $2 ================"; }
warn() { echo "[경고] $*"; WARN+=("$*"); }

# ------------------------------------------------------------------ 1. 소스 검증
step 1 "소스 검증"
[ -d "$SRC_WS/src" ] || die "소스 없음: $SRC_WS/src  (RUN80_SRC_ROOT 확인)"
[ -f "$SRC_WS/MANIFEST.sha256" ] || die "MANIFEST.sha256 없음"
( cd "$SRC_ROOT" && sha256sum --quiet -c tt02_run80_ws/MANIFEST.sha256 ) \
  || { [ "${RUN80_SKIP_MANIFEST:-0}" = 1 ] && warn "MANIFEST 불일치 (RUN80_SKIP_MANIFEST=1 로 계속)" \
       || die "소스 파일이 MANIFEST 와 다름 (의도한 수정이면 RUN80_SKIP_MANIFEST=1 로 재실행)"; }
for p in tt02_core tt02_msgs tt02_hw tt02_perception tt02_drive tt02_recorder tt02_bringup; do
  [ -f "$SRC_WS/src/$p/package.xml" ] || die "패키지 누락: $p"; done
"$PY" -I -m py_compile "$SRC_WS/src/tt02_perception/scripts/tt02_yolo_worker.py" || die "YOLO 워커 문법 오류"
"$PY" -I -c "import ast,sys; ast.parse(open(sys.argv[1]).read())" "$SRC_WS/src/tt02_bringup/launch/run80.launch.py" || die "launch 문법 오류"
[ -f /opt/ros/jazzy/setup.bash ] || die "ROS2 Jazzy 없음 (/opt/ros/jazzy)"
command -v colcon >/dev/null || die "colcon 없음"
command -v cmake >/dev/null || die "cmake 없음"
pkg-config --exists opencv4 || [ -d /usr/include/opencv4 ] || die "OpenCV C++ 개발 헤더 없음 (예: sudo apt install libopencv-dev 후 재실행)"
FREE_KB=$(df -Pk "$HOME" | awk 'NR==2{print $4}'); [ "$FREE_KB" -gt 2000000 ] || die "디스크 여유 2 GB 미만"
echo "소스 검증 OK: $SRC_WS"

# ------------------------------------------------------------------ 2. 백업 (기존 워크스페이스는 읽기만)
step 2 "백업 -> $BK"
for d in "$HOME"/tt02_run*_ws; do
  [ -d "$d" ] || continue
  n=$(basename "$d")
  tar -czf "$BK/$n.tar.gz" --exclude="$n/build" --exclude="$n/log" -C "$HOME" "$n" || die "백업 실패: $d"
  echo "백업: $n (build/log 제외) -> $BK/$n.tar.gz"
done
cp -p "$HOME/.bashrc" "$BK/bashrc.bak" 2>/dev/null || true
[ -f "$NPZ" ] && cp -p "$NPZ" "$BK/" && echo "백업: $(basename "$NPZ")"
[ -f "$YML" ] && cp -p "$YML" "$BK/" && echo "백업: 기존 $(basename "$YML")"
echo "기존 Run78A 및 이전 워크스페이스는 변경하지 않음."

# 소스 배치: ~/tt02_run80_ws/src 만 교체 (이전 Run80 설치본은 위에서 백업됨)
mkdir -p "$WS"
rm -rf "$WS/src.new" && cp -a "$SRC_WS/src" "$WS/src.new" || die "소스 복사 실패"
[ -d "$WS/src" ] && rm -rf "$WS/src"
mv "$WS/src.new" "$WS/src"
cp -a "$SRC_WS/MANIFEST.sha256" "$WS/" 2>/dev/null
mkdir -p "$WS/tools" && cp -a "$SRC_ROOT/tools/install" "$WS/tools/" || die "tools 복사 실패"
mkdir -p "$WS/tools/analysis" && cp -p "$SRC_ROOT/tools/analysis/self_filter_check.py" "$WS/tools/analysis/" \
  || echo "경고: self_filter_check.py 복사 실패 (주행과 무관한 오프라인 분석 도구)"
mkdir -p "$WS/tools/replay" && cp -p "$SRC_ROOT/tools/replay/replay80.cpp" "$SRC_ROOT/tools/replay/build_replay.sh" "$SRC_ROOT/tools/replay/plan_probe.cpp" "$WS/tools/replay/" \
  || echo "경고: 기록 재생 도구 복사 실패 (주행과 무관한 오프라인 분석 도구)"
mkdir -p "$WS/tools/logs" && cp -p "$SRC_ROOT/tools/logs/upload_log80.sh" "$SRC_ROOT/tools/logs/fetch_log80.sh" "$WS/tools/logs/" \
  || echo "경고: 로그 업로드 도구 복사 실패 (주행과 무관, log80 업로드 불가)"

# ------------------------------------------------------------------ 3. 모델·캘리브레이션
step 3 "YOLO 엔진·BEV 캘리브레이션"
MD=""
for c in "${RUN80_MODEL_DIR:-}" \
         "$HOME/tt02_run78_ws/install/tt02_autonomy/share/tt02_autonomy/models" "$HOME/tt02_run78_ws/src/tt02_autonomy/models" \
         "$HOME"/tt02_run7*_ws/install/tt02_autonomy/share/tt02_autonomy/models "$HOME"/tt02_run7*_ws/src/tt02_autonomy/models; do
  [ -n "$c" ] && [ -f "$c/lane_v2.engine" ] && [ -f "$c/sign_best_v5.engine" ] && { MD="$c"; break; }
done
[ -n "$MD" ] || die "lane_v2.engine / sign_best_v5.engine 를 찾지 못함 (export RUN80_MODEL_DIR=폴더 후 재실행)"
DST_M="$WS/src/tt02_perception/models"; mkdir -p "$DST_M"
for m in lane_v2.engine sign_best_v5.engine; do
  cp -p "$MD/$m" "$DST_M/$m" || die "모델 복사 실패 $m"
  a=$(sha256sum "$MD/$m" | cut -d' ' -f1); b=$(sha256sum "$DST_M/$m" | cut -d' ' -f1)
  [ "$a" = "$b" ] || die "모델 해시 불일치 $m"
  echo "$a  $m" >> "$DST_M/SHA256SUMS.new"; echo "모델: $m  ($MD, sha256 ${a:0:16}…)"
done
mv "$DST_M/SHA256SUMS.new" "$DST_M/SHA256SUMS"
echo "엔진 파일은 원본 그대로 복사 (재변환 안 함)."
[ -f "$NPZ" ] || die "BEV 캘리브레이션 없음: $NPZ"
"$PY" -I "$WS/tools/install/bev_npz_to_yaml.py" "$NPZ" "$YML" || die "BEV npz -> yml 변환/검증 실패"

# ------------------------------------------------------------------ 4. C++ 코어 빌드·단위시험
step 4 "C++ 코어 단독 빌드 + 단위시험 (합성 시험: 실주행 검증 아님)"
CB="$WS/build_core_check"; rm -rf "$CB"
cmake -S "$WS/src/tt02_core" -B "$CB" -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=ON >/dev/null || die "코어 cmake 실패"
cmake --build "$CB" -j"$JOBS" || die "코어 빌드 실패"
( cd "$CB" && ctest --output-on-failure ) || die "코어 단위시험 실패"
bash "$WS/tools/replay/build_replay.sh" "$CB" "$WS/tools/replay" >/dev/null 2>&1 \
  && echo "기록 재생 도구: $WS/tools/replay/replay80 <log80 폴더>" || echo "경고: 기록 재생 도구 빌드 실패 (주행과 무관)"

# ------------------------------------------------------------------ 5. ROS2 빌드
step 5 "ROS2 colcon 빌드"
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
ros2 pkg prefix rplidar_ros >/dev/null 2>&1 || warn "rplidar_ros 패키지를 찾지 못함 (~/ros2_ws 빌드 확인). 라이다 없이 run80 불가"
cd "$WS" || die "cd $WS"
MAKEFLAGS="-j$JOBS" colcon build --base-paths src --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=OFF \
  --packages-up-to tt02_bringup || die "colcon 빌드 실패 (로그: $WS/log/latest_build)"
source "$WS/install/setup.bash"

# ------------------------------------------------------------------ 6. 무결성 검사
step 6 "무결성 검사"
for e in tt02_hw/hw_driver_node tt02_perception/perception_node tt02_drive/drive_node tt02_recorder/recorder_node; do
  f="$WS/install/${e%%/*}/lib/$e"; [ -x "$f" ] || die "실행파일 없음: $f"
  if ldd "$f" | grep -q "not found"; then ldd "$f" | grep "not found"; die "공유 라이브러리 누락: $e"; fi
  echo "OK  $e ($(file -b "$f" 2>/dev/null | cut -d, -f1-2))"
done
[ -x "$WS/install/tt02_perception/lib/tt02_perception/tt02_yolo_worker.py" ] || die "YOLO 워커 미설치"
for m in lane_v2.engine sign_best_v5.engine; do
  [ -f "$WS/install/tt02_perception/share/tt02_perception/models/$m" ] || die "설치본 모델 없음: $m"; done
( cd "$WS/install/tt02_perception/share/tt02_perception/models" && sha256sum --quiet -c "$DST_M/SHA256SUMS" ) || die "설치본 모델 해시 불일치"
cmp -s "$WS/src/tt02_bringup/config/run80.yaml" "$WS/install/tt02_bringup/share/tt02_bringup/config/run80.yaml" || die "설치본 run80.yaml 불일치"
echo "--- 런타임 Python 의존성 (launch 로 실행되는 프로세스 기준)"
for f in $(find "$WS/install" -path '*/lib/tt02_*/*' -type f -perm -u+x); do
  if head -c 2 "$f" | grep -q '#!'; then
    case "$(basename "$f")" in tt02_yolo_worker.py) echo "Python(허용): $(basename "$f")  - YOLO/TensorRT 추론 전용";;
      *) die "예상 밖 Python/스크립트 실행파일: $f";; esac
  else echo "C++ : $(basename "$f")"; fi
done
echo "Python(허용): run80.launch.py  - 기동 시 1회 실행, 실시간 경로 아님"
"$PY" -c "import ultralytics, numpy" 2>/dev/null && echo "YOLO 워커 Python 모듈 OK ($PY)" \
  || warn "$PY 에서 ultralytics 를 import 하지 못함 -> 인식 불가. 맞는 인터프리터로  export RUN80_PYTHON=... 후 재실행"
"$PY" -c "import tensorrt" 2>/dev/null || warn "$PY 에서 tensorrt import 실패 (.engine 추론 불가 가능)"
for d in /dev/video0 /dev/ttyUSB0 /dev/i2c-7; do [ -e "$d" ] && echo "장치 확인: $d" || warn "장치 없음: $d (연결 후 run80)"; done

# ------------------------------------------------------------------ 7. 명령 등록
step 7 "명령 등록: run80 / start / stop / status80 / log80"
# 기존 셸 설정의 start/stop 정의 점검 (Run78A 등). Run80 명령 파일이 마지막에 로드되며 alias 를 해제하고 재정의함
grep -nE "^[[:space:]]*(alias[[:space:]]+(start|stop|run80|log80)=|(function[[:space:]]+)?(start|stop|run80|log80)[[:space:]]*\(\))" "$HOME/.bashrc" 2>/dev/null \
  | while read -r l; do warn "~/.bashrc 에 기존 정의: $l  (Run80 명령이 뒤에서 재정의함. 이전 버전 명령은 run78 쪽 이름으로 사용)"; done
grep -nE "ROS_DOMAIN_ID=" "$HOME/.bashrc" 2>/dev/null | grep -v "=77" | while read -r l; do warn "~/.bashrc ROS_DOMAIN_ID 가 77 이 아님: $l  (Run80 명령은 77 로 실행)"; done
mkdir -p "$HOME/.tt02_run80"
cat > "$HOME/.tt02_run80/commands.sh" <<CMDS
# TT-02 Run80 명령 (install_run80.sh 가 생성, $STAMP)
export TT02_PYTHON="$PY"
unalias run80 start stop status80 log80 2>/dev/null   # 이전 버전 alias 가 있으면 함수 정의가 깨지므로 해제
_tt02_env() {
  export ROS_DOMAIN_ID=77   # Run78A 와 동일 도메인 유지 (모든 Run80 명령 공통)
  source /opt/ros/jazzy/setup.bash || return 1
  [ -f "\$HOME/ros2_ws/install/setup.bash" ] && source "\$HOME/ros2_ws/install/setup.bash"
  source "\$HOME/tt02_run80_ws/install/setup.bash" || return 1
}
run80() {   # 시스템 실행만. 차량은 'start' 전까지 정지 (스로틀 1500 중립, 조향 1730). 예: run80 dry_run:=true
  _tt02_env || return 1
  if pgrep -f "run80.launch.py" >/dev/null; then echo "[run80] 이미 실행 중"; return 1; fi
  echo "[run80] 시스템 실행. 출발은 다른 터미널에서 'start', 정지는 'stop' (비상: 이 창 Ctrl+C -> hw 0.3 s 후 중립)"
  ros2 launch tt02_bringup run80.launch.py "\$@"
}
_tt02_call() {   # Trigger 서비스 호출 -> 수락 여부와 사유 한 줄 표시
  local out; out=\$(timeout 5 ros2 service call "\$1" std_srvs/srv/Trigger "{}" 2>&1) || { echo "[\$2] 서비스 응답 없음: run80 실행 중인지 확인"; return 1; }
  if echo "\$out" | grep -q "success=True"; then echo "[\$2] 수락: \$(echo "\$out" | sed -n "s/.*message='\\([^']*\\)'.*/\\1/p")"
  else echo "[\$2] 거부: \$(echo "\$out" | sed -n "s/.*message='\\([^']*\\)'.*/\\1/p")"; return 1; fi
}
status80() {   # 준비 상태 1회 표시 (ready = 출발 가능, 그 외 = 거부 사유. dry_run 이면 start 거부)
  _tt02_env || return 1
  timeout 5 ros2 topic echo --once /run80/drive_state 2>/dev/null | grep -E "^(started|ready|dry_run|path_mode|stop_mode|reason|info):" \
    || echo "[status80] drive_state 수신 없음: run80 실행 중인지 확인"
}
run80_start() { _tt02_env || return 1; _tt02_call /run80/start start; }   # 차량 출발 (허가·최신 센서 확인 후 수락. stop 후 재출발 가능)
run80_stop()  { _tt02_env || return 1; _tt02_call /run80/stop stop || echo "[stop] -> run80 창에서 Ctrl+C (hw 0.3 s 후 중립)"; }
start() { run80_start "\$@"; }
stop()  { run80_stop "\$@"; }
log80() {   # 최신 Run80 로그 압축 + 비공개 GitHub Releases 업로드·무결성 확인 (log80 --setup 최초 설정 / --local 압축만 / log80 <폴더>)
  local u="\$HOME/tt02_run80_ws/tools/logs/upload_log80.sh"
  [ -f "\$u" ] || { echo "[log80] 업로드 도구 없음: \$u (update_run80.sh 실행 필요)"; return 1; }
  bash "\$u" "\$@"
}
CMDS
MARK="# tt02_run80 commands"
grep -qF "$MARK" "$HOME/.bashrc" || printf '\n%s\n[ -f "$HOME/.tt02_run80/commands.sh" ] && source "$HOME/.tt02_run80/commands.sh"\n' "$MARK" >> "$HOME/.bashrc"
echo "등록 완료: ~/.tt02_run80/commands.sh (~/.bashrc 에서 자동 로드)"

echo; echo "================ 설치 완료 ================"
echo "워크스페이스 : $WS"
echo "백업        : $BK"
echo "BEV yml     : $YML"
if [ ${#WARN[@]} -gt 0 ]; then echo "경고 ${#WARN[@]}건:"; for w in "${WARN[@]}"; do echo "  - $w"; done; fi
echo "새 터미널을 열거나  source ~/.bashrc  후:  run80  (다른 창)  status80 / start / stop / log80"
echo "start/stop 이 다른 프로그램과 겹치면  run80_start / run80_stop  사용"
echo "권장 첫 실행: run80 dry_run:=true  (hw_driver 가 I2C/GPIO 를 열지 않음 = 모터 출력 없음)"
RUN80_INSTALL
bash "$RUN80_TMP"; RUN80_RC=$?; rm -f "$RUN80_TMP"; echo "install_run80 종료 코드: $RUN80_RC"
