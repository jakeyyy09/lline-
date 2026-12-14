#!/bin/bash
# 경로계획 후보 비교 시험 빌드·실행 (합성 시뮬레이션). 주행 코드(libtt02_core.a)와 같은 CorridorPlanner·검증·추종 rollout 사용.
# 사용: bash run_plan_cmp.sh <tt02_core 빌드 디렉터리(libtt02_core.a)> [출력 디렉터리]
#   결과: <출력>/keep.csv (기존 경로 유지 정책 적용), <출력>/nokeep.csv (매 주기 재계획). 후보별 병렬 실행 (CL 은 계획 1회 수백 ms)
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"; LIB="$1"; OUT="${2:-$HERE/out}"
WS="$HERE/../../tt02_run80_ws/src"; [ -d "$WS/tt02_core" ] || WS="$HERE/../../src"
[ -f "$LIB/libtt02_core.a" ] || { echo "libtt02_core.a 없음: $LIB"; exit 1; }
mkdir -p "$OUT"
g++ -std=c++17 -O2 -I"$WS/tt02_core/include" "$HERE/plan_cmp.cpp" "$LIB/libtt02_core.a" -lpthread -o "$OUT/plan_cmp"
for mode in keep nokeep; do
  for p in DP0 DPg F5 CL; do "$OUT/plan_cmp" $mode -1 $p > "$OUT/${mode}_$p.csv" & done; wait
  { head -2 "$OUT/${mode}_DP0.csv"; for p in DP0 DPg F5 CL; do tail -n +3 "$OUT/${mode}_$p.csv"; done; } > "$OUT/$mode.csv"
  rm -f "$OUT/${mode}"_*.csv
done
echo "결과: $OUT/keep.csv $OUT/nokeep.csv"
