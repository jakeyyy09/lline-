#!/bin/bash
# 비공개 로그 저장소 Releases 에서 Run80 주행 로그 내려받기 + sha256 검증 + 압축 해제 (분석용, 주행과 무관)
#   bash tools/logs/fetch_log80.sh <owner/repo> [latest|<로그 이름>] [저장 폴더]
#   인증: gh CLI 로그인 상태면 gh 사용, 아니면 GITHUB_TOKEN 환경 변수(curl)
set -eu
REPO="${1:?owner/repo}"; WHICH="${2:-latest}"; OUT="${3:-./run80_logs}"
API="${LOG80_API:-https://api.github.com}"
mkdir -p "$OUT"; TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
if [ -z "${LOG80_API:-}" ] && command -v gh >/dev/null && gh auth status >/dev/null 2>&1; then USE_GH=1; else USE_GH=0; [ -n "${GITHUB_TOKEN:-}" ] || { echo "gh 로그인 또는 GITHUB_TOKEN 필요" >&2; exit 1; }; fi
api() { if [ $USE_GH = 1 ]; then gh api "$1"; else curl -fsSL -H "Authorization: Bearer $GITHUB_TOKEN" -H "Accept: application/vnd.github+json" "$API/$1"; fi; }
asset() { if [ $USE_GH = 1 ]; then gh api -H "Accept: application/octet-stream" "repos/$REPO/releases/assets/$1" > "$2"
          else curl -fsSL -H "Authorization: Bearer $GITHUB_TOKEN" -H "Accept: application/octet-stream" -o "$2" "$API/repos/$REPO/releases/assets/$1"; fi; }
if [ "$WHICH" = latest ]; then api "repos/$REPO/releases/latest" > "$TMP/rel.json"; else api "repos/$REPO/releases/tags/$WHICH" > "$TMP/rel.json"; fi
N=$(python3 -I -c 'import json,sys; print(json.load(open(sys.argv[1]))["tag_name"])' "$TMP/rel.json")
echo "로그: $N"
python3 -I -c 'import json,sys
for a in json.load(open(sys.argv[1]))["assets"]: print(a["id"], a["name"])' "$TMP/rel.json" > "$TMP/assets"
while read -r id nm; do echo "  받기: $nm"; asset "$id" "$TMP/$nm"; done < "$TMP/assets"
[ -f "$TMP/$N.sha256" ] || { echo "sha256 목록 없음" >&2; exit 1; }
( cd "$TMP" && sha256sum -c --quiet --ignore-missing "$N.sha256" ) || { echo "sha256 불일치" >&2; exit 1; }
ls "$TMP/$N.tar.gz.part"* >/dev/null 2>&1 && cat "$TMP/$N.tar.gz.part"* > "$TMP/$N.tar.gz"
( cd "$TMP" && grep "  $N.tar.gz$" "$N.sha256" | sha256sum -c --quiet ) || { echo "압축본 sha256 불일치 또는 목록 누락" >&2; exit 1; }
echo "  sha256 확인 OK"
tar -xzf "$TMP/$N.tar.gz" -C "$OUT"
cp "$TMP/$N.sha256" "$OUT/$N/" 2>/dev/null || true
echo "압축 해제: $OUT/$N"
sed -n '1,9p' "$OUT/$N/run_info.txt" 2>/dev/null || true
